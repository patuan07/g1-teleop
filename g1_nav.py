#!/usr/bin/env python3
"""Relative-move wrapper for the G1's built-in controller (ai mode): move(dx, dy, dyaw) -> achieved displacement.

For a mapping / navigation policy that says "go 1 m forward, turn 30 deg". Each call closes the loop for that ONE move
on a pose source, sends short SetVelocity pulses (0.3 s: also the dead-man switch, the robot stops by itself if this
process or the link dies), stops, settles, and returns what was actually achieved.

    python g1_nav.py --probe 5          # read-only: print the pose topics for 5 s, sends nothing
    python g1_nav.py --selftest          # offline kinematic fake, no robot
    python g1_nav.py --move 0.5 0 0 --go # ONE real move (needs ai mode + FSM 200/500 = standing)

Frame: dx forward, dy left, dyaw counter-clockwise degrees, all in the robot's own frame at call time.
Pose: x,y from rt/odommodestate (SportModeState_.position), heading from the pelvis IMU yaw in rt/lowstate. The odom
topic frame / drift on this firmware is NOT validated yet: use --probe while walking by hand first. Result status:
reached | timeout | blocked | fell | no_pose | no_state | refused.
The loco API is served as "sport" on this firmware (see g1_ai_stand.py), not "loco".
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np

SET_VELOCITY = 7105
WALK_FSMS = (200, 500)


def log(m):
    print(f"[nav {time.strftime('%H:%M:%S')}] {m}", flush=True)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Limits:
    max_dist = 2.0          # m per call
    max_turn = 180.0        # deg per call
    vx, vy, w = 0.30, 0.20, 0.50           # top speeds m/s, m/s, rad/s
    vmin, wmin = 0.10, 0.20                # the gait does not walk slower than this
    kp, kw = 1.2, 1.5
    tol_xy, tol_yaw = 0.05, math.radians(3)
    pulse = 0.3             # SetVelocity duration (s): the dead-man window
    rate = 20.0
    settle = 0.5
    fall_tilt = math.radians(35)
    stale = 0.5             # s without a fresh pose / lowstate
    blocked_s, blocked_progress = 3.0, 0.02   # < 2 cm of progress in 3 s while commanding


class Robot:
    """The real G1: pose, tilt, and the sport-service calls."""

    def __init__(self, iface):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
        from g1_ai_stand import Sport
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
        ChannelFactoryInitialize(0, iface)
        self.box, self.lock = {}, threading.Lock()
        ChannelSubscriber("rt/lowstate", LowState_).Init(self._low, 10)
        ChannelSubscriber("rt/odommodestate", SportModeState_).Init(self._odom, 10)
        self.sport = Sport(); self.sport.SetTimeout(1.0); self.sport.Init()
        self.sport._RegistApi(SET_VELOCITY, 0)
        self.msc = MotionSwitcherClient(); self.msc.SetTimeout(2.0); self.msc.Init()

    def _low(self, m):
        w, x, y, z = m.imu_state.quaternion
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y))))
        self.box["low"] = (time.time(), yaw, tilt)

    def _odom(self, m):
        self.box["odom"] = (time.time(), float(m.position[0]), float(m.position[1]))

    def pose(self):
        """(x, y, yaw, tilt, age_pose, age_state) or None until both topics have arrived."""
        o, l = self.box.get("odom"), self.box.get("low")
        if not o or not l:
            return None
        now = time.time()
        return o[1], o[2], l[1], l[2], now - o[0], now - l[0]

    def velocity(self, vx, vy, w, dur):
        code, _ = self.sport._Call(SET_VELOCITY, json.dumps({"velocity": [vx, vy, w], "duration": dur}))
        return code

    def fsm(self):
        return self.sport.fsm()

    def mode(self):
        return self.msc.CheckMode()


class Nav:
    def __init__(self, robot, lim=None, clock=time):
        self.r, self.lim, self.clock = robot, lim or Limits(), clock

    def ready(self):
        code, f = self.r.fsm()
        mode = self.r.mode()
        ok = code == 0 and f in WALK_FSMS and mode[0] == 0 and mode[1] and mode[1].get("name") == "ai"
        return ok, f"ai mode {mode}, FSM {(code, f)}"

    def stop(self):
        for _ in range(3):
            self.r.velocity(0.0, 0.0, 0.0, self.lim.pulse)
            self.clock.sleep(0.05)

    def move(self, dx, dy, dyaw_deg):
        """Walk dx/dy (m, robot frame at call time) and turn dyaw_deg. Returns a result dict; never raises."""
        L = self.lim
        res = {"status": "refused", "target": (dx, dy, dyaw_deg), "achieved": None, "error": None, "time": 0.0}
        dist = math.hypot(dx, dy)
        if dist > L.max_dist or abs(dyaw_deg) > L.max_turn or not all(map(math.isfinite, (dx, dy, dyaw_deg))):
            res["detail"] = f"over the per-call cap ({L.max_dist} m, {L.max_turn} deg) or not finite"
            return res
        ok, why = self.ready()
        if not ok:
            res["detail"] = "not standing in ai mode: " + why
            return res
        p0 = self.r.pose()
        if p0 is None or p0[4] > L.stale or p0[5] > L.stale:
            res["status"], res["detail"] = "no_pose", "no fresh pose / lowstate"
            return res
        x0, y0, yaw0 = p0[0], p0[1], p0[2]
        c, s = math.cos(yaw0), math.sin(yaw0)
        gx, gy = x0 + c * dx - s * dy, y0 + s * dx + c * dy       # goal in the odom frame
        gyaw = yaw0 + math.radians(dyaw_deg)
        t0 = self.clock.time()
        timeout = dist / 0.12 + abs(math.radians(dyaw_deg)) / 0.25 + 6.0
        last_prog = (t0, 0.0)
        status = "timeout"
        period = 1.0 / L.rate
        try:
            while self.clock.time() - t0 < timeout:
                p = self.r.pose()
                if p is None or p[5] > L.stale:
                    status = "no_state"; break
                if p[4] > L.stale:
                    status = "no_pose"; break
                x, y, yaw, tilt = p[:4]
                if tilt > L.fall_tilt:
                    status = "fell"; break
                ex, ey, eyaw = gx - x, gy - y, wrap(gyaw - yaw)
                c, s = math.cos(yaw), math.sin(yaw)
                bx, by = c * ex + s * ey, -s * ex + c * ey      # error in the body frame now
                d_left = math.hypot(ex, ey)
                if d_left < L.tol_xy and abs(eyaw) < L.tol_yaw:
                    status = "reached"; break
                travelled = math.hypot(x - x0, y - y0) + abs(wrap(yaw - yaw0))
                if travelled - last_prog[1] > L.blocked_progress:
                    last_prog = (self.clock.time(), travelled)
                elif self.clock.time() - last_prog[0] > L.blocked_s:
                    status = "blocked"; break
                vx = vy = 0.0
                if d_left >= L.tol_xy:
                    sp = min(max(L.kp * d_left, L.vmin), min(L.vx, L.vy if abs(by) > abs(bx) else L.vx))
                    vx, vy = sp * bx / d_left, sp * by / d_left
                    vx, vy = max(-L.vx, min(L.vx, vx)), max(-L.vy, min(L.vy, vy))
                w = 0.0
                if abs(eyaw) >= L.tol_yaw:
                    w = math.copysign(min(max(L.kw * abs(eyaw), L.wmin), L.w), eyaw)
                rc = self.r.velocity(vx, vy, w, L.pulse)
                if rc != 0:
                    res["detail"] = f"SetVelocity -> {rc}"; status = "no_state"; break
                self.clock.sleep(period)
        finally:
            self.stop()
        self.clock.sleep(L.settle)
        p = self.r.pose()
        res["time"] = self.clock.time() - t0
        res["status"] = status
        if p is not None:
            c, s = math.cos(yaw0), math.sin(yaw0)
            ax, ay = p[0] - x0, p[1] - y0
            res["achieved"] = (c * ax + s * ay, -s * ax + c * ay, math.degrees(wrap(p[2] - yaw0)))
            res["error"] = tuple(a - t for a, t in zip(res["achieved"], res["target"]))
        return res


# ---------------------------------------------------------------------------------------------------------------
class FakeClock:
    def __init__(self): self.t = 0.0
    def time(self): return self.t
    def sleep(self, d): self.t += d


class FakeRobot:
    """Unicycle with 0.2 s lag, advanced by the fake clock: enough to test the loop, not the gait."""

    def __init__(self, clk, fsm=200, scale=1.0, stuck=False):
        self.clk, self.x, self.y, self.yaw, self.fsm_id, self.scale, self.stuck = clk, 0.0, 0.0, 0.3, fsm, scale, stuck
        self.cmd, self.cmd_until, self.t_last, self.sent = (0, 0, 0), 0.0, 0.0, []

    def _step(self):
        dt = self.clk.t - self.t_last
        self.t_last = self.clk.t
        vx, vy, w = self.cmd if self.clk.t < self.cmd_until else (0, 0, 0)
        if self.stuck:
            vx = vy = 0.0
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * vx - s * vy) * dt * self.scale
        self.y += (s * vx + c * vy) * dt * self.scale
        self.yaw = wrap(self.yaw + w * dt * self.scale)

    def pose(self):
        self._step()
        return self.x, self.y, self.yaw, 0.02, 0.0, 0.0

    def velocity(self, vx, vy, w, dur):
        self._step(); self.sent.append((vx, vy, w)); self.cmd, self.cmd_until = (vx, vy, w), self.clk.t + dur
        return 0

    def fsm(self): return 0, self.fsm_id
    def mode(self): return 0, {"form": "0", "name": "ai"}


def selftest():
    fails = []

    def check(name, cond, info=""):
        print(f"  {'ok  ' if cond else 'FAIL'} {name} {info}")
        if not cond: fails.append(name)

    def run(args, **kw):
        clk = FakeClock(); r = FakeRobot(clk, **kw); return Nav(r, clock=clk).move(*args), r

    res, r = run((1.0, 0.0, 0.0))
    check("forward 1 m reached", res["status"] == "reached" and abs(res["achieved"][0] - 1.0) < 0.08, str(res["achieved"]))
    check("speeds capped", max(abs(v[0]) for v in r.sent) <= 0.3 + 1e-9)
    res, r = run((0.0, 0.5, 0.0))
    check("sideways 0.5 m reached", res["status"] == "reached" and abs(res["achieved"][1] - 0.5) < 0.08, str(res["achieved"]))
    res, _ = run((0.0, 0.0, 90.0))
    check("turn 90 reached", res["status"] == "reached" and abs(res["achieved"][2] - 90) < 5, str(res["achieved"]))
    res, _ = run((1.0, 1.0, -45.0))
    check("diagonal + turn reached", res["status"] == "reached" and max(abs(e) for e in res["error"][:2]) < 0.1, str(res["error"]))
    res, _ = run((1.0, 0.0, 0.0), scale=0.8)
    check("slippery (80%) still reached", res["status"] == "reached" and abs(res["achieved"][0] - 1.0) < 0.08, str(res["achieved"]))
    res, r = run((1.0, 0.0, 0.0), stuck=True)
    check("blocked detected", res["status"] == "blocked", res["status"])
    check("zero commands after a stop", r.sent[-1] == (0.0, 0.0, 0.0))
    res, r = run((5.0, 0.0, 0.0))
    check("over-cap refused, nothing sent", res["status"] == "refused" and not r.sent)
    res, r = run((1.0, 0.0, 0.0), fsm=1)
    check("not standing refused, nothing sent", res["status"] == "refused" and not r.sent, res.get("detail", ""))
    res, r = run((float("nan"), 0.0, 0.0))
    check("nan refused", res["status"] == "refused" and not r.sent)
    print("SELFTEST PASSED" if not fails else f"SELFTEST FAILED: {fails}")
    return 0 if not fails else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--iface", default=os.environ.get("G1_IFACE", "enp7s0"))
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--probe", type=float, metavar="SECONDS", help="read-only: print odom + IMU yaw for this long")
    ap.add_argument("--move", type=float, nargs=3, metavar=("DX", "DY", "DYAW_DEG"))
    ap.add_argument("--go", action="store_true", help="actually send the move (without it: checks and prints only)")
    ap.add_argument("--max-dist", type=float, help=f"per-call distance cap in m for --move (default {Limits.max_dist}, at most 5)")
    ap.add_argument("--vx", type=float, help=f"top forward/back speed m/s for --move (default {Limits.vx}, at most 1.0)")
    ap.add_argument("--vy", type=float, help=f"top sideways speed m/s for --move (default {Limits.vy}, at most 0.6)")
    ap.add_argument("--w", type=float, help=f"top turn rate rad/s for --move (default {Limits.w}, at most 1.0)")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    lim = Limits()
    for name, val, hi in (("max_dist", a.max_dist, 5.0), ("vx", a.vx, 1.0), ("vy", a.vy, 0.6), ("w", a.w, 1.0)):
        if val is not None:
            if not 0.1 <= val <= hi:
                log(f"--{name.replace('_', '-')} {val} outside 0.1..{hi}: nothing sent"); return 2
            setattr(lim, name, val)
    robot = Robot(a.iface)
    time.sleep(1.0)
    nav = Nav(robot, lim)
    if a.probe:
        t_end = time.time() + a.probe
        while time.time() < t_end:
            p = robot.pose()
            log("no pose yet" if p is None else
                f"odom x {p[0]:+.3f} y {p[1]:+.3f}  imu yaw {math.degrees(p[2]):+.1f} deg  tilt {math.degrees(p[3]):.1f}  "
                f"age pose {p[4]*1000:.0f} ms state {p[5]*1000:.0f} ms")
            time.sleep(0.5)
        return 0
    if a.move:
        ok, why = nav.ready()
        log(f"ready: {ok}  ({why}); pose {robot.pose()}")
        dist = math.hypot(a.move[0], a.move[1])
        log(f"limits: {lim.max_dist} m / {lim.max_turn} deg per call, speeds fwd {lim.vx} side {lim.vy} turn {lim.w}; "
            f"this move: {dist:.2f} m, {a.move[2]:.0f} deg" + ("  -> OVER THE CAP, would be refused" if dist > lim.max_dist else ""))
        if not a.go:
            log(f"dry run: would move {a.move}; nothing sent"); return 0
        res = nav.move(*a.move)
        log(json.dumps(res))
        return 0 if res["status"] == "reached" else 1
    ap.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
