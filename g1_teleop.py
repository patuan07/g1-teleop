#!/usr/bin/env python3
"""Keyboard teleop for the G1 in ai mode (SetVelocity on the "sport" service). Run it in a real terminal.

    python g1_teleop.py            # dry: reads the robot, shows what it WOULD send, sends nothing
    python g1_teleop.py --go       # drive (robot must be standing: ai mode + FSM 200/500)
    python g1_teleop.py --selftest # offline, no robot

Keys:   UP / W  forward      DOWN / S  backward      LEFT  turn left (yaw +)      RIGHT  turn right (yaw -)
        A / D   strafe left / right      SPACE  stop now      + / -  speed (20..100 %)      Q  quit (stops first)

A terminal gives key repeats but no key-release events, so each key press keeps the robot going for --hold s and every
repeat renews that (the first press holds --first-hold s to bridge the OS repeat delay; `xset r rate 200 30` shortens it).
Let go of the key and the robot stops about --hold s later. The newest key wins (a terminal only repeats one key at a
time, so there are no diagonals). Speeds ramp, the top speeds are g1_nav.Limits. Safety: every SetVelocity is a 0.3 s
pulse (the robot stops by itself if this script or the link dies); tilt > 35 deg, a stale IMU, FSM no longer 200/500 or
the sport service not answering sends zero and exits; Q / Ctrl-C / any exit sends zero.
"""
import argparse
import math
import os
import select
import sys
import termios
import time
import tty

from g1_nav import WALK_FSMS, Limits, Nav, log

DIRS = {"up": (1, 0, 0), "w": (1, 0, 0), "down": (-1, 0, 0), "s": (-1, 0, 0),
        "left": (0, 0, 1), "right": (0, 0, -1), "a": (0, 1, 0), "d": (0, -1, 0)}
ESC = {b"\x1b[A": "up", b"\x1b[B": "down", b"\x1b[C": "right", b"\x1b[D": "left",
       b"\x1bOA": "up", b"\x1bOB": "down", b"\x1bOC": "right", b"\x1bOD": "left"}
ACC_LIN, DEC_LIN = 0.8, 2.4        # m/s^2 speeding up / slowing down or reversing
ACC_ANG, DEC_ANG = 2.0, 6.0        # rad/s^2
CEIL = (2.0, 1.0, 1.5)             # hard ceilings for --vx / --vy / --w (m/s, m/s, rad/s)


def parse(data):
    """bytes from the terminal -> key names ('up', 'w', ' ', ...), in order."""
    out, i = [], 0
    while i < len(data):
        if data[i:i + 3] in ESC:
            out.append(ESC[data[i:i + 3]]); i += 3
        elif data[i] == 0x1b:
            i += 1
        else:
            out.append(chr(data[i]).lower()); i += 1
    return out


class Teleop:
    def __init__(self, lim, hold=0.35, first_hold=0.55, scale=0.7):
        self.lim, self.hold, self.first_hold, self.scale = lim, hold, first_hold, scale
        self.key, self.deadline, self.last_evt = None, 0.0, -1e9
        self.cur, self.t, self.moving = [0.0, 0.0, 0.0], None, False

    def feed(self, key, now):
        if key == " ":
            self.key, self.cur = None, [0.0, 0.0, 0.0]
        elif key in ("+", "="):
            self.scale = min(1.0, round(self.scale + 0.1, 2))
        elif key in ("-", "_"):
            self.scale = max(0.2, round(self.scale - 0.1, 2))
        elif key in DIRS:
            fresh = now - self.last_evt > self.hold
            self.key, self.last_evt = key, now
            self.deadline = now + (self.first_hold if fresh else self.hold)

    def target(self, now):
        if self.key is None or now >= self.deadline:
            return [0.0, 0.0, 0.0]
        d, L, s = DIRS[self.key], self.lim, self.scale
        return [d[0] * L.vx * s, d[1] * L.vy * s, d[2] * L.w * s]

    def tick(self, now):
        dt = 0.05 if self.t is None else min(0.2, max(0.0, now - self.t))
        self.t = now
        tgt = self.target(now)
        for i, (acc, dec) in enumerate(((ACC_LIN, DEC_LIN), (ACC_LIN, DEC_LIN), (ACC_ANG, DEC_ANG))):
            c, g = self.cur[i], tgt[i]
            rate = acc if (abs(g) > abs(c) and g * c >= 0) else dec
            self.cur[i] = c + max(-rate * dt, min(rate * dt, g - c))
        return list(self.cur)


def run(robot, lim, tp, read_keys, clock, send, show=None):
    """The control loop. Returns why it ended: quit | fell | not-standing | sport-lost. Always ends with zero velocity."""
    nav = Nav(robot, lim, clock)
    t_fsm, bad_fsm, bad_vel, t_show = clock.time(), 0, 0, 0.0
    try:
        while True:
            now = clock.time()
            for k in read_keys():
                if k == "q":
                    return "quit"
                tp.feed(k, now)
            p = robot.pose()
            if p is not None and p[3] > lim.fall_tilt:
                return "fell"
            if p is None or p[5] > lim.stale:
                tp.key, tp.cur = None, [0.0, 0.0, 0.0]            # no fresh IMU: do not drive blind
            if now - t_fsm > 2.0:
                t_fsm = now
                code, f = robot.fsm()
                bad_fsm = bad_fsm + 1 if code != 0 else 0
                if code == 0 and f not in WALK_FSMS:
                    return "not-standing"
                if bad_fsm >= 3:
                    return "sport-lost"
            v = tp.tick(now)
            moving = any(abs(x) > 1e-3 for x in v)
            if moving or tp.moving:
                v = v if moving else [0.0, 0.0, 0.0]
                if send:
                    bad_vel = bad_vel + 1 if robot.velocity(*v, lim.pulse) != 0 else 0
                    if bad_vel >= 5:
                        return "sport-lost"
                tp.moving = moving
            if show and now - t_show > 0.2:
                t_show = now
                show(tp, v, p)
            clock.sleep(1.0 / lim.rate)
    finally:
        if send:
            for _ in range(3):
                robot.velocity(0.0, 0.0, 0.0, lim.pulse)
                clock.sleep(0.05)


def stdin_keys(fd):
    def read():
        out = []
        while select.select([fd], [], [], 0)[0]:
            data = os.read(fd, 64)
            if not data:
                break
            out += parse(data)
        return out
    return read


def show_line(send):
    def show(tp, v, p):
        pose = "no pose" if p is None else f"odom x {p[0]:+.2f} y {p[1]:+.2f}  yaw {math.degrees(p[2]):+.0f}  tilt {math.degrees(p[3]):.1f}"
        sys.stdout.write(f"\r\x1b[K{'SEND' if send else 'dry '}  vx {v[0]:+.2f}  vy {v[1]:+.2f}  w {v[2]:+.2f}  "
                         f"speed {int(tp.scale * 100)}%  | {pose}")
        sys.stdout.flush()
    return show


def selftest():
    class Clk:
        t = 0.0
        def time(self): return self.t
        def sleep(self, d): self.t += d

    class Bot:
        def __init__(self, clk, fsm=200, tilt=0.02, age=0.0, vel_rc=0):
            self.clk, self.f, self.tilt, self.age, self.rc, self.sent = clk, fsm, tilt, age, vel_rc, []
        def pose(self): return 0.0, 0.0, 0.0, self.tilt, 0.0, self.age
        def velocity(self, vx, vy, w, d): self.sent.append((self.clk.t, vx, vy, w)); return self.rc
        def fsm(self): return 0, self.f
        def mode(self): return 0, {"form": "0", "name": "ai"}

    def scripted(clk, events):
        ev = sorted(events)
        def read():
            out = []
            while ev and ev[0][0] <= clk.t:
                out.append(ev.pop(0)[1])
            return out
        return read

    def hold(key, t0, t1, rate=30.0, first_gap=None):
        ts, t = [t0], t0 + (first_gap if first_gap else 1 / rate)
        while t <= t1:
            ts.append(t); t += 1 / rate
        return [(x, key) for x in ts]

    bad = []
    def check(name, cond, info=""):
        print(f"  {'OK  ' if cond else 'FAIL'} {name} {info}")
        if not cond:
            bad.append(name)

    def go(events, until, **bot_kw):
        clk, lim = Clk(), Limits()
        bot, tp = Bot(clk, **bot_kw), Teleop(lim)
        read = scripted(clk, events + [(until, "q")])
        why = run(bot, lim, tp, read, clk, True)
        return bot, why, lim

    assert parse(b"\x1b[A\x1b[D w\x1bOB") == ["up", "left", " ", "w", "down"]
    check("parse arrows, wasd, space, application mode", True)

    bot, why, lim = go(hold("up", 0.0, 1.5, first_gap=0.5), 1.5)
    run_v = [s for s in bot.sent if 0.05 < s[0] < 1.45]
    check("forward held through the OS repeat gap: never zero", all(s[1] > 0 for s in run_v), f"min vx {min(s[1] for s in run_v):.3f}")
    check("forward max speed within limit", max(s[1] for s in bot.sent) <= lim.vx + 1e-9, f"{max(s[1] for s in bot.sent):.3f}")
    check("quit ends with zero velocity", bot.sent[-1][1:] == (0.0, 0.0, 0.0) and why == "quit")

    bot, why, lim = go(hold("up", 0.0, 0.5), 2.0)
    zero_at = next((s[0] for s in bot.sent if s[0] > 0.5 and s[1] == 0.0), None)
    check("release: stops within 0.35 s hold + ramp-down", zero_at is not None and zero_at < 1.1, f"zero at {zero_at}")

    for key, idx, sign, name in (("down", 1, -1, "backward"), ("left", 3, 1, "turn left"), ("right", 3, -1, "turn right"),
                                 ("a", 2, 1, "strafe left"), ("d", 2, -1, "strafe right")):
        bot, _, _ = go(hold(key, 0.0, 1.0), 1.0)
        peak = max((s[idx] * sign for s in bot.sent), default=0)
        others = max(abs(s[j]) for s in bot.sent for j in (1, 2, 3) if j != idx)
        check(f"{name}: right axis and sign, no other axis", peak > 0.05 and others < 1e-9, f"peak {peak:.2f}")

    bot, _, _ = go(hold("up", 0.0, 0.65) + [(0.7, " ")], 1.5)
    after = [s for s in bot.sent if 0.7 <= s[0] < 0.76]
    check("space stops at once", after and after[0][1] == 0.0, f"{after[:1]}")

    bot, _, lim = go(hold("up", 0.0, 1.0) + [(0.0, "+")] * 6, 1.0)
    check("speed up clamps at 100 %", abs(max(s[1] for s in bot.sent) - lim.vx) < 1e-6)
    bot, _, lim = go(hold("up", 0.0, 1.0) + [(0.0, "-")] * 9, 1.0)
    check("speed down clamps at 20 %", abs(max(s[1] for s in bot.sent) - lim.vx * 0.2) < 1e-6)

    bot, why, _ = go(hold("up", 0.0, 1.0), 2.0, tilt=math.radians(40))
    check("tilt over 35 deg: exits 'fell', zero sent, nothing driven", why == "fell" and all(s[1:] == (0, 0, 0) for s in bot.sent), why)
    bot, why, _ = go(hold("up", 0.0, 1.0), 2.0, age=1.0)
    check("stale IMU: never drives", why == "quit" and all(s[1:] == (0, 0, 0) for s in bot.sent))
    bot, why, _ = go(hold("up", 0.0, 3.0), 4.0, fsm=0)
    check("FSM left 200/500: exits 'not-standing'", why == "not-standing", why)
    bot, why, _ = go(hold("up", 0.0, 3.0), 4.0, vel_rc=3102)
    check("SetVelocity failing: exits 'sport-lost'", why == "sport-lost", why)

    clk, lim = Clk(), Limits()
    bot = Bot(clk)
    run(bot, lim, Teleop(lim), scripted(clk, hold("up", 0.0, 1.0) + [(1.0, "q")]), clk, False)
    check("dry run sends nothing", bot.sent == [])
    print("SELFTEST PASSED" if not bad else f"SELFTEST FAILED: {bad}")
    return 0 if not bad else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--iface", default=os.environ.get("G1_IFACE", "enp7s0"))
    ap.add_argument("--go", action="store_true", help="actually send velocities (default: dry, shows what it would send)")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--hold", type=float, default=0.35, help="s a key press keeps the robot moving; repeats renew it")
    ap.add_argument("--first-hold", type=float, default=0.55, help="s the first press holds (bridges the OS key-repeat delay)")
    ap.add_argument("--speed", type=float, default=0.7, help="start speed, 0.2..1.0 of the top speeds below")
    ap.add_argument("--vx", type=float, help=f"top forward/back speed m/s (default {Limits.vx}, ceiling {CEIL[0]})")
    ap.add_argument("--vy", type=float, help=f"top strafe speed m/s (default {Limits.vy}, ceiling {CEIL[1]})")
    ap.add_argument("--w", type=float, help=f"top turn rate rad/s (default {Limits.w}, ceiling {CEIL[2]})")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not sys.stdin.isatty():
        log("needs a real terminal (it reads single key presses)"); return 2

    from g1_nav import Robot
    robot = Robot(a.iface)
    t0 = time.time()
    while robot.pose() is None and time.time() - t0 < 3:
        time.sleep(0.05)
    if robot.pose() is None:
        log("no rt/lowstate or rt/odommodestate: not driving"); return 2
    lim = Limits()
    for name, val, ceil in zip(("vx", "vy", "w"), (a.vx, a.vy, a.w), CEIL):
        if val is not None:
            if not 0.1 <= val <= ceil:
                log(f"--{name} {val} outside 0.1..{ceil}: not driving"); return 2
            setattr(lim, name, val)
    ok, why = Nav(robot, lim).ready()
    log(f"ready: {ok}  ({why})")
    if not ok:
        log("not standing in ai mode (FSM 200/500): stand it first (g1_ai_stand.py --steps 1,4,200)"); return 3
    s = max(0.2, min(1.0, a.speed))
    log(f"top speeds: fwd {lim.vx} m/s, side {lim.vy} m/s, turn {lim.w} rad/s; start at {int(s * 100)} %: "
        f"fwd {lim.vx * s:.2f}, side {lim.vy * s:.2f}, turn {lim.w * s:.2f}")
    if a.go and input("Robot standing and the rope ready? Type y to drive: ").strip().lower() != "y":
        log("not armed"); return 0
    print("UP/DOWN forward/back   LEFT/RIGHT turn   A/D strafe   SPACE stop   +/- speed   Q quit"
          + ("" if a.go else "   [DRY: nothing is sent]"))
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tp = Teleop(lim, a.hold, a.first_hold, s)
    try:
        tty.setcbreak(fd)
        why = run(robot, lim, tp, stdin_keys(fd), time, a.go, show_line(a.go))
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    print()
    log(f"stopped: {why}")
    return 0 if why == "quit" else 4


if __name__ == "__main__":
    sys.exit(main())
