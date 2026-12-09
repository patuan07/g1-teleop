#!/usr/bin/env python3
"""Stand the G1 up through Unitree's built-in controller (ai mode), one FSM step at a time. Test it on a gantry first.

On this robot's firmware the loco API is served under the service name "sport", NOT "loco" (found on one G1:
ServiceList has ai_sport running, rt/api/loco/request has no server, the SDK's G1 API ids answer on "sport").
unitree_sdk2py's LocoClient talks to "loco", so its SetFsmId never arrives here. This script uses the same API ids
(7101 SetFsmId, 7001 GetFsmId) on the "sport" service.

    python g1_ai_stand.py --status                 # read-only: ai mode, FSM id, pose
    python g1_ai_stand.py --steps 1,4              # damping, then FSM 4 (ready / lock standing)
    python g1_ai_stand.py --steps 1,4,200          # ... then FSM 200 (start / balance): the state g1_teleop needs

Every FSM id is sent one at a time; return code and the FSM id read back are printed. After each step it watches
tilt and leg joint speed for --watch s; if tilt grows by > --tilt-max deg or a leg joint exceeds --dq-max rad/s it
sends Damp (FSM 1) and stops. Ids (Unitree G1 docs / SDK): 0 zero torque, 1 damping, 2 squat, 3 sit, 4 lock standing
(ready), 200 start (SDK example), 500 walk, 702 lie2stand, 706 squat2stand. Not every id works from every state.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.rpc.client import Client
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from unitree_sdk2py.g1.loco.g1_loco_api import (ROBOT_API_ID_LOCO_GET_FSM_ID, ROBOT_API_ID_LOCO_GET_FSM_MODE,
                                                ROBOT_API_ID_LOCO_SET_FSM_ID)

KNEE = [3, 9]
LEG = list(range(12))


def log(m):
    print(f"[ai-stand {time.strftime('%H:%M:%S')}] {m}", flush=True)


class Sport(Client):
    def __init__(self):
        super().__init__("sport", False)

    def Init(self):
        self._SetApiVerson("1.0.0.0")
        for i in (ROBOT_API_ID_LOCO_GET_FSM_ID, ROBOT_API_ID_LOCO_GET_FSM_MODE, ROBOT_API_ID_LOCO_SET_FSM_ID):
            self._RegistApi(i, 0)

    def get(self, api):
        code, data = self._Call(api, json.dumps({}))
        try:
            return code, json.loads(data)["data"] if data else None
        except Exception:
            return code, data

    def fsm(self):
        return self.get(ROBOT_API_ID_LOCO_GET_FSM_ID)

    def set_fsm(self, i):
        code, _ = self._Call(ROBOT_API_ID_LOCO_SET_FSM_ID, json.dumps({"data": i}))
        return code


def tilt(m):
    w, x, y, z = m.imu_state.quaternion
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--iface", default=os.environ.get("G1_IFACE", "enp7s0"))
    ap.add_argument("--status", action="store_true", help="read-only: print mode, FSM id and pose, send nothing")
    ap.add_argument("--steps", default="", help="comma list of FSM ids to send in order, e.g. 1,4")
    ap.add_argument("--watch", type=float, default=6.0, help="seconds to watch after each step")
    ap.add_argument("--tilt-max", type=float, default=12.0, help="deg of tilt growth that triggers Damp")
    ap.add_argument("--dq-max", type=float, default=15.0, help="rad/s leg joint speed that triggers Damp")
    ap.add_argument("--grace", type=float, default=1.5, help="s after each command during which leg speed is not checked (the controller's own transition move)")
    a = ap.parse_args()

    ChannelFactoryInitialize(0, a.iface)
    box = {}
    ChannelSubscriber("rt/lowstate", LowState_).Init(lambda m: box.__setitem__("m", m), 10)
    msc = MotionSwitcherClient(); msc.SetTimeout(3.0); msc.Init()
    sp = Sport(); sp.SetTimeout(3.0); sp.Init()
    time.sleep(1.0)
    if "m" not in box:
        log("no rt/lowstate"); return 2
    mode = msc.CheckMode()
    f0 = sp.fsm()
    m = box["m"]
    q = np.array([m.motor_state[i].q for i in range(29)])
    tau = np.abs([m.motor_state[i].tau_est for i in range(12)]).sum()
    log(f"CheckMode {mode}; FSM id {f0}; knee {np.degrees(q[KNEE]).round(0)} deg; tilt {tilt(m):.1f}; leg |tau| sum {tau:.1f} Nm")
    if a.status or not a.steps:
        return 0
    if not (mode[0] == 0 and mode[1] and mode[1].get("name") == "ai") or f0[0] != 0:
        log("ai mode / sport service not answering: not sending anything"); return 3

    t0_tilt = tilt(box["m"])
    for step in [int(s) for s in a.steps.split(",") if s.strip()]:
        code = sp.set_fsm(step)
        log(f"SetFsmId({step}) -> {code}")
        if code != 0:
            log("command was not accepted; stopping here"); return 4
        t_cmd = time.time()
        t_end = t_cmd + a.watch
        last = 0.0
        while time.time() < t_end:
            time.sleep(0.05)
            m = box["m"]
            dq = max(abs(m.motor_state[i].dq) for i in LEG)
            tl = tilt(m) - t0_tilt
            if tl > a.tilt_max or (dq > a.dq_max and time.time() - t_cmd > a.grace):
                log(f"!! tilt +{tl:.1f} deg / leg speed {dq:.1f} rad/s over the limit: Damp and stop")
                log(f"SetFsmId(1) -> {sp.set_fsm(1)}")
                return 5
            if time.time() - last > 1.0:
                last = time.time()
                qq = np.array([m.motor_state[i].q for i in range(29)])
                tt = np.abs([m.motor_state[i].tau_est for i in range(12)]).sum()
                log(f"  FSM {sp.fsm()[1]}  knee {np.degrees(qq[KNEE]).round(0)} deg  hipP {np.degrees(qq[[0, 6]]).round(0)}  "
                    f"tilt {tilt(m):.1f}  legdq {dq:.1f}  leg|tau| {tt:.0f} Nm")
    log("done; nothing further sent")
    return 0


if __name__ == "__main__":
    sys.exit(main())
