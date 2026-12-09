# g1-teleop

Drive a **Unitree G1** from your keyboard through Unitree's own built-in controller ("ai" mode), plus a small
relative-move wrapper (`move(dx, dy, dyaw)`) and a script that stands the robot up. Everything talks to the robot over
DDS with Unitree's Python SDK. No policy, no simulator, no extra services.

```
UP / W   forward        DOWN / S   backward       LEFT  turn left        RIGHT  turn right
A / D    strafe left / right        SPACE  stop    + / -  speed (20..100 %)       Q  quit
```

> **This moves a real, heavy, fast-falling robot.** Read [Safety](#safety) before running anything with `--go`.
> Do your first runs on a gantry or harness, with the feet able to carry weight and the rope slack enough to only catch a fall.
> This is an independent project, not affiliated with or endorsed by Unitree. It comes with no warranty (see [LICENSE](LICENSE)).

## What is in the repo

| File | What it does |
|---|---|
| `g1_teleop.py` | Keyboard teleop (SetVelocity pulses). Dry by default, `--go` to drive. |
| `g1_nav.py` | `Nav.move(dx, dy, dyaw)`: closed-loop relative move that returns the achieved displacement and a status. Also `--probe` (read-only pose print). |
| `g1_ai_stand.py` | Stands the robot via FSM ids (damp, lock-stand, balance) with a tilt / leg-speed guard. `--status` is read-only. |

## Requirements

- A Unitree **G1** (tested on a 29-DoF G1) that is **in ai mode** (Unitree's default motion service, the one the remote controller uses), **not** in debug / low-level mode.
- A PC on the robot's network (wired Ethernet, the robot's default subnet is `192.168.123.0/24`; give the PC a fixed address in it, for example `192.168.123.99`).
- Python 3.8+ (tested on 3.11), Linux, a real terminal (the teleop reads single key presses).
- [`unitree_sdk2_python`](https://github.com/unitreerobotics/unitree_sdk2_python) (BSD-3, not on PyPI) with `cyclonedds==0.10.2`, and `numpy`.

## Install

Use an isolated virtual environment, for example with [uv](https://docs.astral.sh/uv/):

```bash
git clone https://github.com/patuan07/g1-teleop && cd g1-teleop
uv venv --python 3.11 .venv && source .venv/bin/activate
git clone https://github.com/unitreerobotics/unitree_sdk2_python
uv pip install -e ./unitree_sdk2_python numpy
```

`cyclonedds==0.10.2` is pulled in by the SDK. If its wheel does not build on your machine, follow the SDK's own README
(it may need `CYCLONEDDS_HOME` pointing at a CycloneDDS build).

Check the install without a robot:

```bash
python g1_teleop.py --selftest      # control loop, key handling, safety exits (fake robot)
python g1_nav.py --selftest         # relative-move controller (fake robot)
```

## Quick start

Set your network interface once (the one wired to the robot; find it with `ip a`). The default is `enp7s0`:

```bash
export G1_IFACE=eth0        # or pass --iface eth0 to every script
```

1. **Look first, read-only.** Prints the control mode, FSM id, knee angles and tilt, and sends nothing:
   ```bash
   python g1_ai_stand.py --status
   ```
   You want `CheckMode (0, {'name': 'ai'...})` and an FSM id read back.
2. **Stand the robot** (skip if it is already standing in FSM 200). Rope on, then:
   ```bash
   python g1_ai_stand.py --steps 1,4,200
   ```
   That is damp, then lock-stand, then balance. A guard sends Damp and stops if tilt or leg speed jumps.
3. **Dry-run the teleop.** It reads the robot and shows what it *would* send:
   ```bash
   python g1_teleop.py
   ```
4. **Drive.** It asks you to type `y`, then the keys are live:
   ```bash
   python g1_teleop.py --go --speed 0.5
   ```

### Options

| Option | Default | Meaning |
|---|---|---|
| `--go` | off | Actually send velocities. Without it, nothing is sent. |
| `--iface` | `$G1_IFACE` or `enp7s0` | Network interface wired to the robot. |
| `--speed` | `0.7` | Start speed, 0.2 to 1.0 of the top speeds. `+` / `-` change it while driving. |
| `--vx` / `--vy` / `--w` | 0.30 / 0.20 / 0.50 | Top forward, sideways (m/s) and turn (rad/s) speeds. Ceilings 2.0 / 1.0 / 1.5, values below 0.1 are refused. |
| `--hold` | `0.35` | Seconds a key press keeps the robot moving (see below). |
| `--first-hold` | `0.55` | Seconds the first press holds, to bridge the OS key-repeat delay. |

Raise the speeds in steps, for example `--vx 1.0 --vy 0.6 --speed 0.3`, and press `+` as it behaves. The gait seems not to
walk slower than about 0.1 m/s and 0.2 rad/s, so very low settings just march on the spot.

## How the teleop works and what protects you

A terminal delivers key repeats but never key *release*. So each press keeps the robot moving for `--hold` seconds and
every repeat renews that; let go and the robot stops about `--hold` seconds later. The newest key wins (a terminal repeats
only one key at a time, so there are no diagonals). Speed ramps up and down, it does not jump.

Every `SetVelocity` is a **0.3 s pulse**, so if the script, the PC or the link dies, the robot stops walking by itself.
The loop sends zero and exits when:

- tilt goes above 35 degrees,
- the IMU data is older than 0.5 s,
- the FSM is no longer 200 or 500 (the robot is no longer standing and walking),
- the sport service stops answering (5 failed commands in a row, or 3 failed FSM reads),
- you press `Q`, `SPACE` (stops, keeps running), or `Ctrl-C`.

**Ctrl-C does not drop the robot.** It sends zero velocity and exits. The robot keeps standing and balancing in FSM 200;
nothing here sends Damp or changes the FSM (only `g1_ai_stand.py` does, and only its own guard).

## Relative moves: `g1_nav.py`

For a higher-level planner that says "go 1 m forward, turn 30 degrees":

```python
from g1_nav import Robot, Nav
nav = Nav(Robot("eth0"))
result = nav.move(1.0, 0.0, 30.0)     # dx forward m, dy left m, dyaw counter-clockwise degrees (robot frame at call time)
# {'status': 'reached', 'target': [...], 'achieved': [dx, dy, dyaw_deg], 'error': [...], 'time': s}
```

Translation and rotation run **at the same time** (a body-frame P controller at 20 Hz on x, y and yaw), so the path is a
curve, not "walk, then turn". It never raises and always stops and settles at the end. `status` is one of
`reached | timeout | blocked | fell | no_pose | no_state | refused`.

```bash
python g1_nav.py --probe 5                    # read-only: print odom + IMU yaw for 5 s
python g1_nav.py --move 0.3 0 0               # dry run: checks and prints, sends nothing
python g1_nav.py --move 0.3 0 0 --go          # one real move
python g1_nav.py --move -3 2 180 --max-dist 4 --vx 0.6 --vy 0.4 --go
```

Defaults: at most 2 m and 180 degrees per call (`--max-dist` up to 5 m), 5 cm / 3 degrees tolerance, stops after 3 s without
progress (`blocked`).

**Pose source.** x and y come from the `rt/odommodestate` topic (`SportModeState_.position`); heading comes from the pelvis
IMU in `rt/lowstate`. Position is odometry: it drifts, it can jump while the feet are off the ground (for example when
standing up on a gantry), and `reached` only means the odometry agrees with the goal. Check it against a tape measure
before relying on it. There is **no obstacle avoidance** anywhere in this repo.

## G1 facts this repo relies on

- **On the tested firmware the G1 locomotion API is served under the service name `"sport"`, not `"loco"`.** The SDK's
  `LocoClient` talks to `"loco"` and gets `3102` (`RPC_ERR_CLIENT_SEND`, nobody is serving it), so its `SetFsmId`
  never arrives. The scripts here use the same API ids on `"sport"` (version `1.0.0.0`): 7001 get FSM id, 7002 get FSM
  mode, 7101 set FSM id, 7105 set velocity (`{"velocity": [vx, vy, omega], "duration": s}`). If your firmware answers on
  `"loco"` instead, change the service name in `g1_ai_stand.py` (`Sport.__init__`).
- FSM ids used: `0` zero torque, `1` damp, `4` lock-stand ("ready"), `200` start (balancing), `500` walk. `4` only locks a
  pose (a hanging robot ends up tilted); `200` is the balance controller. Standing up from limp worked as `1 -> 4 -> 200`.
- SetVelocity worked in FSM 200 on the tested robot. If it does nothing on yours, try FSM 500 (`--steps 500`).

## Tested, and not tested

Tested by the author on **one G1 on a gantry**: standing via `1,4,200`; `move` forward 0.3 m, sideways 0.2 m and a 30
degree turn (all reported `reached` within tolerance; only the 0.3 m forward move was checked against the floor, and it
matched). The keyboard teleop ran at the default speeds (up to 0.3 m/s), where the robot mostly marched on the spot.
Not characterised: higher speeds, walking backward at speed, long moves (the `--max-dist` options were only dry-run
checked), odometry drift over many moves, and anything on a robot without a gantry.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `SetFsmId(...) -> 3102` | Wrong service name for your firmware, or the service is not up yet (after a mode switch it can take several seconds). |
| `ready: False` / "not standing in ai mode" | Robot is not in ai mode, or the FSM is not 200 / 500. Stand it with `g1_ai_stand.py --steps 1,4,200`. |
| `no rt/lowstate` | Wrong `--iface` / `G1_IFACE`, cable, or the PC is not on `192.168.123.0/24`. |
| "needs a real terminal" | Run the teleop in an interactive terminal, not through a pipe or an IDE output pane. |
| Robot stutters on the first press | OS key-repeat delay is longer than `--first-hold`. Raise it or run `xset r rate 200 30`. |
| Speed stays at the start value | Press `+` (or `=`) *before* holding an arrow; pressing it while holding an arrow stops that arrow's repeat. |
| Marches on the spot | Commanded speed is below what the gait can walk, or the rope is carrying the weight. |

## Safety

- Gantry or harness for the first runs. Know where the e-stop / remote's damp command is before you start.
- Never run `--go` with people in front of or beside the robot.
- The tilt guard reacts after the robot has already started to tip. Keep speeds low until you know how it behaves.
- Anything faster than the defaults is your responsibility. Raise one step at a time, with `SPACE` under your thumb.

## License

MIT, see [LICENSE](LICENSE). Uses [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) (BSD-3-Clause)
at runtime; it is not included in this repo.
