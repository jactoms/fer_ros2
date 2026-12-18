# Handover on the real robot with a simulated hand

2026-12-18, branches `adaptive_handover` (this repository) and `main`
(`fer_handover_experiments`, checked out in `data/`). Goal: run the handover on the real arm with
the simulated hand and switch scenarios and settings from one terminal.

The runs work, and a bug in Follow's `HOLD` mode was found and fixed. Open: the arm still moves
for a moment after the hand has left, and the cause is not known. Find it before a real person's
hand is used.

## Running it

In the container, with nobody within reach and the emergency stop in hand:

```bash
ros2 run fer_handover_demo handover_real.py --robot-ip <FCI address> \
    --scenario R5_slow_reach --follow-speed 0.2 --orientation-mode full --debug
```

The script starts the robot (`handover_robot.launch.py`, stage `F`), the simulated hand and RViz,
then shows a menu. Nothing moves before `r` or `h`.

| Menu | What it does |
|---|---|
| `r`, `h` | one handover, home only (**both move the arm**) |
| `s <name>`, `seed <n>`, `l` | choose the scenario and its seed, list the scenarios |
| `speed <x>`, `mode hold\|full`, `offset <m>` | Follow's speed scaling, orientation mode, gripper height above the hand |
| `release on\|off` | send the release signal once the arm has settled (a message only, the gripper does not open) |
| `debug on\|off` | print distance, speeds and data ages during Follow, then a summary |
| `q` | quit; stops the robot programs and the hand |

Ctrl+C during a motion cancels it. The anticipation variant is chosen at the start only
(`--variant v1|v2`). All options: README of `fer_handover_demo`.

- Orientation mode `full` is refused above speed 0.3.
- `H1` to `H4` are for the wide workspace. With the current box the hand is outside it and the arm
  holds.

## Bug: goal point in `HOLD` with a turned hand

Follow's `HOLD` keeps the goal straight above the hand. `handover_target` and `handover_settled`
always turned the offset with the hand, which is right only for `FULL`. With a turned hand they
placed the goal elsewhere than Follow:

- The arm never counted as settled, so no release signal could be sent.
- When the hand pulled away, the target froze 62 mm beside the gripper and the arm moved towards it.

Fix (`091a6da`): the parameter `offset_turns`, set from the orientation mode. `offset` and
`offset_turns` can change while the nodes run. `HOLD` assumes that the hand starts in about the
base frame's orientation, as the simulated hand does; a tracked hand may not.

Scenario N4, seed 1, speed 0.2, offset 10 cm, v1, one run each:

| | `hold` before | `hold` after | `full` |
|---|---|---|---|
| First settled | never | 3.2 s, 3.1 mm | 3.3 s, 3.4 mm |
| Goal distance when the hand pulls away | 62 mm | 3 mm | 2 mm |
| Arm's top speed after the hand has left | 0.16 m/s | 0.09 m/s | 0.07 m/s |

`colcon test` for `fer_handover` passes with the fix (`cppcheck` skipped).

## Other results

- **Accuracy:** 3 to 4 mm from the goal when settled, in most runs.
- **Offset 8 cm** (`--offset 0.08`): R5 and C1 settled at 3.2 mm.
- **v2:** one R5 run, settled at 3.3 mm. Little difference from v1 is expected:
  `cv_horizon_max` caps its look-ahead at 0.15 s, and v1 uses 0.14 s.
- **Speed:** in C5 the hand peaks at about 0.88 m/s (from the scenario). At speed 0.3 the arm
  reaches roughly 0.29 m/s sideways (estimated from the joint limit), so it lags during a crossing
  and catches up when the hand stops.
- **Status `BRAKING`** is normal: Follow limits the approach so that the arm can stop at the goal.
  Old data shows as `TCP_STALE` or `TARGET_STALE`.
- **Old arm pose:** in one C5 run the pose from TF was up to 0.362 s old; the arm braked, then
  followed again. In the other runs checked it stayed below the 0.1 s limit.

## Open points

1. **Movement after the hand has left.** Up to 0.09 m/s for about half a second, very roughly
   5 cm, estimated from the printed speeds. It happens in `hold` and in `full`. The debug summary
   now measures it (how far, which way, and the goal the target stopped at).
2. **Distance grows just after the reach** (N4: 156 to 191 mm at 1.3 to 1.6 s). Probably the arm
   copies the hand's speed and runs on when the hand stops; not checked.
3. **Network setting not active** at the last check: the `eno1` interrupts were on core 0. It needs
   `sudo` and is lost at every reboot (`2026-11-26_Observations.md`). Until it is set, do not start
   `ros2 bag record` while the robot runs.
4. **Control loop overruns** of about 1.0 to 1.6 ms still occur, 0 to 4 in the runs checked. None of
   these runs was aborted by the robot.
5. **Not tested on the robot:** the debug measurement of point 1 (not committed yet) and the menu
   command `offset`.
6. **`docker/run_driver_with_network_config.sh`** still expects a checkout folder named `fer_ros2`.
   `build_image.sh` and `run_container.sh` now use the name of the folder they are in.

## Next steps

1. With debug on, run N4 in `hold`, then C5, then C5 with `offset 0.08`; find the cause of open
   point 1.
2. Compare `hold` with `full` on N4, and v1 with v2 on R6 and C4: three runs each, everything else
   the same.
3. Decide whether the RViz layout (`8a2990c`: small window, display list hidden) is meant for
   everyone; if not, revert it.

## Commits

Pushed on 2026-12-18.

| Repository | Commit | What |
|---|---|---|
| `fer_ros2` | `091a6da` | goal offset in Follow `HOLD` |
| | `9fcf802`, `5239906`, `e017f91` | Docker: image and container named after the checkout's folder |
| | `8a2990c` | RViz layout |
| `fer_handover_experiments` | `27af2b4` | `handover_real.py` |
| | `ccbc539` | menu command `offset`; mode and offset reach the handover nodes |
