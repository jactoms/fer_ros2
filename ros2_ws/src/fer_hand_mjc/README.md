# fer_hand_mjc: the hand simulation

The MuJoCo simulation of the human hand for the handover: a scripted hand whose position and
orientation it publishes on ROS 2 and as TF, the black-box 6-D hand pose that `/motion/follow`
reads.
Its main mode is `scenario`: a literature-based simulated receiver (sum of minimum-jerk units,
seeded scenario files, see "Hand scenarios" below); `static`, `sine` and `random` stay as smoke
tests.
It does not use the robot, `ros2_control` or the bringup. It is a normal ROS 2 node in the dev
container, so every node on the DDS domain sees its topics.

## Scene (`models/`)

| File | Content |
|---|---|
| `hand_mjc_world.xml` | World: physics options, view, floor, light, origin axes (0, 0, 0; x red, y green, z blue, 0.2 m) |
| `hand_scene.xml` | Includes the world; body `hand` at (0.45, 0, 0.35): one block of 10 × 8 × 3 cm (skin colour), long side along x, so its turning is visible |

The hand is a mocap body: the node places and turns it every physics step, no forces act on it,
and it does not collide. The pose published is read back from MuJoCo (`xpos`, `xquat`). The
hand frame's origin is the block's centre; at the rest orientation it is aligned with the world
frame (x towards the receiver, the forearm axis; z up). The rest orientation stands for the forearm
in its neutral (mid) rotation, so turns about x are pronation/supination from neutral; the block's
flat side up is a visual convention, not a palm facing up.

## Clock

One clock with the robot: the hand moves along the node's ROS clock and stamps its messages with
it. With `use_sim_time:=true` (launch argument; the handover launch files set it when the robot
runs in MuJoCo) that is the robot simulation's `/clock`, so the hand slows down and speeds up
with the simulation and every stamp is comparable with the robot's. Without it, wall time (the
hand alone, or with the real robot). With `use_sim_time` the hand waits at rest until the first
`/clock` message.

## Interfaces

| Interface | Type | Content |
|---|---|---|
| `/hand_mjc/position` | `geometry_msgs/PointStamped` (pub, 100 Hz) | Hand centre, `frame_id: world` |
| `/hand_mjc/pose` | `geometry_msgs/PoseWithCovarianceStamped` (pub, 100 Hz) | The hand pose as a tracker measurement (`frame_id: world`, covariance 0: exact): what `fer_handover`'s estimator and fault injector read |
| `/hand_mjc/marker` | `visualization_msgs/Marker` (pub, 10 Hz) | The hand with its MuJoCo shapes and colour (one marker per geom: the block), locked to the `hand` TF frame so RViz draws it exactly where TF is; shown in the robot RViz (`fer_moveit/rviz/moveit_conf.rviz`) and the hand RViz |
| TF `world → hand` | tf | The hand pose: position and orientation |
| TF `base → world` | tf_static | From the launch file (`parent_frame`, identity): links the hand to the robot's TF tree, so `/motion/follow` and the robot RViz see `hand`. On the real robot the tracker's calibrated camera pose takes this place |
| `/hand_mjc/target` | `geometry_msgs/PointStamped` (sub) | Moves the hand there; overrides `motion` from then on |
| `/hand_mjc/start` | `std_msgs/Empty` (sub, scenario mode) | t = 0 of the scenario (with `autostart: false`); every start restarts it. A test driver sends it together with the robot goal |
| `/hand_mjc/twist` | `geometry_msgs/TwistStamped` (pub, scenario mode) | True hand velocity and angular velocity (world frame, analytic), for analysis only (ground truth for the Kalman filter); the robot side never reads it |
| `/hand_mjc/event` | `std_msgs/String` (pub, scenario mode) | JSON per scenario event (start, reach, target_change, present, jump, withdraw, end) with `t`, `scenario_time`, `stamp`, `sim_time` |
| `/hand_mjc/scenario` | `std_msgs/String` (pub, transient local, scenario mode) | The resolved scenario as JSON (every drawn value and unit): recorded in every bag, rebuildable offline |

## Hand motions (`motion`)

| Motion | Movement (defaults) | Parameters |
|---|---|---|
| `static` | Holds `start_position` (0.45, 0, 0.35) | |
| `sine` | Oscillates around it: ±0.10 / ±0.25 / ±0.04 m in x / y / z at 0.08 Hz (12.5 s period, peak speed 0.14 m/s); with `sine_rotation_amplitude` (rotation vector, rad; default none) it also turns back and forth, in phase | `sine_amplitude`, `sine_frequency`, `sine_rotation_amplitude` |
| `scenario` | A scenario file (`scenario_file`, a name in `share/fer_hand_mjc/scenarios` or a path), drawn once with `seed`; starts at `/hand_mjc/start` or at once with `autostart` | `scenario_file`, `seed`, `autostart` |
| `random` | Moves at 0.1 m/s to random waypoints in the box `random_center` ± `random_range`, a new one on arrival. `hand_mjc.yaml`: around the robot, x −0.45…0.55, y −0.55…0.55, z 0.31…0.39 m, but never through it: the hand centre stays more than `random_keepout_radius` (0.3 m) from the base axis, the straight paths between waypoints included | `random_center` (default `start_position`), `random_range`, `random_keepout_radius` (0: off), `random_speed`, `random_seed` (same seed, same path) |

`hand_speed:=<m/s>` on the launch file sets the speed without editing the yaml: `random_speed`
for `random`, the peak speed for `sine` (it sets `sine_frequency` from `sine_amplitude`).

The defaults are a handover height: with the gripper 10 cm above the hand (`/motion/follow` with
`offset: {z: 0.1}`), the gripper stays inside the Follow workspace of `fer_moveit`
(z ≤ 0.50 m in `base`); `test/test_motions.py` checks it. The `random` box of `hand_mjc.yaml` is
larger than that workspace (x 0.25…0.60, y ±0.30 m): while the hand is outside it, the gripper
holds.

Between this hand and Follow, `fer_handover` can add a realistic tracker (`hand_faults`: noise,
dropouts, outliers → TF `hand_noisy`), the Kalman filter (`hand_estimator` → TF `hand_filtered`)
and the handover target (`handover_target`: distance blend, stop on retreat → TF
`handover_target`); see its README.

All parameters are in `config/hand_mjc.yaml`.

## Hand scenarios (`motion: scenario`)

The hand position is the
rest point plus a sum of minimum-jerk units (superposed; sub-movements may overlap),
evaluated analytically at the scenario time:
smooth by construction, the same at any step rate, and the same for the same seed.

| File | Class | What the hand does |
|---|---|---|
| `scenarios/N1_reach_present.yaml` | N (human-like) | wait 0.2–0.4 s, minimum-jerk reach (0.8–1.4 s, peak slightly before the middle, speed-dependent end-point scatter with a corrective sub-movement), present 8 s, withdraw |
| `scenarios/N2_present_drift.yaml` | N | as N1, presenting 10 s with a slow drift (1–3 cm/s) within 5 cm |
| `scenarios/N3_speed_levels.yaml` | N | as N1 at three reach durations 1.4 / 0.9 / 0.5 s; report per level |
| `scenarios/P1_target_change.yaml` | P (perturbed) | the target moves 5–20 cm 10–300 ms after the reach starts (double-step), added on top of the running reach |
| `scenarios/N4_present_turn.yaml` | N | as N2 (position), and the hand turns: during the reach (forearm ±34°, wrist ±11°, vertical ±17°), slow orientation drift while presenting, a deliberate forearm turn of 29° or 46° in 0.6–1.0 s, back to the rest orientation on withdraw at ≤ 2.5 rad/s (amounts *swept*, turning during the reach *literature*). The sum is bounded by the region check (forearm ±50°). For Follow HOLD vs FULL |
| `scenarios/S1_jump.yaml` | S (stress, not physical) | presents, then a 10 cm step jump, presents again |
| `scenarios/S2_turn_jump.yaml` | S | presents, then a 30° step of the orientation about the vertical, then one about the forearm axis; the orientation counterpart of S1 |
| `scenarios/C1_cross_lr.yaml` … `C9_side_then_curve.yaml` | campaign | the hand crosses in front of the robot after presenting: left → right, right → left, through and out of the box (C3), turning back halfway (C4), curved (C5), far (C6), near (C7), fast (C8); C9 goes to one side and curves round in front. For the retreat rules (a crossing must not stop the robot) |
| `scenarios/H1_high.yaml` … `H4_high_cross.yaml` | campaign | hands outside the current box but inside the wide one: high, far to the side, far and low, a crossing at height |
| `scenarios/W1_abort.yaml`, `W2_pull_back.yaml`, `E1_stop_early.yaml` | campaign | aborted reach (comes, then goes back), pull back 13 cm while presenting and return, a reach that stops 10 cm short |
| `scenarios/R1_early_peak.yaml` … `R8_fast_reach.yaml`, `L1_shift.yaml` | campaign | reach shapes: early peak, long, corrected, slow, hesitation, sideways entry from outside the box (R7), fast; L1 slides 20 cm sideways while presenting |
| `scenarios/regions.yaml` | | Regions `default` and `wide` (the wide Follow box with its reach limit `follow_reach`): transfer and rest boxes, Follow workspace with the gripper 10 cm above, keep-out radius, z_min, speed limit 2 m/s, turning-speed limit 3.5 rad/s, turn bound `max_turn` (forearm ±50°, wrist ±40°, vertical ±30° from rest); every draw is checked against it (redrawn otherwise) |

Every value in a scenario file is a fixed number or a spec (`{uniform: [lo, hi]}`, `{choice:
[...]}`, `{normal: [m, sd], min:, max:}`, `{region: transfer}`, `{norm: ..., plane: xy}`); each
carries a comment with its label (literature / data / swept) and source. Phases: `wait`, `reach`,
`change`, `present`, `turn`, `jump` (class S only), `withdraw`; or `replay` of a recorded
trajectory in the `fer_hand_replay v1` CSV format (`scenario/replay.py`; with the optional
quaternion columns the orientation is replayed too), with time scaling.

**Orientation** (`scenario/rotation.py`, `timeline.py`): a unit can also turn the hand, by a
rotation vector (axis × angle, rad, world frame) with the unit's own minimum-jerk shape: `reach`
`turn`, the `turn` phase, `present` `turn_drift_speed`, `jump` `turn`; `withdraw` turns back to
the rest orientation, at a peak of at most 2.5 rad/s (a large turn back then takes longer than
the withdraw's reach). The turns are composed in the order of their start, each about its fixed
world axis, so every turn is exactly its angle. The minimum-jerk shape is an approximation for
rotations (its evidence is for position; wrist rotations are less smooth). Scenarios without a turn draw the same values
with the same seed as before.

```bash
ros2 launch fer_hand_mjc hand_mjc.launch.py scenario:=N1_reach_present seed:=3
ros2 launch fer_hand_mjc hand_mjc.launch.py scenario:=P1_target_change seed:=3 autostart:=false
ros2 topic pub --once /hand_mjc/start std_msgs/msg/Empty "{}"
ros2 topic echo /hand_mjc/event
ros2 run fer_hand_mjc hand_scenario_lint --seeds 20          # kinematics of every scenario
ros2 run fer_hand_mjc hand_scenario_plot P1_target_change --seed 3 --out p1.png
```

## Code (`fer_hand_mjc/`)

| File | Content | Used by |
|---|---|---|
| `hand_mjc_node.py` | The node: parameters, hand, publishing | |
| `motions.py` | `HandMotion`: static, sine, random; no ROS, no MuJoCo | this node |
| `scenario/units.py` | `Unit`: minimum-jerk (with time warp for the peak position), bump, jump; analytic position to jerk; optional turn with the same shape | timeline |
| `scenario/rotation.py` | Rotation vectors, quaternions (x, y, z, w), slerp; numpy only | timeline, replay, motions |
| `scenario/timeline.py` | `Timeline`: rest + units + events; `sample(t)`: position to jerk, orientation, angular velocity | loader, node |
| `scenario/blocks.py` | Building blocks: reach (+ skew, scatter, correction, turn), target change, drift (of position or orientation), turn, jump | loader |
| `scenario/sampling.py`, `region.py` | Seeded specs; handover region and its check | loader |
| `scenario/loader.py` | Scenario file → resolved scenario (all values drawn, region-checked) → motion source | node, tools |
| `scenario/replay.py` | Recorded trajectories (`fer_hand_replay v1`) as a motion source | loader |
| `scenario/events.py`, `cli.py` | Events (JSON); `hand_scenario_lint`, `hand_scenario_plot` | node, users |
| `mjc_sim.py` | `RealTimeSim`: loads the scene, steps it along the node's clock (skips ahead after a stall), optional viewer on the scene's camera, mocap body and shape lookup, clean close | this node (`backend: mujoco`) |
| `kinematic_sim.py` | `KinematicSim`: the same interface without MuJoCo: reads timestep, mocap bodies and their geoms from the MJCF, same clock and stall rule, the pose set directly, no viewer | this node (`backend: kinematic`) |
| `paths.py` | `share_path`: paths in the installed share directory; no MuJoCo | this node |
| `node_main.py` | `run_node`: rclpy main with clean Ctrl+C handling; no MuJoCo | this node |

## Backends: with or without MuJoCo

The hand is a mocap body: MuJoCo only places it where the motion says. `backend` (parameter and
launch argument) chooses who does that:

| `backend` | What runs | Use |
|---|---|---|
| `mujoco` (default) | MuJoCo, with the viewer if `viewer: true` | the workstation |
| `kinematic` | `kinematic_sim.py`: no MuJoCo, no viewer; the same scene file, clock (the node's clock, steps of the scene's timestep, the same stall rule), motion and topics; the pose is set directly | a computer without MuJoCo, e.g. the Orin (its image is built with `WITH_MUJOCO=0`) |

MuJoCo is imported only with `backend: mujoco`. `kinematic` logs a `NON-DEFAULT` warning at start.
Both give the same hand: `test/test_kinematic_sim.py` runs a turning hand for 3 s through both and
finds the same clock and the same pose (position < 1e-9 m, orientation < 1e-6 rad); it is skipped
where MuJoCo is not installed.

```bash
ros2 launch fer_hand_mjc hand_mjc.launch.py backend:=kinematic scenario:=N1_reach_present
```

## Requirements

With `backend: mujoco`: MuJoCo Python bindings (`pip mujoco==3.4.0`). The image does not
install them; `backend: kinematic` needs none. Install them once in the container:

```bash
pip3 install --user --break-system-packages mujoco==3.4.0
```

## Build and run (in the dev container)

```bash
cd ~/ros2_ws
colcon build --symlink-install --merge-install --packages-select fer_hand_mjc
source install/setup.bash

# with the robot running: MuJoCo viewer, sine, base -> world; the robot RViz shows the hand
ros2 launch fer_hand_mjc hand_mjc.launch.py
ros2 launch fer_hand_mjc hand_mjc.launch.py motion:=random     # static | sine | random
ros2 launch fer_hand_mjc hand_mjc.launch.py motion:=random hand_speed:=0.3   # m/s
# hand alone: no link to a robot, own RViz
ros2 launch fer_hand_mjc hand_mjc.launch.py parent_frame:='' rviz:=true

# second shell
ros2 topic echo /hand_mjc/position --field point
ros2 topic hz /hand_mjc/position
ros2 topic pub --once /hand_mjc/target geometry_msgs/msg/PointStamped \
  "{header: {frame_id: world}, point: {x: 0.4, y: 0.2, z: 0.35}}"
```

Launch arguments: `motion`, `scenario` (sets `motion: scenario`), `seed`, `autostart`,
`backend` (`mujoco` | `kinematic`), `hand_speed`, `viewer`, `parent_frame` (default `base`; `''` for none), `rviz` (default `false`),
`use_sim_time` (default `false`; see "Clock"), `params_file`, `rviz_config`, `log_level`.
Viewer: opens on the workspace (`<statistic>` in `hand_mjc_world.xml`) without its side panels
(Tab / Shift+Tab show them); left drag rotates, right drag pans, scroll zooms; closing it leaves
the simulation running. The hand RViz (`rviz/hand_mjc.rviz`, fixed frame `world`) shows the grid, the origin
axes, the TF frames and the hand.

## Tests

`colcon test --packages-select fer_hand_mjc` runs flake8, pep257, `test/test_motions.py` and the
`test/test_scenario_*.py` suites (units, timeline, blocks, loader and replay; all without ROS or
MuJoCo) and `test/test_kinematic_sim.py` (the kinematic backend without MuJoCo; its comparison
with MuJoCo runs only where MuJoCo is installed).
