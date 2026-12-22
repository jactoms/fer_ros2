# fer_moveit

MoveIt 2 configuration and launch files for the **Franka Emika Robot (FER)**,
targeting **ROS 2 Jazzy**.

This package is a downstream rework of the long-running
[`panda_moveit_config`](https://github.com/moveit/panda_moveit_config) package
(originally under the `ros-planning` GitHub organization). It has been adapted
to use the current `franka_description` URDF/SRDF, modern MoveIt 2 planning
pipelines (OMPL and Pilz with the new request/response adapters), and a launch entry
point with explicit arguments for controller selection, fake hardware, and
gripper loading.

It also holds the MoveIt motion server of the FER platform,
`fer_moveit_motion_server`, which serves the motion part of `fer_interfaces` through
`move_group`, and `/motion/follow` through MoveIt Servo (see [Motion server](#motion-server)
and [Follow](#follow-motionfollow)).

## Status

- Tested against **ROS 2 Jazzy** on Ubuntu 24.04.
- Tested with the **FER** (Franka Emika Robot / Panda).
  Other Franka models (e.g. FR3) have not been tested.

## Package layout

```
fer_moveit/
├── config/                  # MoveIt + controller YAMLs (kinematics, OMPL, joint/cartesian limits, …)
│                            # fer_moveit_motion_server.yaml: motion server parameters
├── launch/
│   ├── fer_move_group.launch.py            # move_group + optional RViz, with declared launch args
│   ├── fer_moveit_motion_server.launch.py  # motion server
│   ├── fer_streamer_check.launch.py        # check of the Cartesian streamer (Servo + Ruckig)
│   └── moveit_parameters.py                # robot model + Servo parameters for in-process MoveIt
├── include/fer_moveit/  # motion server: core/ (no ROS), adapters/, motion_server.hpp
├── src/                        # motion server sources, main.cpp, streamer_check.cpp
├── test/                       # gtests; move_group_test.launch.py runs against a real move_group
├── rviz/
│   └── moveit_conf.rviz     # RViz config tailored for this package
├── CMakeLists.txt
├── package.xml
├── LICENSE                  # BSD 3-Clause
├── NOTICE.md                # Upstream attribution + third-party file notice
└── README.md
```

## Dependencies

Declared in `package.xml`:

- `franka_description` (URDF/SRDF for FER)
- `xacro`
- `moveit_ros_move_group`, `moveit_kinematics`, `moveit_planners_ompl`,
  `pilz_industrial_motion_planner`, `moveit_simple_controller_manager`
- motion server: `rclcpp`, `rclcpp_action`, `fer_interfaces`, `moveit_msgs`,
  `moveit_core`, `tf2_ros`, `tf2_geometry_msgs`; `moveit_servo` and `ruckig` for
  `/motion/follow`; `franka_msgs` for `hardware:=real` only (builds without it)

Install everything declared in the manifest with `rosdep`:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build

From your colcon workspace root:

```bash
colcon build --symlink-install --packages-up-to fer_moveit
source install/setup.bash
```

## Launch

The launch file accepts the following arguments (defaults in parentheses):

| Argument               | Default        | Description |
| ---------------------- | -------------- | ----------- |
| `hardware`             | `mujoco`       | `real` or `mujoco` — selects `config/moveit_controllers_<hardware>.yaml` |
| `use_sim_time`         | `true`         | Use the simulated `/clock` |
| `use_rviz`             | `true`         | Start RViz with `rviz/moveit_conf.rviz` |
| `log_level`            | `warn`         | `debug` / `info` / `warn` / `error` / `fatal` |
| `db`                   | `False`        | Reserved for future warehouse DB use |
| `robot_ip`             | `""`           | Hostname/IP of the real robot |
| `namespace`            | `""`           | ROS namespace |
| `load_gripper`         | `true`         | Load the Franka Hand |
| `ee_id`                | `franka_hand`  | End-effector id: `none`, `franka_hand`, `cobot_pump` |
| `use_fake_hardware`    | `false`        | Use `ros2_control` fake hardware |
| `fake_sensor_commands` | `false`        | Fake sensor commands (only with `use_fake_hardware:=true`) |
| `arm_control_type`     | `effort`       | `effort`, `velocity` (real only) or `position` — selects `<type>_trajectory_controller` |
| `hand_control_type`    | `position`     | `effort` or `position` — selects `gripper_<type>_controller`; ignored for `real` |

`config/moveit_controllers_<hardware>.yaml` lists the controllers `move_group`
may route to on that hardware. The `arm_control_type` / `hand_control_type`
args pick the default ones: the `default` flag is set at launch time, so you do
not need to edit the YAML to switch controllers. On the real robot the gripper
is the `franka_gripper` node (`/fer_gripper/gripper_action`).

The controllers must be active in `ros2_control` before `move_group` can
execute; the bringup starts them inactive.

### Planning pipelines

| Pipeline | Planner | Used for |
|---|---|---|
| `ompl` (default) | OMPL, `RRTConnect` for `fer_arm` | collision-free paths; timed by `AddTimeOptimalParameterization` |
| `pilz_industrial_motion_planner` | Pilz `LIN` (also `PTP`, `CIRC`) | straight TCP lines; Pilz times them itself from `joint_limits.yaml` and `cartesian_limits.yaml` |

Both pipelines use the request adapters `ResolveConstraintFrames`,
`ValidateWorkspaceBounds`, `CheckStartStateBounds` and `CheckStartStateCollision`, and
check the result with `ValidateSolution`. Joint and Cartesian limits are loaded under
`robot_description_planning`. Trajectory execution is time-monitored: a motion may take
its planned duration × 1.1 + 0.5 s.

## Motion server

`fer_moveit_motion_server` serves the motion part of `fer_interfaces`. It is a client
of `move_group`: MoveIt plans and executes, the server adds validation, the world model,
`may_touch`, goal replacement and outcome codes. It never switches controllers.

| Served | Type |
|---|---|
| `/motion/move_to_pose` | action `fer_interfaces/MoveToPose` |
| `/motion/move_to_joints` | action `fer_interfaces/MoveToJoints` |
| `/motion/check_reachable` | service `fer_interfaces/CheckReachable` |
| `/motion/follow` | action `fer_interfaces/Follow` (see [Follow](#follow-motionfollow)) |

| Used | Purpose |
|---|---|
| `/world_model/query_objects` | FREE and GRASPED objects (fixed ones included) per request |
| `/apply_planning_scene`, `/get_planning_scene` | scene sync; allowed collisions for `may_touch` |
| `/check_state_validity` | contacts of a held object at the start of a straight path |
| `/move_action` | plan only |
| `/execute_trajectory` | execution on `move_group`'s default arm controller (`arm_control_type`) |
| `/trajectory_execution_event` | `"stop"` on cancel or replacement |
| `/joint_states`, TF | wait for rest; goal pose → `base` |
| `/franka_robot_state_broadcaster/robot_state` | robot mode (`hardware:=real`) |
| `moveit_servo.command_out_topic` (default `/effort_trajectory_controller/joint_trajectory`) | Follow: one short joint trajectory every 10 ms to this topic. A parameter, not fixed in the code: set it in the parameter file or with the launch argument `command_out_topic` (`motion_server_command_out_topic` in the bringup) |
| `/monitored_planning_scene` | Follow: Servo's collision check |

From goal to motion:

1. **Validate:** `speed_scaling` in (0, 1], pose frame known to TF (converted to `base`
   once, with the latest transform) → else `INVALID_GOAL`. Real: robot in reflex or user
   stop → `ROBOT_ERROR`.
2. **Scene:** `QueryObjects`, then one `ApplyPlanningScene`: FREE and fixed objects as
   boxes, GRASPED objects attached to `held_by` with the hand links as touch links,
   objects gone from the world model removed. Unknown `may_touch` id → `NOT_FOUND`; no
   answer → `TIMEOUT`.
3. **`may_touch`:** the current allowed-collision matrix plus (object, hand link) pairs,
   sent with the plan request only. A diff replaces the whole matrix, hence the full copy.
   **Held object at the start:** on a `PATH_STRAIGHT` motion while an object is held,
   `move_group` is asked which world objects the held one touches at the start state, and
   those pairs are allowed too, so a box lifts off the table it rests on. The pairs hold
   for the whole straight path; free paths and joint targets get none and fail on such a
   start state.
4. **Plan:** plan-only `MoveGroup` on `fer_arm` with velocity and acceleration scaling =
   `speed_scaling`: `PATH_FREE` and joint targets with `ompl`, `PATH_STRAIGHT` with Pilz
   `LIN`. A planning failure → `NO_PATH`, the reason in `message`: `move_group`'s plan-only
   path reports every planner error as `FAILURE`, so `UNREACHABLE` does not occur.
5. **Execute:** `ExecuteTrajectory` with no controller named, so `move_group` uses the arm
   controller selected by `arm_control_type`. It checks the start state, sends the
   trajectory to the controller and watches the time.
   Failure → `EXECUTION_FAILED` (`ROBOT_ERROR` if the robot is in reflex or user stop).
6. **Cancel or replacement:** the server publishes `"stop"`, the controller decelerates
   (`decelerate_on_cancel`), and the goal ends `CANCELLED` once every joint is below
   `rest_velocity`. The next goal plans from there. A cancel during planning takes effect
   when `move_group` has finished planning.

`CheckReachable` plans each target from the previous target's end configuration and
never executes.

### Follow (`/motion/follow`)

Keeps the TCP at a fixed offset from a moving target (e.g. a tracked hand) until the client
cancels. No planning: every 10 ms the server computes a TCP velocity, MoveIt Servo (run as a
library in the server's process, `adapters/servo_streamer`) turns it into a joint step, Ruckig
(`core/joint_shaper`) shapes it within velocity, acceleration and jerk limits, and the result
goes to the arm's `effort_trajectory_controller` as a short joint trajectory. The same
controller as for planned motions: no controller switch, and the same on the real FER and in
MuJoCo.

**Goal** (`fer_interfaces/Follow`):

| Field | Default | Meaning |
|---|---|---|
| `target_topic` | – | `nav_msgs/Odometry` topic of the target (e.g. `fer_handover`'s `/handover_target/odometry` or `/hand_estimator/odometry`): pose in `header.frame_id` (another frame than `base` is transformed with TF), velocity and angular velocity in `child_frame_id` (the Odometry convention); stamp 0 = a static target, always current. Subscribed for the goal only |
| `offset` | zero | `Vector3`, m: TCP position in the target's frame (e.g. z 0.1 = 10 cm above the hand) |
| `orientation_mode` | `ORIENTATION_HOLD` (0) | `HOLD`: the TCP keeps its goal-start orientation and the target's turning is ignored, also for the offset (taken in the target's goal-start frame). `FULL` (1): the TCP turns as the target turns from its goal-start orientation, and the offset turns with it. Other values → `INVALID_GOAL` |
| `speed_scaling` | 0 (refused) | (0, 1], required: the default 0 ends `INVALID_GOAL`, so a goal that leaves it out never runs at full speed. Fraction of the shaping profile's joint velocity limits for this goal (acceleration and jerk unchanged), as for planned moves. Below 1 the whole arm is slower and the TCP can fall behind a moving hand. Ignored (warning) with profile `off` |
| `target_timeout` | 0.5 s | target not updated this long → `NOT_FOUND` |

**Feedback**, every `follow_feedback_period` and at once when `status` changes:

| Field | Meaning |
|---|---|
| `distance` | TCP to its goal position, m |
| `status` | what the arm does now, one value (the first that holds, in this order): `STATUS_TCP_STALE` (the TCP pose from TF is older than `follow_tcp_timeout`: the arm brakes and holds, `distance` is to that old pose; `EXECUTION_FAILED` after `follow_tcp_lost_timeout`), `STATUS_HALTED` (the Cartesian stream halted, e.g. at a singularity: the arm stands; `UNREACHABLE` after `follow_halt_timeout`), `STATUS_OUTSIDE_WORKSPACE` (goal outside the workspace: the TCP holds at the last goal inside and waits), `STATUS_TARGET_STALE` (no new target sample for longer than `follow_velocity_hold`: no more feed-forward; `NOT_FOUND` after `target_timeout`), `STATUS_BRAKING` (stop-safe cut the approach so the arm can still stop at the goal), `STATUS_TRACKING` (following) |

A lost target is not a status: the goal ends then (`NOT_FOUND`). A client that wants to know
why the arm is not approaching reads `status`, not its own copy of the workspace.

**Each cycle:**

1. Take the newest target message, its pose in `base` and its velocity turned into `base`. Its
   own stamps decide whether a sample is new (only their order counts, so a target on its own
   clock works too); stamp 0 = a static target, always current. At goal start it waits for the
   first message at most `target_timeout`.
2. Goal (`core/follow_law` `follow_goal()`, R0 / Q0 the target / TCP orientation at goal start,
   R the target's now): `HOLD` position target + R0 · offset, orientation Q0; `FULL` position
   target + R · offset, orientation R · R0ᵀ · Q0. Both are the same pose at goal start, so the
   TCP never turns at goal start, and `FULL` needs no particular hand or offset orientation.
   **Workspace:** goal outside the box
   `follow_workspace_min/max` (away from the arm's singular regions) → the TCP holds the last
   goal that was inside ("goal outside the workspace, holding") and follows again once it is
   back inside.
3. **TCP pose** from TF (`base` → `fer_hand_tcp`, published by `robot_state_publisher`), with its
   age (now − its stamp; a static transform counts as current). A lookup returns the newest pose
   the listener has, however old, without an error, and a lost DDS sample is resent only with the
   next heartbeat (Fast DDS: 3 s): steering by such a pose drove the arm 12–30 cm past a hand in
   MuJoCo. Older than `follow_tcp_timeout` (0.1 s): **the arm brakes** within the shaping limits
   (the streamer's stop, as at the end of a goal) **and holds**, status `TCP_STALE`, logged; the
   steps below are skipped. Fresh again once at most half of it (hysteresis: no stop-and-go at
   the limit), then the command (step 4) is ramped back from 0 to full over `follow_tcp_resume`,
   so the gap of the stale spell is not corrected at once. Old for `follow_tcp_lost_timeout`
   without a break: `EXECUTION_FAILED`. The goal also starts only from a fresh pose. Each goal
   logs at its end its largest TCP pose age and how often it was stale.
   With `follow_tcp_source: joints` the pose comes instead from the forward kinematics of the
   robot model (`adapters/tcp_kinematics`, the model move_group and Servo get) on the arm joints
   of `follow_joint_topic`, aged by that joint state's stamp: on the real robot
   `/fer/joint_states`, which `joint_state_broadcaster` stamps at 1 kHz when it reads the robot,
   while TF runs behind `joint_state_publisher` (30 Hz) and `robot_state_publisher` (at most
   20 Hz) and was measured up to 60–70 ms old. The same age check applies; each goal compares the
   two poses once at its start and warns above 5 mm or 1°.
4. TCP velocity v = v_goal + `follow_gain` × (goal − TCP) (`core/follow_law`), capped at
   `follow_max_speed` only if that is set (> 0; default no cap: the joint limits of the shaping
   profile limit the motion). With an approach acceleration a > 0 (`follow_approach_acceleration`,
   by default the profile's `approach_acceleration`) the correction is brake-aware: gain × d near the goal, √(2a(d − d0/2)) beyond d0 = a / gain², so the TCP
   never approaches faster than it can brake from before the goal (no overshoot with
   acceleration-limited profiles). **Stop-safe** (`follow_stop_*`, default on with the profile's
   `stop_acceleration` / `stop_rotation_acceleration` and a 0.12 s delay): the
   whole command's component towards the goal is cut so the TCP could still stop before the
   goal's current position, reaction delay included (`core/follow_law` `stoppable_speed()`);
   likewise for the rotation. Angular velocity ω = ω_goal + `follow_rotation_gain` ×
   (rotation TCP → goal, axis × angle), capped at `follow_max_rotation_speed` only if set. The
   goal-point velocity v_goal (the target's velocity from its message; with `FULL` plus
   ω × the turned offset) and, with `FULL`, the target's angular velocity ω_goal (from its
   message) are fed forward only while the target is fresh (nothing is differentiated here):
   in full for `follow_velocity_hold`, then faded to 0 over `follow_velocity_fade`. A tracker
   that stops sending does not carry the TCP on. **Feed-forward only behind the goal**
   (`follow_feedforward_ahead_band` > 0, default 0 = off): v_goal is weighted by
   `feedforward_weight()`: with a = (TCP − goal)·v_goal/|v_goal| the TCP's lead along the goal's
   motion, weight 1 for a ≤ 0, 1 − a/band up to the band, 0 beyond; faded in over goal speeds
   0 … `follow_feedforward_ahead_min_speed`. A hand that comes towards the TCP (e.g. enters the box
   from the side at speed and passes the held TCP) is then met instead of copied: R7 sideways
   overshoot 148–177 → 17–33 mm with 0.03 m, and the gripper arrives sooner in most reaches
   (median 0.75 → 0.42 s), because the copied velocity pulled it the wrong way while the hand
   approached. Cost: an aborted reach (W1) runs 29–37 instead of 21–30 mm past its turning point.
   The demo launch of `fer_handover` switches it on; the server warns `NON-DEFAULT` when it is on.
5. Servo: twist → joint step, with its collision check and singularity slow-down / stop
   (`moveit_servo.lower_singularity_threshold`, `hard_stop_singularity_threshold`).
6. **Posture term** (`follow_posture_gain` > 0): a null-space joint velocity
   −k·(I − J⁺J)·(q − `follow_posture_rest`) is added. It does not move the TCP. It holds the
   elbow of the 7-joint arm, which Servo leaves free: without it the elbow drifts a little with
   every cycle of a periodic hand motion until Servo slows down near a singularity (sine hand:
   after ~3 min). Not applied while Servo reports a halt.
7. **Joint shaping** (`follow_shaping_profile`): Ruckig, velocity mode, all joints
   time-synchronised; the 10 ms command never exceeds `follow_shaping.<profile>` (velocity,
   acceleration, jerk per joint). `off` sends Servo's step unshaped (steps in acceleration,
   torque-rate spikes). **Joint-limit guard** (with shaping, `core/joint_limit_guard`): Ruckig
   has no position limits, so before it the target velocity is scaled down (as a whole, the
   direction kept) wherever a joint could not brake before its position limit minus
   `moveit_servo.joint_limit_margins`: its stopping distance (one period late, its current
   acceleration turned round at the profile's jerk, braking at half the profile's acceleration,
   then the jerk ramp out) must fit the room. Past that bound no motion further out; a joint
   already moving towards its bound with a longer stopping distance brakes at once. Far from the limits it does nothing. Logged while it acts
   ("joint-limit guard slows the joint command to … %"). Without it a fast hand could fold a
   joint past its limit, where Servo returns no valid state and MoveIt cannot plan home.
8. Publish the trajectory (stamped on a fixed 10 ms grid); log each Servo status change
   ("follow: ...").

**Outcomes** (on every end except a start failure the arm is braked to rest first, within the
shaping limits; if it does not come to rest within `rest_timeout`: `EXECUTION_FAILED`):

| Outcome | When |
|---|---|
| `CANCELLED` | the normal end: cancelled by the client, or replaced by a newer goal on any `/motion/*` action |
| `INVALID_GOAL` | `speed_scaling` outside (0, 1], empty `target_topic`, `target_timeout` ≤ 0, unknown `orientation_mode` |
| `UNSUPPORTED` | `hardware:=mock` (no effort controller, no streamer) |
| `NOT_FOUND` | no message on `target_topic` within `target_timeout` at the start, its frame not in TF, or not updated for `target_timeout` |
| `UNREACHABLE` | **halt watchdog:** Servo reports a halt (collision, singularity, joint bound) for `follow_halt_timeout`; **stall watchdog:** over `follow_stall_window`, the TCP moves along the commanded direction at less than `follow_stall_ratio` of the commanded speed for `follow_stall_timeout` (Servo can slow down towards a singularity without ever reporting a halt). Commands below `follow_stall_min_speed` are not judged |
| `EXECUTION_FAILED` | Servo returned an invalid state; nobody listens on the controller topic (within 2 s); the TCP pose from TF stayed older than `follow_tcp_timeout` for `follow_tcp_lost_timeout` (also at the start); the arm did not come to rest |
| `TIMEOUT` | no current joint state at the start |
| `ROBOT_ERROR` | real robot in reflex or user stop |

A client recovers from `UNREACHABLE` with a planned move (e.g. `MoveToJoints` to the ready
pose). Before each handover the arm should start from the same pose anyway.

**Shaping profiles** in `config/fer_moveit_motion_server.yaml`:

| Profile | Velocity | Acceleration | Jerk | Approach / stop-safe deceleration | Use |
|---|---|---|---|---|---|
| `conservative` (`follow_shaping_profile`) | `joint_limits.yaml` | `joint_limits.yaml` (datasheet / 4) | 10 × acceleration | 0.5 m/s² / 0.5 m/s², 2 rad/s² | the real FER (default there) |
| `max_sim` | datasheet | datasheet | datasheet | 1.0 m/s² / 1.5 m/s², 6 rad/s² | MuJoCo only, fastest response |
| `max_sim90` (`follow_shaping_profile_mujoco`) | 90 % of the datasheet | datasheet | datasheet | 1.0 m/s² / 1.5 m/s², 6 rad/s² | MuJoCo (default there); the 10 % margin covers the controller's velocity overshoot |
| `off` | – | – | – | none (both off) | comparison only |

The decelerations are what the follow law may *assume* the TCP can brake at with that profile
(the joint limits alone do not say it: the joint accelerations reach the TCP through the arm's
posture, and the loop reacts ~0.12 s late). Chosen in MuJoCo so that a hand stopping after a fast
move is overshot by ≤ 20 mm / 3°: weaker values leave overshoot (`conservative` with 1.5 / 6:
29.5 mm / 10.5°), stronger ones only add lag.

MuJoCo, 10 cm target jumps (20 per run, with 0.25 m/s TCP caps): `conservative` t90 0.8 s, torque rate per
jump median ~250 Nm/s (max 770), 0/20 jumps over 1000 Nm/s; `off` t90 0.73 s, median ~2300
Nm/s, 18–19/20 over. Sine hand: median tracking error 6 mm.

#### Check of the streamer

Moves the TCP a short distance along one axis of `base` through Servo and Ruckig and stops.
Passes if the TCP covers 80–120 % of the distance and drifts less than 1 cm on the other axes.
Needs the stack with `effort_trajectory_controller` active; the motion server must not stream
at the same time.

```bash
ros2 launch fer_moveit fer_streamer_check.launch.py axis:=x distance:=0.05 speed:=0.05
```

| Argument | Default | |
|---|---|---|
| `axis` | `x` | `x`, `y` or `z` |
| `distance` | `0.05` | m, signed |
| `speed` | `0.05` | m/s, > 0 |

### Launch

```bash
ros2 launch fer_moveit fer_moveit_motion_server.launch.py hardware:=mujoco
```

| Argument | Default | Description |
|---|---|---|
| `hardware` | `mujoco` | `real`, `mujoco` or `mock`; `use_sim_time` follows it. `mock` needs `arm_control_type:=position hand_control_type:=position` in the bringup; Follow is `UNSUPPORTED` there |
| `log_level` | `info` | node log level |
| `params_file` | `''` | `''` selects `config/fer_moveit_motion_server.yaml` |
| `command_out_topic` | `''` | joint trajectory topic Follow streams to (`moveit_servo.command_out_topic`); `''` keeps `params_file` (`/effort_trajectory_controller/joint_trajectory`). In `fer_manipulation.launch.py`: `motion_server_command_out_topic` |

`move_group` must run (`fer_move_group.launch.py`) and its arm controller must be active.
For Follow the launch file also passes the robot model (`moveit_parameters.py`) and the
`moveit_servo` block to the node: Servo runs in its process.

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `planning_time`, `planning_attempts` | 5.0 s, 1 | per plan |
| `goal_position_tolerance`, `goal_orientation_tolerance` | 0.001 m, 0.01 rad | pose targets |
| `rest_velocity`, `rest_timeout` | 0.01 rad/s, 3.0 s | at rest after a stop |
| `tf_timeout`, `world_model_timeout`, `move_group_timeout`, `startup_timeout` | 0.2, 2.0, 7.0, 10.0 s | |

Follow (`/motion/follow`):

| Parameter | Default | Meaning |
|---|---|---|
| `follow_gain`, `follow_max_speed` | 2.0 1/s, 0 | TCP velocity = feedforward + gain × error; optional TCP speed cap in m/s, 0 = no cap |
| `follow_rotation_gain`, `follow_max_rotation_speed` | 2.0 1/s, 0 | the same for the orientation (towards the goal orientation of `orientation_mode`); cap in rad/s, 0 = no cap |
| `follow_approach_acceleration` | −1 | brake-aware approach: correction ≤ √(2a·d). < 0 = the active profile's `approach_acceleration`; 0 = off (plain proportional); > 0 = this value for every profile |
| `follow_stop_acceleration`, `follow_stop_rotation_acceleration`, `follow_stop_delay` | −1, −1, 0.12 s | stop-safe: the whole command towards the goal (feed-forward included) ≤ the speed from which the TCP can still stop before the goal's current pose, v·delay + v²/(2a) ≤ distance (angle about the error axis). < 0 = the active profile's `stop_acceleration` / `stop_rotation_acceleration` (conservative 0.5 m/s² / 2 rad/s², max_sim90 1.5 / 6); 0 = off; > 0 = this value for every profile. Removes the overshoot when a fast hand stops (L1 20 cm slide: max_sim90 65 → 1 mm, conservative 114 → 0 mm; N4 46° turn: 11.6 → 1.3°). Costs lag while the hand keeps moving (sine 0.3 m/s: 19 → 36 mm); arrival after a reach unchanged |
| `follow_velocity_hold`, `follow_velocity_fade` | 0.05 s, 0.05 s | feedforward in full while the newest target sample is this old, then faded to 0 |
| `follow_feedback_period` | 0.1 s | feedback rate |
| `follow_workspace_min`, `follow_workspace_max` | [0.25, −0.30, 0.25], [0.60, 0.30, 0.50] m | box in `base` the goal is kept in |
| `follow_workspace_reach_center`, `follow_workspace_reach_radius` | [0, 0, 0.123] m, 0 | optional reach limit: the goal must also lie within the radius of the centre (0 = off). With the gripper down the reachable space is a dome; the wide box x 0.30–0.70, y ±0.35, z 0.22–0.65 m needs radius 0.77 |
| `follow_feedforward_ahead_band`, `follow_feedforward_ahead_min_speed` | 0 (off), 0.05 m/s | feed-forward only behind the goal (step 4); 0.03 m tested |
| `follow_halt_timeout` | 1.0 s | halt watchdog |
| `follow_stall_window`, `follow_stall_min_speed`, `follow_stall_ratio`, `follow_stall_timeout` | 0.5 s, 0.03 m/s, 0.2, 1.5 s | stall watchdog |
| `follow_tcp_timeout`, `follow_tcp_resume`, `follow_tcp_lost_timeout` | 0.1 s, 0.3 s, 5.0 s | old TCP pose (step 3): brake and hold above the timeout, fresh again at half of it, ramp back in over `resume`, end after `lost`; timeout 0 = off (the server warns `NON-DEFAULT`). In MuJoCo the pose was normally 27 ms old (99 %: 57 ms); measure again on the robot. On two machines the clocks must be synchronised |
| `follow_tcp_source`, `follow_joint_topic` | `tf`, `/joint_states` | where the TCP pose comes from (step 3): `tf` (`base` → `fer_hand_tcp`) or `joints` (forward kinematics of the arm joints on `follow_joint_topic`; on the real robot `/fer/joint_states`). Anything else, or `joints` without a robot model, fails at startup |
| `follow_shaping_profile` | `conservative` | profile name, or `off`; used on the real robot and whenever the next one does not apply |
| `follow_shaping_profile_mujoco` | `max_sim90` | profile with `hardware:=mujoco`; '' = `follow_shaping_profile` there too |
| `follow_shaping.<profile>.max_velocity`, `.max_acceleration`, `.max_jerk` | see the YAML | 7 values each, `fer_joint1..7` |
| `follow_shaping.<profile>.approach_acceleration`, `.stop_acceleration`, `.stop_rotation_acceleration` | see the YAML | decelerations the follow law may assume with the profile (m/s², rad/s²); missing = 0 (off) |
| `follow_shaping.<profile>.approach_acceleration` | conservative 0.5, max_sim / max_sim90 1.0 m/s² | TCP deceleration the brake-aware approach assumes with this profile; missing = 0 (off) |
| `follow_posture_gain` | 1.0 1/s | posture term; 0 = off |
| `follow_posture_max_speed` | 0.2 rad/s | cap of the posture velocity (norm) |
| `follow_posture_rest` | the ready pose | 7 values, rad |
| `moveit_servo.*` | see the YAML | Servo, run as a library. On the FER keep `publish_joint_velocities: false` (else the JTC rejects every message) and `use_smoothing: false` (else the TCP covers only ~57 % of the commanded motion); `command_out_topic` = the effort JTC (the launch argument `command_out_topic` overrides it); singularity thresholds 17 / 30; `scale.linear` / `scale.rotational` 0 = Servo does not cap the TCP speed (was 0.25 m/s / 0.8 rad/s) |

Fixed in the code, since they change only with the robot or the planner choice: group
`fer_arm`, TCP `fer_hand_tcp`, hand links, arm joints, frame `base`, pipelines `ompl` and
Pilz `LIN`, topic `/franka_robot_state_broadcaster/robot_state` (remap it in the launch
file if needed).

### Tests

```bash
colcon test --packages-select fer_moveit
colcon test-result --verbose
```

`test_checks` covers the core; `test_follow_law` the follow law, the watchdogs, the
TCP pose freshness and the posture term; `test_joint_limit_guard` the guard (scaling, braking, never past a bound with the
real shaper over 10 000 random cycles); `test_joint_shaper` the Ruckig shaping (limits never exceeded, synchronised
joints, braking); `test_contract` runs the server against fake `move_group`, world model and
arm; `test_contract_follow` runs Follow against a fake streamer and TF (outcomes, workspace,
watchdogs, feedforward, replacement, an old TCP pose); `move_group_test.launch.py` starts the real
`move_group` with this configuration and checks straight paths, `may_touch`, held objects,
speed scaling, the closed-finger start state and the stop. Every test runs in its own DDS
domain on localhost.

### Known limits

- A cancel during planning takes effect once `move_group` has finished planning.
- `"stop"` stops every execution in `move_group`, not only this server's.
- Objects this server wrote stay in `move_group`'s scene; after a server restart they are
  not removed until an object with the same id is written again.
- Poses are converted with the latest TF (arm at rest).
- Planning failures are always `NO_PATH`, never `UNREACHABLE` (see step 4).
- Straight lines depend on the pose: Pilz checks them against `joint_limits.yaml`, and
  `cartesian_limits.yaml` is sized for poses near `ready`. Close to a singularity even a
  slow straight line can end `NO_PATH`.
- Follow tracks the position only; the orientation stays as at goal start.
- Follow's workspace box is fixed by parameters, not derived from the robot's reach (the optional
  reach sphere only cuts its corners).
- The joint-limit guard acts only with shaping; with `follow_shaping_profile: off` Servo's own
  joint-bound halt is the only position limit.
- In MuJoCo the measured joint state reaches the controller in bursts, which shows up as
  torque-rate peaks that the real robot would not have; judge torque rates on the FER.

Example:

```bash
ros2 launch fer_moveit fer_move_group.launch.py \
    hardware:=mujoco \
    use_sim_time:=true \
    arm_control_type:=effort \
    hand_control_type:=position
```

## License

This package is released under the **BSD 3-Clause License** — see
[`LICENSE`](LICENSE). The motion server (`include/`, `src/`, `test/`,
`launch/fer_moveit_motion_server.launch.py`, `launch/fer_streamer_check.launch.py`,
`launch/moveit_parameters.py`) is released under the **Apache License, Version 2.0**.

`launch/fer_move_group.launch.py` is adapted from a Franka Robotics example
distributed under the **Apache License, Version 2.0**, and retains its
original header. See [`NOTICE.md`](NOTICE.md) for upstream attribution and
third-party file notices.

## Contributing

See `CONTRIBUTING.md` at the repository root.
