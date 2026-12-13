# External force measurement for contact analysis

2026-11-26, branch `jazzy_devel_ext_force_meas`. Goal: record enough robot data to compute
external joint torques and contact wrenches offline, from Franka's own dynamics model.

## Where the data comes from

- **Robot state** (`/franka_robot_state_broadcaster/robot_state`, `franka_msgs/FrankaState`):
  libfranka's `RobotState`, sent by the control box every 1 ms and passed on unchanged. Holds
  `q`, `dq`, measured link-side torques `tau_J`, and Franka's own estimates computed in the
  control box with its full model: `tau_ext_hat_filtered` (per joint, filtered),
  `O_F_ext_hat_K` / `K_F_ext_hat_K` (wrench at the hand), contact and collision flags, robot
  mode, errors. No model parameters: the only masses are the configured hand and load values
  (`m_ee`, `I_ee`, `m_load`, ...). Franka does not expose link masses or inertias.
- **Model terms** (`franka_robot_model_broadcaster`, `franka_msgs/FrankaModel`): computed on
  the ROS computer by libfranka's model library for the current state. The message holds the
  mass matrix, the Coriolis vector (already multiplied by `dq`) and the hand Jacobians in base
  and hand frame. Gravity is not in the message, although
  `FrankaRobotModel::getGravityForceVector()` exists. The broadcaster is not spawned
  (`fer_ros2_driver/CHANGELOG.md`).
- **Joint states** (`/fer/joint_states`): `q`, `dq` and `tau_J` as `effort`, 1 kHz.

With mass matrix, Coriolis, gravity and Jacobians from Franka's model plus `q`, `dq`, `tau_J`,
the residual (momentum observer) and the wrench (pseudo-inverse of the transposed Jacobian)
can be computed offline without the URDF. The observer needs `C(q, dq)^T dq`; libfranka gives
`C(q, dq) dq`. With `dM/dt = C + C^T`: `C^T dq = (dM/dt) dq - C dq`, `dM/dt` from successive
mass matrices.

## Rate of the robot state

`FrankaRobotStateBroadcaster::update()` runs every 1 ms (`update_rate: 1000`) and publishes once
`1e9 / frequency` ns have passed since the last publish. `frequency` defaults to 30; the 33.3 ms
wait ends on the 34th cycle, so the recordings show 29.4 Hz. `last_pub_` was taken from
`get_node()->now()` after publishing, a little after the cycle's `time`, which pushes every
publish one cycle later than intended (100 Hz would give about 91 Hz).

Changed on this branch:
- `fer_controllers_real.yaml`: `frequency: 100` for `franka_robot_state_broadcaster`.
- `franka_robot_state_broadcaster.cpp`: `last_pub_ = time;`.

Built and tested in a throwaway container (clang-format clean, `colcon test` for
`franka_robot_state_broadcaster` and `fer_ros2_bringup`: only failure is `xmllint`, which needs
network for the schema and fails the same way without the change). Not yet run on the real
robot: the published rate has to be confirmed in a recording.

`franka_robot_model_broadcaster.cpp` has the same `last_pub_` pattern and is unchanged.

## What the data supports

| | 30 Hz (recordings so far) | 100 Hz (this branch) | model at 1 kHz |
|---|---|---|---|
| Franka's estimate `tau_ext_hat_filtered` / `O_F_ext_hat_K` | one sample per 34 ms | one per 10 ms | unchanged |
| Own residual | URDF inertias only | same | Franka's model, 1 kHz |
| Impacts (10-50 ms) | peaks mostly missed | detected, peaks too low | resolved |
| Light touch (< ~5 N) | below the 2-5 N baseline | same | same |

Limits at every rate:
- Franka's estimate is filtered in the control box; a higher publish rate does not remove it.
- `m_load` is 0: a held box shows up as external force. Weigh the boxes; the gripper state
  shows when one is held.
- `O_F_ext_hat_K` assumes the contact at the hand. Contacts on other links need the contact
  point (from the trackers) and the Jacobian of that link.
- Contact and collision flags never fired in `2026-11-26_1158_coexistence_11trk_v1`. Their thresholds are set
  only through `~/set_full_collision_behavior`; nothing calls it at start-up, so the robot's
  defaults apply.

## Model at 1 kHz

`q`, `dq`, `tau_J` are already recorded at 1 kHz in `/fer/joint_states`; the model terms are
missing. Changes:
1. `franka_msgs/msg/FrankaModel.msg`: add `float64[7] gravity`; fill it in
   `FrankaRobotModel::get_values_as_message()` from `getGravityForceVector()`.
2. Spawn `franka_robot_model_broadcaster` in `fer_controllers_real.yaml` and in the bringup.
3. Publish every cycle when `frequency` is at or above the loop rate. With `frequency: 1000`
   the time check skips cycles that come early through loop jitter (catch-up cycles as short
   as 0.14 ms were measured). Same `last_pub_ = time` fix.
4. `docker_bag_recorder`: add the model topic and rebuild its image with the changed
   `franka_msgs`.

`robot_state` stays at 100 Hz: Franka's estimate is the cross-check of the own residual, and
1 kHz would add about 2.5 MB/s of data that `/fer/joint_states` already carries.

Effects:
- **Control loop.** Mass matrix, Coriolis, gravity and two Jacobians are computed in the 1 kHz
  loop on the Orin. Measured in `2026-11-26_1158_coexistence_11trk_v1`: loop total time median 39 us, p99
  100 us, max 194 us of 1000 us. The cost of the libfranka model calls on the Orin is unknown;
  read `franka_robot_model_broadcaster` execution time from `/controller_manager/statistics`
  on the first run. A cycle that misses its deadline stops the robot
  (`communication_constraints_violation`).
- **Gaps.** The loop already stalls up to 4.2 ms at times, not from compute time.
  `/fer/joint_states` has gaps up to 14 ms and 0.3 % missing samples; the model topic will
  have the same. The offline computation uses the stamps, not a fixed 1 ms step.
- **Bag size.** About 1.2 MB/s (4 GB/h) more; the recordings run at about 62 MB/s.
- **Old bags.** Unaffected: `FrankaState` is unchanged, `FrankaModel` was never recorded.

## Recordings of 2026-11-26

Bags in `~/Data/rosbags_real` (`2026-11-26_1513_coexistence_11trk_georg_v2` to `2026-11-26_1527_coexistence_11trk_georg_v6`, PickPlaceRepeat with a
person in the cell); the recording setup is described in
`~/Data/rosbags_real/2026-11-26_RecordingSetup.md`. The branch was not deployed: `robot_state`
runs at 29.4 Hz in all of them.

**Collision stops.** Two cartesian reflexes, both while picking, not from the person:

| Bag | Time | Peak \|F\| (base) | F in base (N) | max \|tau_ext\| |
|---|---|---|---|---|
| `2026-11-26_1517_coexistence_11trk_georg_v3` | +53.2 s | 21.4 N | (-0.9, -4.4, -20.9) | 11.4 Nm |
| `2026-11-26_1522_coexistence_11trk_georg_v5` | +303.7 s | 20.7 N | (-1.6, -3.5, -20.3) | 11.3 Nm |

- Gripper open and empty (80 mm), 0.6 s into a `MoveToPose` that followed the gripper opening
  and a `MoveToJoints`. Force almost straight down; nearest tracker 0.76 m (v5) and 1.95 m (v3)
  from the hand. The second before the stop has nearly the same force course in both bags.
  Most likely the open hand came down on a box or the table; in v5 three hardware grasps also
  missed. Cause not confirmed.
- The force rose from about 3 N to 21 N between two `robot_state` samples (34 ms): the peak is
  one sample, its course is only in the 1 kHz `/fer/joint_states` torques.
- Contact and collision flags fired at both stops, so the default thresholds trigger at or
  below about 21 N at the hand. Their values are still unknown.
- After the stop `effort_trajectory_controller` is deactivated, `fer_bt_server` aborts every
  following motion with outcome 14 (robot in reflex) and the tree aborts. `georg_v6` is in
  REFLEX for the whole bag.
- `last_motion_errors` keeps `cartesian_reflex` (or `communication_constraints_violation`)
  until the next motion; it is not a new error in each sample.

**No contact between person and robot** in any bag of the day. Outside the two stops
`|O_F_ext_hat_K|` stays at 2-5 N (max 7 N).

**Gaps in `/fer/joint_states`.** Largest stamp step 12-16 ms in most bags; `georg_v4` has a
104 ms gap (about 100 samples missing) where the recorder also received the LiDAR 0.4 s late;
`georg_v6` runs at 971 Hz (3 % missing).

**Control loop** (`2026-11-26_1158_coexistence_11trk_v1`): `controller_manager.total_time` median 39 us, p99
100 us, max 194 us; periodicity up to 4.2 ms at times. At the reflexes the read time rises to
1-3 ms.

## Open

- Real robot: rate of `robot_state` with `frequency: 100`.
- Pairing `/fer/joint_states` with the model topic by stamp assumes `joint_state_broadcaster`
  stamps with the cycle `time`. Not checked in its source. If not, `robot_state` has to run
  at 1 kHz as well.
- Execution time of the model calls on the Orin.
- Collision thresholds, if the flags are wanted as contact labels; the defaults fire at or
  below about 21 N.
- Cause of the collision stops in `georg_v3` and `georg_v5`: object pose against the LiDAR
  points at the stop.
