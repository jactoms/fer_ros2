# fer_handover: the handover layer

Handover-specific processing between the tracked hand and the motion backend: the hand estimator
(robot_localization's EKF, configured and launched here), the handover target (anticipation v1:
distance blend, stop on retreat; v2 optional), the success detector that sends the release
signal, and the launch files for the real robot. Later stages (the real tracker bridge) belong here too. `fer_moveit`'s
Follow stays a generic "move the gripper towards a target" action. Measurements and estimates are
messages, not TF: the hand (simulated, replayed or tracked) is a
`geometry_msgs/PoseWithCovarianceStamped` topic, the estimate and the target are
`nav_msgs/Odometry` (pose and velocity under one stamp), which Follow reads with its velocity.

```
/hand/pose (tracker bridge; in tests the simulated hand) ────► hand_estimator ──► /hand_estimator/odometry
(PoseWithCovarianceStamped)                    │           (robot_localization ekf_node)        │
                                               └──── measurement_topic (lost-hand check) ──┐    ▼
                       TF fer_hand_tcp, Follow's workspace (motion server parameters) ──► handover_target
                                                                       ~/odometry (+ TF handover_target)
            Follow target_topic: /handover_target/odometry | /hand_estimator/odometry
```

## Nodes

| Node | Reads | Publishes |
|---|---|---|
| `hand_estimator` (robot_localization `ekf_node`) | `pose0` (`/hand/pose`, `PoseWithCovarianceStamped` with its covariance; a measurement in another frame than `base` is transformed with TF) | `/hand_estimator/odometry` (remapped `odometry/filtered`; `nav_msgs/Odometry`: pose + covariance in `base`, velocity and angular velocity + covariance in the hand's frame `hand_filtered`); `/diagnostics`. No TF (`publish_tf: false`) |
| `handover_target` | `odometry_topic` (`/hand_estimator/odometry`), `measurement_topic` (`/hand/pose`, the lost-hand check), TF `base` → `fer_hand_tcp` (gripper; velocity by finite difference), Follow's workspace box and reach limit read once from the motion server's `follow_workspace_*` parameters (`workspace_from`) | `~/odometry` (`nav_msgs/Odometry`, what Follow follows: the target with its velocity, 0 while stopped or the hand pulls away, else the low-passed difference of its positions, and the hand's angular velocity), stamped with the hand sample's stamp; TF `handover_target` (for RViz); `~/state` [t, mode (0 tracking, 1 stopped, 2 resuming), reason (0 none, 1 retreat, 2 leaving), weight, distance, radial_speed, horizon, gate, lead, away_speed]; mode changes logged |
| `handover_settled` | `odometry_topic` (`/hand_estimator/odometry`, its pose), TF `base` → `fer_hand_tcp` | `~/state` [t, settled, distance, motion, streak]; `/handover/release` (`std_msgs/Header`, frame_id `auto`) once per success with `release_source: auto`; service `~/reset` |

**One clock.** Every node takes its times from the hand samples' stamps (novelty, hold timers,
release) and runs with `use_sim_time` = (robot `hardware` == `mujoco`): the launch files set it as
the bringup does for the robot, and the scenario hand stamps in the same time. So in the
simulation hand, robot, Follow's `target_timeout` and the bags share MuJoCo's `/clock`; on the
real robot all run on wall time. `hand_estimator.launch.py` takes `use_sim_time:=true|false`
(default `false`).

**Lost hand.** robot_localization keeps predicting after the measurements stop: once its
`sensor_timeout` (0.1 s) has passed it publishes estimates with fresh stamps, so Follow's
`target_timeout` alone would never see a lost hand (in simulation the estimate drifted up to 2.8 m
and Follow never ended). So `handover_target` also listens to the raw measurements
(`measurement_topic`; the launch files set it to the estimator's input) and publishes no target
while the newest one is more than `measurement_timeout` (0.08 s) older than the hand sample;
Follow's `target_timeout` then ends the goal (in simulation 0.47–0.48 s after the last
measurement). Logged once on each change ("hand lost", "measurements
again"). `measurement_timeout` must lie above the tracker's normal gaps (10 ms at 100 Hz, up to
~20 ms measured) and below the estimator's own prediction timeout (robot_localization's
`sensor_timeout`, 0.1 s), so that no prediction can pass.

**Gripper source.** Both nodes read the gripper position from `gripper_source`
(`src/gripper_source.hpp`): `tf` (`base` → `fer_hand_tcp`, the package default; on the real
robot at most 20 Hz through `joint_state_publisher` and `robot_state_publisher`, measured up to
60–70 ms old) or `topic` (`gripper_topic`, default `/motion/tcp_pose`: the TCP pose Follow
publishes with `follow_tcp_source: joints`, the forward kinematics of the 1 kHz joint states,
stamped when the robot was read), so that the nodes see what Follow steers by.
`handover_robot.launch.py` sets `topic` with `follow_tcp_source:=joints`, its default. The launch
test runs for both sources; with `topic` the gripper comes only on the topic.

**Old gripper pose.** With TF, a lookup
returns the newest pose the listener has, however old, without an error, and a lost DDS sample is
resent only with the next heartbeat (Fast DDS: 3 s); each listener can be hit on its own. With the
pose older than `gripper_timeout` (0.1 s, as Follow's `follow_tcp_timeout`; fresh again at half
of it; 0 = off, and the node warns `NON-DEFAULT`; shared check `core/pose_age`):
- `handover_target` publishes its last target again, still (velocity 0) and with the new hand
  stamp, so Follow keeps its goal and holds there; the time counts in no stop or resume rule and
  no blend or glide rate (`TargetProvider::skip()`). Otherwise the blend and a retreat's freeze
  point would come from where the gripper was.
- `handover_settled` counts no sample and publishes nothing, and its success streak starts again:
  an old pose can show the gripper at the hand while it is elsewhere, and a release then would
  drop the object.
Both log each change ("gripper pose from TF is … s old", "fresh again").

## Hand estimator (robot_localization, `config/hand_estimator.yaml`)

robot_localization's EKF in a constant-velocity setting:

- **Measurement**: the tracker's pose (x, y, z, roll, pitch, yaw) with the message's own covariance,
  so the tracker bridge must fill it (the simulation's fault injector sets its noise's: 1 mm, 0.5°).
- **Model**: the measured pose corrects position and orientation; between frames velocity and
  angular velocity change randomly (process noise 0.3 per second); acceleration is practically not
  driven, as pose-only input hardly observes it. This is not an assumption of constant hand speed:
  each frame corrects the velocity, and in simulation the estimate followed accelerating and
  decelerating reaches with no measurable lag (speed error ~0.07 m/s, position error 1.3 mm with
  1 mm tracker noise, speed at rest ~0.06 m/s).
- **Outliers**: a measurement further than `pose0_rejection_threshold` (4.74 σ, chi-square 6 DoF
  99.9 %) from the prediction is rejected. There is no "restart after n rejections": after a real
  jump of the hand (10 cm) the filter accepts the new position after ~0.14 s, once its covariance
  has grown, and then overestimates the speed briefly (~0.9 m/s).
- **Prediction**: robot_localization has no look-ahead output; the look-ahead lives in
  `handover_target` (`horizon`, or `reach_horizon`). A setting with the acceleration states driven
  was quieter at rest but diverged when the hand stopped or turned sharply (the outlier gate then
  rejected the real measurements); it is not used.

## Handover target (`core/target_provider`, anticipation v1)

All rules work on the goal point g = hand + R·`offset` (set `offset` to the Follow goal's offset;
R: the hand's orientation, or the identity with `offset_turns: false`, see *Offset and orientation
mode*)
and d = |g − gripper|.

- **Distance blend**: target = hand + w·lead, lead = v·`horizon` capped at
  `max_lead`; the orientation is the hand's, never predicted (Follow's FULL keeps the target
  orientation at goal start as its reference: the prediction's ~1° of noise there stayed in the
  TCP orientation for the whole goal, presenting 1.7° instead of 1.0°). The weight w aims at 1 beyond `far`
  (30 cm: aim where the hand is going), 0 below `near` (15 cm: aim at the hand), linear between;
  once below `near` it stays 0 until d > `far` (hysteresis). w changes at most `blend_rate` per s,
  so the target never jumps.
- **Stop**, g inside the workspace box: g moves away (see *Retreat rules*) faster than `retreat_speed` (0.15 m/s)
  for `retreat_hold` (0.1 s) — *retreat* — or g predicted `leave_horizon` (0.3 s) ahead is outside
  the workspace box while it moves away faster than `leave_speed` — *leaving*. The target freezes
  so that g lies at gripper + gripper velocity·`freeze_lead`, about where the arm comes to rest:
  the arm brakes and waits (stop-safe Follow keeps it from running past). `freeze_lead` is 0.28 s
  in `config/hand_estimator.yaml` (C++ default 0.10), the arm's measured stopping time (W1 on the
  robot: 44.5 mm at 155 mm/s, 48 mm at 175 mm/s): with 0.10 the goal lay 16 mm ahead in W1 and the
  arm, braking to 45 mm, drove 29 mm back to it; with 0.28 it rests where it stops, the same largest
  excursion and no way back (robot, 23 December). It then rests about 3 cm further along its motion;
  slow stops (5-9 mm/s, N4, C5) barely change. That point is kept 5 mm
  inside the workspace: Follow ignores a goal outside it and would go on to the last one inside, the
  retreating hand's (on the robot 25 cm towards the person, W1 with the gripper at the box top). From the first sample of
  either rule on, before `retreat_hold` has passed, the target's velocity is 0: the arm answers
  with a delay and would carry out that velocity after the stop (on the robot 37 mm away from the
  frozen goal and back, N4 at speed 0.2, before this rule). With `hold_while_pulling_away` (true
  in `config/hand_estimator.yaml`, C++ default false) its position holds too, where the streak
  began, instead of following the leaving hand for those 0.1 s: Follow builds up no command
  towards it (robot, 23 December: drift after the stop N4 16.5 → 7.3 mm, C5 11.9 → 4.2 mm). A
  streak that ends without a stop (a short pull-back) gives the live hand back; a hand that leaves
  the box during the hold leaves the held point as the last one inside. Without it the position
  follows the hand until the stop. After such a still phase the node starts its velocity
  estimate afresh: the jump back to the live hand gives no velocity.
- **Left** (`exit_stop_distance`, 0 = off): g more than `release_margin` outside the box without a
  stop before it (a fast hand, or a jump after a gap in its data), and the last goal point sent
  inside further than this from the gripper: the target freezes where the gripper comes to rest
  and is kept for at least 0.1 s; otherwise Follow would drive to that last goal point. Unit-tested,
  not yet run in simulation or on the robot.
- **Resume**: g inside the box and no more than `resume_distance` (1 cm) further from the base
  axis than the closest it has been, for `resume_hold` (0.3 s) — the hand holds still or comes
  back (positions, not the velocity estimate, whose noise at rest is ±0.05 m/s): the target glides from the frozen pose to the live one at
  `resume_rate` (0.5 s), then tracks again.
- **Release**: stopped and g more than `release_margin` (2 cm) outside the box: tracks the live
  hand again at once. Outside the box Follow holds the arm at the last goal inside (the frozen
  one), so nothing moves; a hand that comes back is followed without delay, and a later Follow
  goal never aims at a stale frozen pose. The stop rules apply only inside the box, which is
  Follow's own (`follow_workspace_*`, read from the motion server).

## Offset and orientation mode (`offset`, `offset_turns`)

`handover_target` and `handover_settled` must place the goal point where Follow does. Follow's
`FULL` turns the offset with the hand (`offset_turns: true`, the default); `HOLD` keeps the
direction it had at the goal's start (`offset_turns: false`: the direction in `reference_frame`, so
the hand must start in about that frame's orientation, as the simulated hand does). With the wrong
value and a hand turned by 36°, a 10 cm offset is 6 cm off: no success, and a retreat freezes the
target 6 cm beside the gripper. `handover_robot.launch.py` sets it from `orientation_mode`. Both
parameters may be set while the nodes run, between Follow goals; the rules then start again.

## Retreat rules (`retreat_reference`)

What "the hand moves away" means for the stop, the leave-the-box check and the resume:

| `retreat_reference` | "Away" is | Crossings with a false stop (MuJoCo, 36) |
|---|---|---|
| `base` (default, v1) | the distance from the robot's base axis grows | 26 |
| `person` | motion along the fixed robot → person direction `person_direction` (x, y; default [1, 0, 0]) | 0 |

A hand crossing in front of the robot first comes closer to the base axis and then moves out
again, so `base` takes its second half for a withdraw. `person` scores sideways motion as zero;
all 38 withdraws in the wide box still stopped, 0.22 s after they began. `person` needs the
person's direction for the real setup. The demo launch uses `person`;
`hand_estimator.launch.py retreat_reference:=…` overrides the parameter file.

## Success and release (`handover_settled`, `core/settled_detector`)

- **Settled**: the gripper within `max_distance` (10 mm) of the hand's goal point (hand + R·`offset`)
  and the hand moved at most `max_motion` (15 mm) within `hold` (0.3 s), for `hold`. Measured to
  the filtered hand, not to Follow's target (frozen during a withdraw); stillness from positions,
  not the velocity estimate. Defaults from recorded simulation runs.
- **Release**: the release comes from an injectable black-box signal. `release_source: auto` turns
  each success into `/handover/release`; `manual` leaves the topic to someone else:
  `ros2 topic pub --once /handover/release std_msgs/msg/Header "{frame_id: manual}"`.
- **One release per handover** (`ReleaseLatch`): after a release the node re-arms by itself once
  the gripper is more than `rearm_distance` (0.10 m) from the goal point (the person took the
  object and left, or the arm went home), so handovers in a row need no reset and the node needs
  nothing from the motion server. `~/reset` re-arms at once; `rearm_distance: 0` = only `~/reset`.
- MuJoCo: 32 of 32 success runs released, 1.2–1.5 s after the hand stopped; none during the
  pauses before crossings (Follow fix off); two handovers in a row without a reset both released.
- With the Follow fix on (`follow_feedforward_ahead_band` 0.03) the gripper arrives sooner, so a
  1 s pause at the gripper is already a success: in the demo rehearsal C1 and W2 released at their
  first, 1 s present. Whether that is right (the person did present) or too early is a question of
  `hold`; check it with real people.

## Anticipation v2 (optional; every default keeps v1)

`core/target_provider`, turned on by `config/anticipation_v2.yaml`: look-ahead from the time to
reach (`reach_horizon`: `delay` + distance / `reach_speed`, ≤ `horizon_max`); the
constant-velocity lead capped at `cv_horizon_max` (extrapolating a slowing reach with constant
velocity runs past where it stops) and gated (hand-speed ramp, signal-to-noise with the velocity
covariance); `standoff`; changes of the target that are not the hand's own motion (lead changes,
jumps) smoothed with `target_max_speed` / `_acceleration`, so smoothing adds no lag to tracking.
The first v2 also had an IMM estimator (moving + still) and a minimum-jerk reach-end prediction;
both were removed: the deciding rules (resume, success) use positions, the gates already handle a
hand at rest, and the reach-end fit had been checked only on minimum-jerk scenarios.

## Run

```bash
ros2 launch fer_handover hand_estimator.launch.py                 # estimate /hand/pose
ros2 launch fer_handover hand_estimator.launch.py input_topic:=/hand_noisy/pose  # another input
ros2 launch fer_handover hand_estimator.launch.py target:=true    # + handover_target
ros2 launch fer_handover hand_estimator.launch.py target:=true settled:=true \
    retreat_reference:=person                                     # + success detector, person rule
# Follow goal target_topic '/hand_estimator/odometry' / '/handover_target/odometry'
```

Parameters: `config/hand_estimator.yaml` (robot_localization's EKF; the target and the success
detector, every default = v1); `config/anticipation_v2.yaml` (v2 on, load after it). Needs the
`robot_localization` package (a dependency of this one). The workspace (box and reach limit) is Follow's only: set
`follow_workspace_*` in the motion server; `handover_target` reads it from there at start and
publishes nothing until it has.

## Simulation and experiments

The simulated hand (`fer_hand_sim`), the tracker-fault injector (`fer_hand_faults`), the
one-command demo, the light simulation bringup, the demo driver and the robot stage C with the
simulated hand live in the separate experiments repository (`fer_handover_experiments`), built as
a second workspace on top of this one. This package holds what the robot needs.

## On the real robot (`handover_robot.launch.py`)

The robot (`fer_manipulation.launch.py`, every argument forwarded, `hardware:=real` by default)
and, per `stage`, what that stage needs. Nothing moves at start: the launch prints the operator's
goals for the stage (home, Follow, manual release, `ros2 bag record`), and Ctrl+C
on a sent goal cancels it.

```bash
ros2 launch fer_handover handover_robot.launch.py robot_ip:=<FCI address> stage:=B
```

| Stage | Adds | Follow `target_topic` |
|---|---|---|
| `A` | robot only; home | — |
| `B` | static goal at `static_goal_xyz` in `base`: `/static_goal` (`nav_msgs/Odometry`, stamp 0 = static) and TF `static_goal` for RViz | `/static_goal` |
| `C` | the simulated hand as the tracker, nobody within reach: `fer_handover_demo stage_c.launch.py` in the experiments repository (this launch at stage `F` with `tracker_topic:=/hand_sim/pose`) | `/handover_target/odometry` |
| `D` | robot only, standing still; the tracker bridge publishes the hand on `tracker_topic` (`/hand/pose`, `PoseWithCovarianceStamped`); record | — |
| `E` | estimator (robot_localization on `tracker_topic`), target (with the lost-hand check on `tracker_topic`), success detector | `/hand_estimator/odometry` |
| `F` | as `E` (anticipation v1) | `/handover_target/odometry` |

The robot setup, each difference from the package defaults logged as a `NON-DEFAULT` warning:
shaping profile `conservative`, also in MuJoCo (a rehearsal moves as the robot will); feed-forward
only behind the goal, `follow_ahead_band` 0.03 m (the arm goes to meet a hand that comes towards it
instead of copying its velocity; 0 = off; costs a few mm more after an aborted reach); workspace box and speed cap as in the package; `retreat_reference:=person` with
`person_direction` (measured where the person stands); no fault injector; anticipation v1;
orientation HOLD unless `orientation_mode:=full`; `release_source:=auto`, `manual` as the
fallback. The printed goals use `speed_scaling` 0.2 and `home_speed_scaling` 0.1. The release
signal ends the handover; it does not open the gripper. `robot:=false` starts only the stage's
nodes, for a robot started elsewhere (its motion server keeps its own parameters). The setup of
each run is written to the launch log folder (`handover_robot_setup.yaml`).
`hardware:=mock arm_control_type:=position hand_control_type:=position` checks the launch without
the robot; `hardware:=mujoco` rehearses a stage in the simulation.

## Tests

`test_target_provider` (blend far / between / near, lead cap, hysteresis, blend rate, no stop on a
reach or a short pull-back, retreat freezes where the gripper stops (with offset), leaving the
workspace, resume and glide without a jump, staying stopped outside, `hold_while_pulling_away`
(the target holds where the pull began, without it follows the hand until the stop, a short
pull-back gives the hand back, a hand leaving within the hold leaves the held point as the last
inside), orientation prediction, an
offset that does not turn with the hand (Follow HOLD), a new offset while it runs,
reset, skipped time counts in no rule, the measurement-age check; v2: defaults keep v1,
time-to-reach look-ahead and cap, speed and uncertainty gates, standoff, smoothing bounds a jump but
not the hand's motion; retreat rules: crossings do not stop with `person`, withdraws do, resume
uses the same reference).
`test_settled_detector` (settles after the hold once, too far / hand moving never settles, the
offset turns with the hand or (Follow HOLD) does not, a new offset starts again, reset; one release
per handover, re-arm when gripper and hand part,
`rearm_distance` 0 stays latched, two handovers in a row with the detector).
`test_pose_age` (`core/pose_age`, the age check both nodes share: static and future stamps count
as current, stale above the timeout and fresh again only at half of it, 0 = off).
`gripper_age_nodes_test.launch.py` runs both executables against a gtest binary that publishes the
hand and the gripper's TF and stalls it: a fresh pose releases after the hold; a stall within the
hold gives no release, and fresh again needs a full hold; the target holds still while the pose
is old, even with the hand moving, and follows the hand again once it is fresh. The same binary sets
`offset` on the running success detector. The estimator is
robot_localization's own, tested upstream; the handover runs in the simulation check it together
with the rest.
