# fer_handover: the handover layer

Handover-specific processing between the tracked hand and the motion backend: a Kalman filter on
the hand pose, a tracker-fault injector for tests, the handover target (anticipation v1:
distance blend, stop on retreat; v2 optional), the success detector that sends the release
signal, and a one-command simulation demo. Later stages (the real tracker bridge) belong here too. `fer_moveit`'s
Follow stays a generic "move the gripper towards a target" action. Measurements and estimates are
messages, not TF: the hand (simulated, replayed or tracked) is a
`geometry_msgs/PoseWithCovarianceStamped` topic, the estimate and the target are
`nav_msgs/Odometry` (pose and velocity under one stamp), which Follow reads with its velocity.

```
/hand/pose ──(hand_faults, tests only)──► /hand_noisy/pose ──► hand_estimator ──► ~/odometry ──┐
(PoseWithCovarianceStamped)                                     (+ TF hand_filtered,           │
                                                                 hand_predicted, for RViz)     ▼
                       TF fer_hand_tcp, Follow's workspace (motion server parameters) ──► handover_target
                                                                       ~/odometry (+ TF handover_target)
            Follow target_topic: /handover_target/odometry | /hand_estimator/odometry
```

## Nodes

| Node | Reads | Publishes |
|---|---|---|
| `hand_estimator` | `input_topic` (`/hand/pose`, `PoseWithCovarianceStamped`; a measurement in another frame than `reference_frame` is transformed with TF) | `~/odometry` (`nav_msgs/Odometry`: filtered pose + covariance in `base`, velocity and angular velocity + covariance in the hand's frame `hand_filtered`, one stamp: the measurement's); `~/predicted` (`PoseWithCovarianceStamped`, `horizon` s ahead); TF `hand_filtered`, `hand_predicted` (for RViz); `~/innovation` (`Float64MultiArray` [t, nis_pos, nis_rot, accepted_pos, accepted_rot, restarted_pos, restarted_rot]) |
| `handover_target` | `odometry_topic` (`/hand_estimator/odometry`), TF `base` → `fer_hand_tcp` (gripper; velocity by finite difference), Follow's workspace box and reach limit read once from the motion server's `follow_workspace_*` parameters (`workspace_from`) | `~/odometry` (`nav_msgs/Odometry`, what Follow follows: the target with its velocity, 0 while stopped, else the low-passed difference of its positions, and the hand's angular velocity), stamped with the hand sample's stamp; TF `handover_target` (for RViz); `~/state` [t, mode (0 tracking, 1 stopped, 2 resuming), reason (0 none, 1 retreat, 2 leaving), weight, distance, radial_speed]; mode changes logged |
| `handover_settled` | `odometry_topic` (`/hand_estimator/odometry`, its pose), TF `base` → `fer_hand_tcp` | `~/state` [t, settled, distance, motion, streak]; `/handover/release` (`std_msgs/Header`, frame_id `auto`) once per success with `release_source: auto`; service `~/reset` |
| `hand_faults` (tests) | `input_topic` (`/hand/pose`) | `output_topic` (`/hand_noisy/pose`, same stamp and frame, covariance = the noise's): white noise, dropouts (no samples), single outliers, no latency; `~/fault` [t, published, outlier] as ground truth |

**One clock.** Every node takes its times from the hand samples' stamps (novelty, hold timers,
release) and runs with `use_sim_time` = (robot `hardware` == `mujoco`): the launch files set it as
the bringup does for the robot, and the scenario hand stamps in the same time. So in the
simulation hand, robot, Follow's `target_timeout` and the bags share MuJoCo's `/clock`; on the
real robot all run on wall time. `hand_estimator.launch.py` takes `use_sim_time:=true|false`
(default `false`).

The estimator publishes only when a new measurement arrives, so a consumer's own staleness check
(Follow's `target_timeout`) sees a dropout exactly as on the raw frame. A rejected measurement
(outlier) publishes the filter's prediction for that stamp instead.

## Filters (`core/kalman`, Eigen only, no ROS)

- **Position**: constant velocity, state [p, v], white acceleration of spectral density
  `process_noise` (q, m²/s³), measurement noise `measurement_noise` (r, m per axis). Times are
  the samples' own stamps.
- **Orientation**: the same model on the rotation, as an error-state (multiplicative) filter:
  nominal orientation q and angular velocity w (base frame); prediction q ← exp(w·dt)·q;
  residual log(z·q⁻¹), so a quaternion's sign does not matter.
- **Outlier gate**: a measurement whose normalised innovation squared exceeds `gate`
  (chi-square, 3 DoF; 16.27 = 99.9 %) is rejected. After `max_rejections` rejections in a row the
  filter restarts on the new measurement: the target really moved (a jump).
- **Prediction**: p + v·τ and exp(w·τ)·q with their covariance; `horizon` τ = 0.14 s compensates
  the loop delay measured in the Follow campaigns.
- **Tuning** (`process_noise` 0.3 for both): on the scenario library (N1–N4, P1, 1 mm / 0.5°
  noise) the velocity error while the hand moves drops from 0.134 m/s (Follow's finite difference
  with a 0.05 s low-pass) to 0.075 m/s, the angular velocity error from 16 to 11 deg/s.

## Handover target (`core/target_provider`, anticipation v1)

All rules work on the goal point g = hand + R·`offset` (set `offset` to the Follow goal's offset)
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
  the arm brakes and waits (stop-safe Follow keeps it from running past).
- **Resume**: g inside the box and no more than `resume_distance` (1 cm) further from the base
  axis than the closest it has been, for `resume_hold` (0.3 s) — the hand holds still or comes
  back (positions, not the velocity estimate, whose noise at rest is ±0.05 m/s): the target glides from the frozen pose to the live one at
  `resume_rate` (0.5 s), then tracks again.
- **Release**: stopped and g more than `release_margin` (2 cm) outside the box: tracks the live
  hand again at once. Outside the box Follow holds the arm at the last goal inside (the frozen
  one), so nothing moves; a hand that comes back is followed without delay, and a later Follow
  goal never aims at a stale frozen pose. The stop rules apply only inside the box, which is
  Follow's own (`follow_workspace_*`, read from the motion server).

## Retreat rules (`retreat_reference`)

What "the hand moves away" means for the stop, the leave-the-box check and the resume:

| `retreat_reference` | "Away" is | Crossings with a false stop (MuJoCo, 36) |
|---|---|---|
| `base` (default, v1) | the distance from the robot's base axis grows | 26 |
| `reach_start` | motion along the direction from where the last reach from outside the box began | 0 |
| `person` | motion along the fixed robot → person direction `person_direction` (x, y; default [1, 0, 0]) | 0 |

A hand crossing in front of the robot first comes closer to the base axis and then moves out
again, so `base` takes its second half for a withdraw. `person` scores sideways motion as zero;
all 38 withdraws in the wide box still stopped, 0.22 s after they began. `person` needs the
person's direction for the real setup; `reach_start` needs no setting but missed one withdraw
(H2, 1 in 3). The demo launch uses `person`; `hand_estimator.launch.py retreat_reference:=…`
overrides the parameter file.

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

- **IMM estimator** (`hand_estimator` `position.model: imm`, `core/kalman` `PositionImm`): two
  models on the same state, constant velocity (the hand moves) and still (velocity 0, a small
  position random walk for a presenting hand's drift), mixed with Markov switching
  probabilities (`switch_rate`), the standard interacting multiple model (IMM) cycle.
  The combined velocity is the moving model's weighted by its probability, so
  at rest it settles to ~0 instead of carrying the constant-velocity filter's ±0.05 m/s of
  noise; `~/motion` publishes the still probability. The gate rejects only what both models find
  an outlier; restart as before.
- **Reach-end prediction** (`core/reach_predictor`): once the hand is past its peak speed, the
  displacement since the reach began is fitted with a minimum-jerk movement
  over its duration T and start t0 (coarse grid and two refinements; the reach length in closed
  form). Start, peak and stop are detected from positions over 0.1 s, not from the noisy
  velocity estimate. A prediction counts only past half the fitted reach, with a small residual,
  if the fit reproduces the speed measured now, and if two fits in a row agree within 2 cm;
  confidence ramps to 1 at 75 % of the reach.
  Caveat: the simulated hand
  is itself built from minimum-jerk units, so the sim flatters this part; the campaign therefore
  also uses skewed, corrected, changed, slow, fast, long, lateral and hesitating reaches.
- **Provider** (`core/target_provider`): look-ahead from the time to reach (`reach_horizon`:
  `delay` + distance / `reach_speed`, ≤ `horizon_max`); the constant-velocity part of the lead is
  capped at `cv_horizon_max` (extrapolating a slowing reach with constant velocity runs past where
  it stops: far anticipation comes from the reach-end prediction) and gated (hand-speed ramp,
  signal-to-noise with the velocity covariance, 1 − still probability); the predicted end is
  blended in by its confidence and caps the lead (never past it); `standoff`; the predicted goal
  point clipped into the workspace box; changes of the target that are not the hand's own motion
  (lead changes, jumps) smoothed with `target_max_speed` / `_acceleration`, so smoothing adds no
  lag to tracking. `~/state` gains horizon, gate, reach confidence and progress, lead, still
  probability.

## Run

```bash
ros2 launch fer_handover hand_estimator.launch.py                 # filter /hand/pose
ros2 launch fer_handover hand_estimator.launch.py faults:=true    # /hand/pose -> /hand_noisy/pose -> filter
ros2 launch fer_handover hand_estimator.launch.py target:=true    # + handover_target
ros2 launch fer_handover hand_estimator.launch.py target:=true settled:=true \
    retreat_reference:=person                                     # + success detector, person rule
# Follow goal target_topic '/hand_estimator/odometry' / '/handover_target/odometry'
```

Parameters: `config/hand_estimator.yaml` (every default = v1); `config/anticipation_v2.yaml`
(v2 on, load after it). The workspace (box and reach limit) is Follow's only: set
`follow_workspace_*` in the motion server; `handover_target` reads it from there at start and
publishes nothing until it has.

## Demo in the simulation (`handover_demo.launch.py`)

One command starts the MuJoCo robot with RViz, the scenario hand (`fer_hand_mjc`), the fault
injector, the estimator, the target, the success detector and a driver
(`scripts/handover_demo.py`). The driver homes the arm, starts Follow on `handover_target`, starts
the scenario and ends Follow on the release signal (`repeat` handovers in a row; it does not reset
the success detector, which re-arms by itself). It rides out start-up races: goals are sent until
the motion server accepts them, a failed home move is repeated for up to 60 s, and a Follow goal
that ends before the hand starts (gripper TF not known yet) is sent again for up to 10 s.

```bash
ros2 launch fer_handover handover_demo.launch.py bringup:=light scenario:=C9_side_then_curve \
    variant:=v2 log_level:=info
```

| Argument | Values (default first) | Meaning |
|---|---|---|
| `scenario` | `N1_reach_present`, any file in `fer_hand_mjc/scenarios` | the hand's motion |
| `variant` | `v1`, `v2` | anticipation version (v2 = IMM + reach-end prediction) |
| `retreat_reference` | `person`, `base`, `reach_start` | stop rule (package default `base`) |
| `follow_ahead_band` | `0.03`, `0` = off | Follow feed-forward only behind the goal (package default 0) |
| `workspace` | `current`, `wide` | Follow box (wide = larger box + reach limit; the target reads it from Follow) |
| `release_source` | `auto`, `manual` | release from the success detector or by hand |
| `orientation_mode` | `hold`, `full` | Follow orientation mode |
| `bringup` | `full`, `light` | robot bringup (`light` = `sim_light.launch.py`) |
| `repeat`, `seed`, `offset_z`, `speed_scaling`, `faults`, `log_level` | | as named; `log_level:=info` shows the nodes' messages |

The demo defaults `person` and `0.03` are the setup of the simulation campaign; the package
defaults stay `base` and 0. `retreat_reference:=base follow_ahead_band:=0` gives the package
behaviour back. `workspace` and `follow_ahead_band` go into a temporary copy of `fer_moveit`'s
motion server parameters; an explicit `motion_server_params_file` is used unchanged. The launch
logs the active configuration (`handover demo: …`).

**`handover_demo_sim_dynamics.launch.py`**: the same demo with the robot dynamics of the
simulation campaign, every argument forwarded. It sets `FER_SIM_DAMPING=0` and
`FER_SIM_FRICTION=0.27,0.44,0.32,0.64,0.42,0.15,0.28` (MuJoCo joint damping off, friction loss
identified for the FER; see `fer_ros2_bringup`) before the robot description is built, and logs
this as a `NON-DEFAULT` warning. `sim_damping` and `sim_friction` change the values (one or 7).
`handover_demo.launch.py` alone keeps upstream's `dynamics.yaml`.

**`sim_light.launch.py`** (`bringup:=light`): the platform bringup without grasp planner, gripper
server and mock perception, and `joint_state_broadcaster` at `joint_state_rate` (200 Hz; the
controllers stay at 1000 Hz). Each difference is logged as a `NON-DEFAULT` warning; the platform's
launch files are unchanged. The idle simulation uses 3.8 instead of 8.4 cores; 52 runs repeated in
both setups agreed within the run-to-run noise. The real robot publishes joint states at 30 Hz
anyway.

## On the real robot (`handover_robot.launch.py`)

The robot (`fer_manipulation.launch.py`, every argument forwarded, `hardware:=real` by default)
and, per `stage`, what that stage needs. Nothing moves at start: the launch prints the operator's
goals for the stage (home, Follow, start the hand, manual release, `ros2 bag record`), and Ctrl+C
on a sent goal cancels it.

```bash
ros2 launch fer_handover handover_robot.launch.py robot_ip:=<FCI address> stage:=B
```

| Stage | Adds | Follow `target_topic` |
|---|---|---|
| `A` | robot only; home | — |
| `B` | static goal at `static_goal_xyz` in `base`: `/static_goal` (`nav_msgs/Odometry`, stamp 0 = static) and TF `static_goal` for RViz | `/static_goal` |
| `C` | scenario hand without MuJoCo (`backend:=kinematic`, waits for `/hand_mjc/start`), estimator, target, success detector; nobody within reach | `/handover_target/odometry` |
| `D` | robot only, standing still; the tracker bridge publishes the hand on `tracker_topic` (`/hand/pose`, `PoseWithCovarianceStamped`); record | — |
| `E` | estimator (on `tracker_topic`), target, success detector | `/hand_estimator/odometry` |
| `F` | as `E` (anticipation v1) | `/handover_target/odometry` |

The robot setup, each difference from the package defaults logged as a `NON-DEFAULT` warning:
shaping profile `conservative`, also in MuJoCo (a rehearsal moves as the robot will); feed-forward
ahead band off; workspace box and speed cap as in the package; `retreat_reference:=person` with
`person_direction` (measured where the person stands); no fault injector; anticipation v1;
orientation HOLD unless `orientation_mode:=full`; `release_source:=auto`, `manual` as the
fallback. The printed goals use `speed_scaling` 0.2 and `home_speed_scaling` 0.1. The release
signal ends the handover; it does not open the gripper. `robot:=false` starts only the stage's
nodes, for a robot started elsewhere (its motion server keeps its own parameters). The setup of
each run is written to the launch log folder (`handover_robot_setup.yaml`).
`hardware:=mock arm_control_type:=position hand_control_type:=position` checks the launch without
the robot; `hardware:=mujoco` rehearses a stage in the simulation.

## Tests

`test_kalman` (initialisation, constant velocity through noise, better than the finite
difference on a reach, innovation consistency on model data, outlier rejection, jump
re-acquisition, stale samples, prediction, orientation from any start and through sign flips,
orientation outliers, settings), `test_fault_model` (pass-through, rates, seeds, settings) and
`test_target_provider` (blend far / between / near, lead cap, hysteresis, blend rate, no stop on a
reach or a short pull-back, retreat freezes where the gripper stops (with offset), leaving the
workspace, resume and glide without a jump, staying stopped outside, orientation prediction,
reset). v2: `test_imm` (still hand: quiet velocity and high still probability; moving hand; fast
switch at the start and end of a reach; valid probabilities and covariance; outlier and jump;
stale samples), `test_reach_predictor` (exact end of clean reaches of 0.6–1.4 s only past their
peak, with tracker noise, a reach changed in flight converges on the new end, end of the reach),
`test_target_provider` v2 cases (defaults keep v1, time-to-reach look-ahead and cap, speed,
still-probability and uncertainty gates, standoff, workspace clip, the predicted end caps the lead
where the constant-velocity lead runs past, smoothing bounds a jump but not the hand's motion),
retreat rules (crossings do not stop with `person` / `reach_start`, withdraws do, resume uses the
same reference). `test_settled_detector` (settles after the hold once, too far / hand moving never
settles, the offset turns with the hand, reset; one release per handover, re-arm when gripper and
hand part, `rearm_distance` 0 stays latched, two handovers in a row with the detector).
