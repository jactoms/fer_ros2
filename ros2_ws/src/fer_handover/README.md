# fer_handover: the handover layer

Handover-specific processing between the tracked hand and the motion backend: a Kalman filter on
the hand pose (S6), a tracker-fault injector for tests and the handover target (anticipation v1:
distance blend, stop on retreat). Later stages (the real tracker bridge) belong here too. `fer_moveit`'s
Follow stays a generic "move the gripper towards a TF frame" action; everything reaches it
through TF, so the simulated hand, a replay and the real tracker feed it the same way.

```
TF hand ──(hand_faults, tests only)──► TF hand_noisy ──► hand_estimator ──► TF hand_filtered
                                                                       └──► TF hand_predicted
                                                      ~/pose, ~/twist ──► handover_target ──► TF handover_target
                                                    TF fer_hand_tcp ──┘
            Follow target_frame: hand | hand_filtered | hand_predicted | handover_target
```

## Nodes

| Node | Reads | Publishes |
|---|---|---|
| `hand_estimator` | TF `reference_frame` → `input_frame` (`base` → `hand`) | TF `hand_filtered` (filtered pose) and `hand_predicted` (pose `horizon` s ahead), each stamped with the measurement's own stamp; `~/pose`, `~/predicted` (`PoseWithCovarianceStamped`), `~/twist` (`TwistWithCovarianceStamped`, velocity and angular velocity), `~/innovation` (`Float64MultiArray` [t, nis_pos, nis_rot, accepted_pos, accepted_rot, restarted_pos, restarted_rot]) |
| `handover_target` | `hand_estimator`'s `~/pose` and `~/twist` (paired by stamp), TF `base` → `fer_hand_tcp` (gripper; velocity by finite difference) | TF `handover_target`, stamped with the hand sample's stamp; `~/state` [t, mode (0 tracking, 1 stopped, 2 resuming), reason (0 none, 1 retreat, 2 leaving), weight, distance, radial_speed]; mode changes logged |
| `hand_faults` (tests) | TF `base` → `hand` | TF `hand_noisy`: white noise, dropouts (no samples), single outliers, no latency; `~/fault` [t, published, outlier] as ground truth |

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

- **Distance blend** (decision D): target = hand + w·lead, lead = v·`horizon` capped at
  `max_lead`; the orientation is the hand's, never predicted (Follow's FULL keeps the target
  orientation at goal start as its reference: the prediction's ~1° of noise there stayed in the
  TCP orientation for the whole goal, presenting 1.7° instead of 1.0°). The weight w aims at 1 beyond `far`
  (30 cm: aim where the hand is going), 0 below `near` (15 cm: aim at the hand), linear between;
  once below `near` it stays 0 until d > `far` (hysteresis). w changes at most `blend_rate` per s,
  so the target never jumps.
- **Stop** (decision B), g inside the workspace box: g moves away from the base axis faster than `retreat_speed` (0.15 m/s)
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
  goal never aims at a stale frozen pose. The stop rules apply only inside the box. The box must
  not be smaller than Follow's `follow_workspace_min/max`.

## Run

```bash
ros2 launch fer_handover hand_estimator.launch.py                 # filter TF hand
ros2 launch fer_handover hand_estimator.launch.py faults:=true    # hand -> hand_noisy -> filter
ros2 launch fer_handover hand_estimator.launch.py target:=true    # + handover_target
# Follow goal target_frame 'hand_filtered' / 'hand_predicted' / 'handover_target'
```

Parameters: `config/hand_estimator.yaml`.

## Tests

`test_kalman` (initialisation, constant velocity through noise, better than the finite
difference on a reach, innovation consistency on model data, outlier rejection, jump
re-acquisition, stale samples, prediction, orientation from any start and through sign flips,
orientation outliers, settings), `test_fault_model` (pass-through, rates, seeds, settings) and
`test_target_provider` (blend far / between / near, lead cap, hysteresis, blend rate, no stop on a
reach or a short pull-back, retreat freezes where the gripper stops (with offset), leaving the
workspace, resume and glide without a jump, staying stopped outside, orientation prediction,
reset).
