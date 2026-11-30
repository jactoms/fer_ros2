# fer_handover: the handover layer

Handover-specific processing between the tracked hand and the motion backend: a Kalman filter on
the hand pose (S6) and a tracker-fault injector for tests. Later stages (anticipation: meeting
point, distance blend, stop on retreat; the real tracker bridge) belong here too. `fer_moveit`'s
Follow stays a generic "move the gripper towards a TF frame" action; everything reaches it
through TF, so the simulated hand, a replay and the real tracker feed it the same way.

```
TF hand ──(hand_faults, tests only)──► TF hand_noisy ──► hand_estimator ──► TF hand_filtered
                                                                       └──► TF hand_predicted
                                                       Follow target_frame: hand | hand_filtered | hand_predicted
```

## Nodes

| Node | Reads | Publishes |
|---|---|---|
| `hand_estimator` | TF `reference_frame` → `input_frame` (`base` → `hand`) | TF `hand_filtered` (filtered pose) and `hand_predicted` (pose `horizon` s ahead), each stamped with the measurement's own stamp; `~/pose`, `~/predicted` (`PoseWithCovarianceStamped`), `~/twist` (`TwistWithCovarianceStamped`, velocity and angular velocity), `~/innovation` (`Float64MultiArray` [t, nis_pos, nis_rot, accepted_pos, accepted_rot, restarted_pos, restarted_rot]) |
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

## Run

```bash
ros2 launch fer_handover hand_estimator.launch.py                 # filter TF hand
ros2 launch fer_handover hand_estimator.launch.py faults:=true    # hand -> hand_noisy -> filter
# Follow the filtered or the predicted hand: Follow goal target_frame 'hand_filtered' / 'hand_predicted'
```

Parameters: `config/hand_estimator.yaml`.

## Tests

`test_kalman` (initialisation, constant velocity through noise, better than the finite
difference on a reach, innovation consistency on model data, outlier rejection, jump
re-acquisition, stale samples, prediction, orientation from any start and through sign flips,
orientation outliers, settings) and `test_fault_model` (pass-through, rates, seeds, settings).
