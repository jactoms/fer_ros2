#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <limits>
#include <optional>

#include "fer_handover/core/reach_predictor.hpp"

namespace fer_handover
{

/// \brief What "the hand moves away" means for the stop rules.
enum class RetreatReference
{
  BASE = 0,         ///< away from the robot's base axis (v1)
  REACH_START = 1,  ///< along the robot -> person direction, estimated as the horizontal direction
                    ///< from the base to where the last reach from outside the workspace began
                    ///< (the body side); the base axis until such a reach was seen
  PERSON = 2,       ///< along `person_direction` (robot -> person, horizontal)
};

/// \brief Settings of TargetProvider. Distances in m, times in s, speeds in m/s, all in the
/// reference (base) frame, whose z axis is the robot's base axis.
struct TargetSettings
{
  // Distance blend: d = distance gripper -> goal point (hand + offset).
  double horizon{0.14};    ///< s, look-ahead of the predicted hand (constant velocity)
  double max_lead{0.10};   ///< m, cap of the predicted hand's lead over the hand
  double near{0.15};       ///< m, below: aim at the hand (no lead); latched until `far`
  double far{0.30};        ///< m, above: aim at the predicted hand; between: linear blend
  double blend_rate{2.0};  ///< 1/s, how fast the blend weight may change
  // Stop on retreat, on the goal point.
  double retreat_speed{0.15};  ///< m/s, moving away from the base axis faster than this ...
  double retreat_hold{0.10};   ///< s, ... for this long: retreat
  double leave_horizon{0.30};  ///< s, the goal point predicted this far ahead is outside ...
  double leave_speed{0.05};    ///< m/s, ... while moving away faster than this: leaving
  Eigen::Vector3d workspace_min{0.25, -0.30, 0.25};  ///< m, Follow's workspace box
  Eigen::Vector3d workspace_max{0.60, 0.30, 0.50};
  /// Optional reach limit of the workspace (as Follow's follow_workspace_reach_*): inside also
  /// means within workspace_reach_radius of workspace_reach_center; <= 0 = off.
  Eigen::Vector3d workspace_reach_center{0.0, 0.0, 0.123};
  double workspace_reach_radius{0.0};
  double freeze_lead{0.10};  ///< s, stop target = gripper + its velocity x this
  /// m, STOPPED or RESUMING with the goal point this far outside the box: back to TRACKING
  /// (Follow holds the arm itself while the goal is outside).
  double release_margin{0.02};
  // Resume.
  /// m, the goal point stays inside and no more than this further from the base axis than
  /// its closest since the stop ...
  double resume_distance{0.01};
  double resume_hold{0.30};  ///< s, ... for this long: resume
  double resume_rate{2.0};   ///< 1/s, the stop target glides back to the live target at this
  /// Offset of the goal point in the target frame: the same as the Follow goal's offset.
  Eigen::Vector3d offset{0.0, 0.0, 0.0};

  // Anticipation v2. Every default keeps v1's behaviour.
  /// Look-ahead from the time the arm needs to reach the goal point, instead of `horizon`:
  /// tau = delay + |predicted goal - gripper| / reach_speed, capped at horizon_max.
  bool reach_horizon{false};
  double delay{0.14};       ///< s, loop delay added to the time to reach
  double reach_speed{0.5};  ///< m/s, speed the arm is assumed to close at
  double horizon_max{0.6};  ///< s, cap of tau
  /// s, cap of the look-ahead of the constant-velocity lead: extrapolating a slowing reach with
  /// constant velocity runs past where it stops, so far anticipation comes from the reach-end
  /// prediction, not from a long constant-velocity look-ahead. Large = no cap (v1).
  double cv_horizon_max{10.0};
  /// Certainty gate on the constant-velocity lead: ramps from 0 at gate_speed_low to 1 at
  /// gate_speed_high (hand speed); both 0 = off.
  double gate_speed_low{0.0};
  double gate_speed_high{0.0};
  /// Shrinks the lead by its signal-to-noise ratio: |lead|^2 / (|lead|^2 + k tau^2 tr(Sigma_v));
  /// 0 = off.
  double gate_uncertainty{0.0};
  /// Multiply the constant-velocity lead by (1 - the estimator's still probability), if given.
  bool use_still_probability{false};
  /// Predict where the reach ends (ReachPredictor) and blend it in by its confidence.
  bool reach_prediction{false};
  /// The predicted end is not weighted by the distance blend (the blend weights only the
  /// constant-velocity part): the arm aims at the predicted stop also when it is near the hand.
  bool reach_prediction_near{false};
  ReachSettings reach{};
  double standoff{0.0};  ///< m, the lead stops this much short of the predicted point
  /// Keep the predicted goal point inside the workspace box shrunk by clip_margin (only the lead
  /// is shortened; a hand outside the box is not pulled in).
  bool clip_to_workspace{false};
  double clip_margin{0.01};  ///< m
  /// Changes of the target that are not the hand's own motion (lead changes, jumps) are smoothed
  /// with this speed and acceleration limit; 0 = off.
  double target_max_speed{0.0};         ///< m/s
  double target_max_acceleration{0.0};  ///< m/s^2
  /// Reference of the retreat, leaving and resume rules ("away from the robot"). BASE (v1) mistakes
  /// a hand crossing in front of the robot for a retreat or for leaving once it is past the centre
  /// (moving away from the base axis); REACH_START and PERSON measure along the robot -> person
  /// axis, which a crossing does not move along.
  RetreatReference retreat_reference{RetreatReference::BASE};
  Eigen::Vector3d person_direction{1.0, 0.0, 0.0};  ///< robot -> person (only x, y are used)

  /// \throws std::invalid_argument if a value is out of range.
  void validate() const;
};

/// \brief The hand as the estimator sees it at time t.
struct HandState
{
  double t{0.0};                                      ///< s, sample stamp
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< m
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};             ///< m/s
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};     ///< rad/s, base frame
  Eigen::Matrix3d velocity_covariance{Eigen::Matrix3d::Zero()};  ///< (m/s)^2
  /// Probability that the hand is still (estimator's IMM), NaN if not known.
  double still_probability{std::numeric_limits<double>::quiet_NaN()};
};

/// \brief What TargetProvider does.
enum class TargetMode
{
  TRACKING = 0,  ///< live target: hand blended with the predicted hand
  STOPPED = 1,   ///< retreat or leaving: the target is frozen where the gripper stops
  RESUMING = 2,  ///< gliding from the frozen target back to the live one
};

/// \brief Why the provider stopped (STOPPED, RESUMING) or NONE.
enum class StopReason
{
  NONE = 0,
  RETREAT = 1,  ///< the hand moves away from the robot
  LEAVING = 2,  ///< the goal point is predicted to leave the workspace
};

struct Target
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  TargetMode mode{TargetMode::TRACKING};
  StopReason reason{StopReason::NONE};
  double weight{0.0};        ///< blend weight of the prediction, 0 = hand, 1 = predicted hand
  double distance{0.0};      ///< m, gripper -> goal point (hand + offset)
  double radial_speed{0.0};  ///< m/s, of the goal point, > 0 away from the base axis
  // Anticipation v2 diagnostics.
  double horizon{0.0};           ///< s, look-ahead used (tau)
  double gate{1.0};              ///< certainty gate on the constant-velocity lead, 0 .. 1
  double reach_confidence{0.0};  ///< confidence of the reach-end prediction, 0 .. 1
  double reach_progress{0.0};    ///< fraction of the reach done (fit), 0 .. 1
  double lead{0.0};              ///< m, lead of the live target over the hand (after weight)
  double away_speed{0.0};        ///< m/s, of the goal point away from the robot (retreat reference)
};

/// \brief Turns the estimated hand into the frame Follow follows (anticipation v1, with the
/// optional v2 parts below).
///
/// TRACKING: target = hand blended with the hand predicted `horizon` ahead (lead capped at
/// `max_lead`); the orientation is the hand's (never predicted: Follow's FULL keeps the target
/// orientation at goal start as its reference, so prediction noise there would stay for the whole
/// goal). The weight's goal is 1 beyond `far`, 0 below
/// `near` and linear between, with hysteresis: once below `near` it stays 0 until the distance
/// exceeds `far` again. The weight itself changes at most `blend_rate` per s, so the target never
/// jumps.
///
/// STOPPED: entered from TRACKING or RESUMING when, for `retreat_hold` in a row, the goal point
/// is inside the workspace box and moves away from the base axis faster than `retreat_speed`
/// (RETREAT), or its prediction
/// `leave_horizon` ahead is outside the workspace box while it moves away faster than
/// `leave_speed` (LEAVING). The target is frozen so that the goal point (target + offset) lies
/// at gripper + gripper velocity x `freeze_lead` (about where the arm comes to rest): the arm
/// brakes and waits. The orientation is frozen too.
///
/// RESUMING: entered from STOPPED once, for `resume_hold` in a row, the goal point is inside
/// the box and no more than `resume_distance` further from the base axis than the closest it has
/// been in that time (a hand that holds still or comes back; positions, not the velocity
/// estimate, so tracker noise does not break the streak). The target
/// glides from the frozen one to the live one at `resume_rate` (fraction per s), then TRACKING.
///
/// Release: STOPPED or RESUMING with the goal point more than `release_margin` outside the box:
/// TRACKING at once. Outside the box Follow holds the arm at the last goal inside (the frozen
/// one); tracking the live hand again means a hand that comes back is followed without delay
/// and a later Follow goal never aims at a stale frozen pose. The box must not be smaller than
/// Follow's (`follow_workspace_min/max`), or the arm would follow a retreating hand between them.
///
/// Anticipation v2 (each part off by default):
/// - reach_horizon: the look-ahead is the time the arm needs to reach the predicted goal point
///   (delay + distance / reach_speed, fixed point of three iterations, capped at horizon_max)
///   instead of the fixed `horizon`.
/// - Certainty gate on the constant-velocity lead v * tau: a speed ramp (no lead from velocity
///   noise at rest), a signal-to-noise shrink with the estimator's velocity covariance, and
///   (1 - still probability) from an IMM estimator.
/// - reach_prediction: the predicted end of the reach replaces the constant-velocity lead by its
///   confidence, so the target goes to where the hand will stop and not past it.
/// - standoff shortens the lead; clip_to_workspace keeps the predicted goal point inside the box.
/// - target_max_speed / _acceleration: what the hand's own motion does not explain (lead changes,
///   a jump) reaches the target with bounded speed and acceleration; the hand's motion itself
///   passes unfiltered, so smoothing adds no lag to tracking.
class TargetProvider
{
public:
  explicit TargetProvider(const TargetSettings & settings);

  /// \brief One step at the hand's sample time.
  /// \param hand             estimated hand; hand.t must increase between calls
  /// \param gripper          gripper (TCP) position, m
  /// \param gripper_velocity gripper velocity, m/s
  Target update(
    const HandState & hand, const Eigen::Vector3d & gripper,
    const Eigen::Vector3d & gripper_velocity);

  /// \brief Forget everything (next update starts TRACKING, weight from the distance).
  void reset();

  const TargetSettings & settings() const { return settings_; }

private:
  /// \p p inside the workspace box grown by \p margin on every side.
  bool inside(const Eigen::Vector3d & p, double margin) const;
  /// Largest factor in [0, 1] that keeps \p from + factor * \p step inside the box shrunk by
  /// \p margin (\p from inside it).
  double inside_factor(
    const Eigen::Vector3d & from, const Eigen::Vector3d & step, double margin) const;

  TargetSettings settings_;
  bool started_{false};
  double last_t_{0.0};
  TargetMode mode_{TargetMode::TRACKING};
  StopReason reason_{StopReason::NONE};
  bool latched_near_{false};
  double weight_{0.0};
  double retreat_time_{0.0};  ///< s the retreat rule has held in a row
  double leave_time_{0.0};    ///< s the leaving rule has held in a row
  double resume_time_{0.0};   ///< s the resume rule has held in a row
  double resume_radius_{
    0.0};              ///< m, smallest "awayness" of the goal point (retreat reference) since
  double glide_{0.0};  ///< 0 frozen .. 1 live (RESUMING)
  Eigen::Vector3d frozen_position_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond frozen_orientation_{Eigen::Quaterniond::Identity()};
  // v2
  ReachPredictor reach_;
  Eigen::Vector3d last_live_{Eigen::Vector3d::Zero()};  ///< live target before smoothing
  Eigen::Vector3d last_velocity_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d smooth_offset_{Eigen::Vector3d::Zero()};  ///< output - live target
  double smooth_speed_{0.0};  ///< m/s, speed the offset currently decays at
  bool smooth_started_{false};
  // Retreat reference REACH_START: goal point at the start of the last reach from outside the box.
  Eigen::Vector3d body_goal_{Eigen::Vector3d::Zero()};
  bool have_body_{false};
  bool reach_was_active_{false};
};

/// \brief Whether an estimate stamped \p estimate_t still rests on a measurement: the newest
/// measurement (stamped \p measurement_t; none before the first) is at most \p timeout s older.
///
/// An estimator that keeps predicting after the measurements stop (robot_localization does once
/// its sensor_timeout has passed) publishes estimates with fresh stamps, so a consumer's staleness
/// check on the estimate never sees a lost hand; this check on the measurement does.
bool measurement_fresh(double estimate_t, std::optional<double> measurement_t, double timeout);

}  // namespace fer_handover
