#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace fer_handover
{

/// \brief Settings of TargetProvider. Distances in m, times in s, speeds in m/s, all in the
/// reference (base) frame, whose z axis is the robot's base axis.
struct TargetSettings
{
  // Distance blend (decision D): d = distance gripper -> goal point (hand + offset).
  double horizon{0.14};    ///< s, look-ahead of the predicted hand (constant velocity)
  double max_lead{0.10};   ///< m, cap of the predicted hand's lead over the hand
  double near{0.15};       ///< m, below: aim at the hand (no lead); latched until `far`
  double far{0.30};        ///< m, above: aim at the predicted hand; between: linear blend
  double blend_rate{2.0};  ///< 1/s, how fast the blend weight may change
  // Stop on retreat (decision B), on the goal point.
  double retreat_speed{0.15};  ///< m/s, moving away from the base axis faster than this ...
  double retreat_hold{0.10};   ///< s, ... for this long: retreat
  double leave_horizon{0.30};  ///< s, the goal point predicted this far ahead is outside ...
  double leave_speed{0.05};    ///< m/s, ... while moving away faster than this: leaving
  Eigen::Vector3d workspace_min{0.25, -0.30, 0.25};  ///< m, Follow's workspace box
  Eigen::Vector3d workspace_max{0.60, 0.30, 0.50};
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

  /// \throws std::invalid_argument if a value is out of range.
  void validate() const;
};

/// \brief The hand as the estimator sees it at time t.
struct HandState
{
  double t{0.0};                                      ///< s, sample stamp
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< m
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};          ///< m/s
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};  ///< rad/s, base frame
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
};

/// \brief Turns the estimated hand into the frame Follow follows (anticipation v1).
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

  TargetSettings settings_;
  bool started_{false};
  double last_t_{0.0};
  TargetMode mode_{TargetMode::TRACKING};
  StopReason reason_{StopReason::NONE};
  bool latched_near_{false};
  double weight_{0.0};
  double retreat_time_{0.0};   ///< s the retreat rule has held in a row
  double leave_time_{0.0};     ///< s the leaving rule has held in a row
  double resume_time_{0.0};    ///< s the resume rule has held in a row
  double resume_radius_{0.0};  ///< m, closest distance of the goal point to the base axis since
  double glide_{0.0};          ///< 0 frozen .. 1 live (RESUMING)
  Eigen::Vector3d frozen_position_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond frozen_orientation_{Eigen::Quaterniond::Identity()};
};

}  // namespace fer_handover
