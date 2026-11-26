#ifndef FER_MOVEIT__CORE__JOINT_LIMIT_GUARD_HPP_
#define FER_MOVEIT__CORE__JOINT_LIMIT_GUARD_HPP_

#include <Eigen/Core>
#include <vector>

#include "fer_moveit/core/joint_shaper.hpp"

namespace fer_moveit
{

/// \brief Keeps a shaped joint command out of the joint position limits.
///
/// JointShaper (Ruckig 0.9) limits velocity, acceleration and jerk, but not position: a joint
/// moving fast towards its limit brakes within the acceleration limit and can roll past it.
/// MoveIt Servo then returns no valid state from there, and MoveIt refuses to plan from outside
/// the bounds, so neither Follow nor a planned move gets the arm back (speed-cap test, 22 Nov:
/// joint 4 at -3.106 rad, limit -3.072).
///
/// Per joint moving towards a bound (limit minus margin), stopping_distance() is a conservative
/// estimate of how far it travels before it is at rest, from its velocity v and acceleration a
/// towards the bound, braking at the assumed deceleration D with jerk J, one control period
/// late: one period in which the acceleration may still rise by J * period, then the
/// acceleration turned round to -D (the velocity still rises while it is > 0), then constant -D,
/// then the ramp of -D back to 0. allowed_speed() is the highest speed whose stopping distance fits the room to the bound.
///
/// scale() returns one factor for the whole target velocity (the direction is kept, as the
/// shaper scales over-limit targets): the smallest over the joints; 0 if a joint is past its
/// bound in the target's direction or already moving towards its bound with a stopping distance
/// longer than the room (brake now). Far from the bounds the factor is 1 and the guard does
/// nothing.
class JointLimitGuard
{
public:
  /// \brief Result of scale(): the factor and the joint that set it (-1 if the factor is 1).
  struct Scaling
  {
    double factor{1.0};
    Eigen::Index joint{-1};
  };

  /// \param lower, upper   rad, the bounds the guard keeps the joints inside (limit -/+ margin)
  /// \param deceleration   rad/s^2, braking deceleration assumed per joint (> 0)
  /// \param jerk           rad/s^3, jerk available for braking per joint (> 0)
  /// \param period         s, control period (> 0): the brake starts one period late
  /// \throw std::invalid_argument for different sizes, non-finite values, lower >= upper,
  ///        deceleration, jerk or period <= 0.
  JointLimitGuard(
    const Eigen::VectorXd & lower, const Eigen::VectorXd & upper,
    const Eigen::VectorXd & deceleration, const Eigen::VectorXd & jerk, double period);

  /// \brief Guard for a shaping profile: bounds = [min + margin, max - margin], deceleration =
  /// \p deceleration_share x the profile's max_acceleration, jerk = the profile's max_jerk.
  /// \p margin has one value per joint or one for all.
  /// \throw std::invalid_argument for wrong sizes or invalid values.
  static JointLimitGuard from_limits(
    const std::vector<double> & min_position, const std::vector<double> & max_position,
    const std::vector<double> & margin, const ShapingLimits & limits, double period,
    double deceleration_share = 0.5);

  /// \brief Conservative distance (rad, >= 0) joint \p i travels before it is at rest, from
  /// \p speed (>= 0) and \p acceleration (rad/s^2, signed, + = faster) along its motion.
  double stopping_distance(Eigen::Index i, double speed, double acceleration) const;

  /// \brief Highest speed (rad/s, >= 0) at which joint \p i may move in \p direction (> 0: up,
  /// < 0: down) from \p position, with \p acceleration (rad/s^2, in the joint's frame) now.
  double allowed_speed(
    Eigen::Index i, double direction, double position, double acceleration = 0.0) const;

  /// \brief Factor in [0, 1] for \p target (rad/s) at \p position (rad) and the current shaped
  /// \p velocity (rad/s) and \p acceleration (rad/s^2). \throw std::invalid_argument for wrong
  /// sizes.
  Scaling scale(
    const Eigen::VectorXd & position, const Eigen::VectorXd & velocity,
    const Eigen::VectorXd & acceleration, const Eigen::VectorXd & target) const;

  Eigen::Index size() const { return lower_.size(); }
  const Eigen::VectorXd & lower() const { return lower_; }
  const Eigen::VectorXd & upper() const { return upper_; }

private:
  /// Room (rad) from \p position to the bound in \p direction; negative past it.
  double room(Eigen::Index i, double direction, double position) const;

  Eigen::VectorXd lower_, upper_, deceleration_, jerk_;
  double period_;
};

}  // namespace fer_moveit

#endif  // FER_MOVEIT__CORE__JOINT_LIMIT_GUARD_HPP_
