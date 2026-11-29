#ifndef FER_MOVEIT__CORE__JOINT_SHAPER_HPP_
#define FER_MOVEIT__CORE__JOINT_SHAPER_HPP_

#include <Eigen/Core>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace fer_moveit
{

/// \brief Velocity, acceleration and jerk limits per joint, in the joint group's order.
struct ShapingLimits
{
  std::vector<double> max_velocity;      ///< rad/s
  std::vector<double> max_acceleration;  ///< rad/s^2
  std::vector<double> max_jerk;          ///< rad/s^3

  /// \throw std::invalid_argument unless every list has \p joints finite values > 0.
  void validate(std::size_t joints) const;
};

/// \brief The shaping profile to use on \p hardware: \p mujoco_profile on "mujoco" if it is not
/// empty, else \p profile. The real robot (and anything else) gets \p profile, so a forgotten or
/// unknown setting falls back to the profile meant for the hardware.
std::string shaping_profile_for(
  const std::string & hardware, const std::string & profile, const std::string & mujoco_profile);

/// \brief Jerk-limited shaping of a joint velocity command, one control period at a time.
///
/// Each step() moves the joint state one period towards a target velocity without exceeding
/// the velocity, acceleration or jerk limit of any joint (Ruckig, velocity control, all joints
/// time-synchronised so they reach the target together and the TCP keeps its direction). The
/// target is recomputed every period, so the command can change at any time. The position is
/// the integral of the shaped velocity: the joint command stays consistent.
class JointShaper
{
public:
  /// \brief Shaped joint state.
  struct State
  {
    Eigen::VectorXd position;      ///< rad
    Eigen::VectorXd velocity;      ///< rad/s
    Eigen::VectorXd acceleration;  ///< rad/s^2
  };

  /// \throw std::invalid_argument for invalid \p limits or \p period <= 0.
  JointShaper(const ShapingLimits & limits, std::size_t joints, double period);
  ~JointShaper();
  JointShaper(const JointShaper &) = delete;
  JointShaper & operator=(const JointShaper &) = delete;

  /// \brief Start from \p position and \p velocity with zero acceleration.
  /// \throw std::invalid_argument for wrong sizes or non-finite values.
  void reset(const Eigen::VectorXd & position, const Eigen::VectorXd & velocity);

  /// \brief Use \p scaling (0, 1] of every joint's velocity limit from now on (1 = the full
  /// limit). Acceleration and jerk stay: a slower arm brakes from less speed, it does not brake
  /// more gently. \throw std::invalid_argument outside (0, 1].
  void set_velocity_scaling(double scaling);
  double velocity_scaling() const { return velocity_scaling_; }

  /// \brief One period towards \p target_velocity.
  ///
  /// A target above a joint's (scaled) velocity limit is scaled down as a whole vector (the
  /// direction is kept). With \p synchronized (the default) all joints reach the target together; false lets
  /// each joint change as fast as its own limits allow (an emergency stop near a joint limit must
  /// not be slowed down to the pace of another joint). \throw std::invalid_argument for a wrong
  /// size or non-finite values; std::runtime_error if Ruckig finds no trajectory (the state is
  /// then unchanged).
  const State & step(const Eigen::VectorXd & target_velocity, bool synchronized = true);

  /// \brief True if every joint is below \p velocity (rad/s) and \p acceleration (rad/s^2).
  bool at_rest(double velocity = 1e-3, double acceleration = 1e-2) const;

  const State & state() const { return state_; }
  double period() const { return period_; }

private:
  struct Impl;  // Ruckig stays out of this header
  std::unique_ptr<Impl> impl_;
  ShapingLimits limits_;
  std::size_t joints_;
  double period_;
  double velocity_scaling_{1.0};
  State state_;
};

}  // namespace fer_moveit

#endif  // FER_MOVEIT__CORE__JOINT_SHAPER_HPP_
