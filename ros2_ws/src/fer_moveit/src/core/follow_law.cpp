#include "fer_moveit/core/follow_law.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace fer_moveit
{

namespace
{

// Scale \p v down to length \p limit if it is longer; limit <= 0 = no cap.
Eigen::Vector3d capped(const Eigen::Vector3d & v, double limit)
{
  if (limit <= 0.0)
  {
    return v;
  }
  const double norm = v.norm();
  return norm > limit ? Eigen::Vector3d(v * (limit / norm)) : v;
}

}  // namespace

Workspace Workspace::from(const std::vector<double> & min, const std::vector<double> & max)
{
  if (min.size() != 3 || max.size() != 3)
  {
    throw std::invalid_argument("workspace min and max need 3 values (x, y, z)");
  }
  Workspace workspace{{min[0], min[1], min[2]}, {max[0], max[1], max[2]}};
  if (!(workspace.min.array() < workspace.max.array()).all())
  {
    throw std::invalid_argument("workspace min must be below max on every axis");
  }
  return workspace;
}

Workspace Workspace::from(
  const std::vector<double> & min, const std::vector<double> & max,
  const std::vector<double> & center, double radius)
{
  Workspace workspace = from(min, max);
  if (center.size() != 3)
  {
    throw std::invalid_argument("workspace reach center needs 3 values (x, y, z)");
  }
  workspace.reach_center = {center[0], center[1], center[2]};
  workspace.reach_radius = radius;
  return workspace;
}

bool Workspace::contains(const Eigen::Vector3d & point) const
{
  return (point.array() >= min.array()).all() && (point.array() <= max.array()).all() &&
         (reach_radius <= 0.0 || (point - reach_center).norm() <= reach_radius);
}

double approach_speed(double distance, const FollowGains & gains)
{
  const double a = gains.approach_acceleration;
  if (a <= 0.0 || gains.gain <= 0.0)
  {
    return gains.gain * distance;
  }
  const double d0 = a / (gains.gain * gains.gain);
  return distance <= d0 ? gains.gain * distance : std::sqrt(2.0 * a * (distance - 0.5 * d0));
}

double stoppable_speed(double distance, double acceleration, double delay)
{
  if (acceleration <= 0.0)
  {
    return std::numeric_limits<double>::infinity();
  }
  if (distance <= 0.0)
  {
    return 0.0;
  }
  const double d = std::max(delay, 0.0);
  return acceleration * (-d + std::sqrt(d * d + 2.0 * distance / acceleration));
}

double feedforward_weight(
  const Eigen::Vector3d & tcp, const Eigen::Vector3d & goal, const Eigen::Vector3d & goal_velocity,
  const FollowGains & gains)
{
  const double speed = goal_velocity.norm();
  if (gains.ahead_band <= 0.0 || speed <= 0.0)
  {
    return 1.0;
  }
  const double lead = (tcp - goal).dot(goal_velocity) / speed;
  const double ahead = std::clamp(1.0 - lead / gains.ahead_band, 0.0, 1.0);
  const double fade =
    gains.ahead_min_speed > 0.0 ? std::min(1.0, speed / gains.ahead_min_speed) : 1.0;
  return 1.0 - fade * (1.0 - ahead);
}

namespace
{

// Cut the component of \p v along the unit vector \p u to at most \p limit (only towards u);
// \p cut is set true if it did.
Eigen::Vector3d limit_along(
  const Eigen::Vector3d & v, const Eigen::Vector3d & u, double limit, bool & cut)
{
  const double along = v.dot(u);
  if (along <= limit)
  {
    return v;
  }
  cut = true;
  return v - (along - limit) * u;
}

}  // namespace

Eigen::Isometry3d follow_goal(
  const Eigen::Isometry3d & target, const Eigen::Matrix3d & target_start,
  const Eigen::Isometry3d & offset, const Eigen::Matrix3d & tcp_start, OrientationMode mode)
{
  Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
  if (mode == OrientationMode::FULL)
  {
    goal.translation() = target.translation() + target.linear() * offset.translation();
    goal.linear() = target.linear() * target_start.transpose() * tcp_start;
  }
  else
  {
    goal.translation() = target.translation() + target_start * offset.translation();
    goal.linear() = tcp_start;
  }
  return goal;
}

Eigen::Matrix<double, 6, 1> follow_twist(
  const Eigen::Isometry3d & tcp, const Eigen::Isometry3d & goal,
  const Eigen::Vector3d & goal_velocity, const FollowGains & gains,
  const Eigen::Vector3d & goal_angular_velocity, bool * braking)
{
  bool cut = false;
  const Eigen::Vector3d offset = goal.translation() - tcp.translation();
  const double distance = offset.norm();
  const Eigen::Vector3d correction =
    distance > 0.0 ? Eigen::Vector3d(offset * (approach_speed(distance, gains) / distance))
                   : Eigen::Vector3d::Zero();
  const double weight =
    feedforward_weight(tcp.translation(), goal.translation(), goal_velocity, gains);
  Eigen::Vector3d linear = weight * goal_velocity + correction;
  if (gains.stop_acceleration > 0.0 && distance > 0.0)
  {
    linear = limit_along(
      linear, offset / distance,
      stoppable_speed(distance, gains.stop_acceleration, gains.stop_delay), cut);
  }

  // Rotation that turns the TCP orientation into the goal orientation, in the base frame.
  const Eigen::AngleAxisd error(goal.rotation() * tcp.rotation().transpose());
  Eigen::Vector3d angular =
    goal_angular_velocity + gains.rotation_gain * error.angle() * error.axis();
  if (gains.stop_rotation_acceleration > 0.0 && error.angle() > 0.0)
  {
    angular = limit_along(
      angular, error.axis(),
      stoppable_speed(error.angle(), gains.stop_rotation_acceleration, gains.stop_delay), cut);
  }
  if (braking)
  {
    *braking = cut;
  }

  Eigen::Matrix<double, 6, 1> twist;
  twist << capped(linear, gains.max_speed), capped(angular, gains.max_rotation_speed);
  return twist;
}

Eigen::VectorXd posture_velocity(
  const Eigen::MatrixXd & jacobian, const Eigen::VectorXd & q, const Eigen::VectorXd & rest,
  double gain, double max_speed)
{
  if (gain == 0.0)
  {
    return Eigen::VectorXd::Zero(q.size());
  }
  const Eigen::MatrixXd pinv = jacobian.completeOrthogonalDecomposition().pseudoInverse();
  const Eigen::MatrixXd null = Eigen::MatrixXd::Identity(q.size(), q.size()) - pinv * jacobian;
  Eigen::VectorXd velocity = -gain * (null * (q - rest));
  const double norm = velocity.norm();
  if (norm > max_speed)
  {
    velocity *= max_speed / norm;
  }
  return velocity;
}

VelocityEstimator::VelocityEstimator(double time_constant) : time_constant_(time_constant) {}

bool VelocityEstimator::update(double t, const Eigen::Vector3d & position)
{
  if (has_sample_ && t <= last_t_)
  {
    return false;
  }
  if (has_sample_)
  {
    const double dt = t - last_t_;
    const Eigen::Vector3d raw = (position - last_position_) / dt;
    const double alpha = dt / (time_constant_ + dt);
    velocity_ += alpha * (raw - velocity_);
  }
  has_sample_ = true;
  last_t_ = t;
  last_position_ = position;
  return true;
}

void VelocityEstimator::reset()
{
  has_sample_ = false;
  velocity_.setZero();
}

AngularVelocityEstimator::AngularVelocityEstimator(double time_constant)
: time_constant_(time_constant)
{
}

bool AngularVelocityEstimator::update(double t, const Eigen::Matrix3d & orientation)
{
  if (has_sample_ && t <= last_t_)
  {
    return false;
  }
  if (has_sample_)
  {
    const double dt = t - last_t_;
    // Rotation from the last sample to this one, in the base frame.
    const Eigen::AngleAxisd turn(orientation * last_orientation_.transpose());
    const Eigen::Vector3d raw = turn.angle() * turn.axis() / dt;
    const double alpha = dt / (time_constant_ + dt);
    velocity_ += alpha * (raw - velocity_);
  }
  has_sample_ = true;
  last_t_ = t;
  last_orientation_ = orientation;
  return true;
}

void AngularVelocityEstimator::reset()
{
  has_sample_ = false;
  velocity_.setZero();
}

void VelocityFade::validate() const
{
  if (!(hold >= 0.0) || !(fade >= 0.0))
  {
    throw std::invalid_argument("velocity fade hold and fade must be >= 0");
  }
}

double VelocityFade::weight(double age) const
{
  if (age <= hold)
  {
    return 1.0;
  }
  if (age >= hold + fade)
  {
    return 0.0;
  }
  return 1.0 - (age - hold) / fade;
}

void StallLimits::validate() const
{
  if (!(window > 0.0) || !(min_speed > 0.0) || !(timeout > 0.0))
  {
    throw std::invalid_argument("stall window, min_speed and timeout must be > 0");
  }
  if (!(min_ratio > 0.0 && min_ratio < 1.0))
  {
    throw std::invalid_argument("stall min_ratio must be in (0, 1)");
  }
}

StallDetector::StallDetector(const StallLimits & limits) : limits_(limits) { limits_.validate(); }

bool StallDetector::update(
  double t, const Eigen::Vector3d & commanded_velocity, const Eigen::Vector3d & tcp)
{
  samples_.push_back({t, commanded_velocity, tcp});
  // Keep one sample at or before t - window, so the displacement spans the whole window.
  while (samples_.size() > 2 && samples_[1].t <= t - limits_.window)
  {
    samples_.pop_front();
  }
  const double span = t - samples_.front().t;
  if (span < limits_.window)
  {
    return false;  // not enough history yet
  }

  // Each command acts until the next cycle; the newest one has not acted yet.
  Eigen::Vector3d commanded = Eigen::Vector3d::Zero();
  for (std::size_t i = 1; i < samples_.size(); ++i)
  {
    commanded += samples_[i - 1].commanded_velocity * (samples_[i].t - samples_[i - 1].t);
  }
  const double commanded_norm = commanded.norm();
  commanded_ = commanded_norm / span;
  measured_ = commanded_norm > 0.0
                ? (tcp - samples_.front().tcp).dot(commanded / commanded_norm) / span
                : 0.0;

  const bool stalled =
    commanded_ >= limits_.min_speed && measured_ < limits_.min_ratio * commanded_;
  if (!stalled)
  {
    stalled_since_.reset();
    return false;
  }
  if (!stalled_since_)
  {
    stalled_since_ = t;
  }
  return t - *stalled_since_ >= limits_.timeout;
}

void StallDetector::reset()
{
  samples_.clear();
  stalled_since_.reset();
  commanded_ = 0.0;
  measured_ = 0.0;
}

}  // namespace fer_moveit
