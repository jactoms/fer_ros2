#include "fer_moveit/core/joint_limit_guard.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace fer_moveit
{

JointLimitGuard::JointLimitGuard(
  const Eigen::VectorXd & lower, const Eigen::VectorXd & upper,
  const Eigen::VectorXd & deceleration, const Eigen::VectorXd & jerk, double period)
: lower_(lower), upper_(upper), deceleration_(deceleration), jerk_(jerk), period_(period)
{
  const auto n = lower_.size();
  if (n == 0 || upper_.size() != n || deceleration_.size() != n || jerk_.size() != n)
  {
    throw std::invalid_argument("joint-limit guard: one value per joint in every list");
  }
  if (!(period_ > 0.0) || !std::isfinite(period_))
  {
    throw std::invalid_argument("joint-limit guard: period must be > 0");
  }
  for (Eigen::Index i = 0; i < n; ++i)
  {
    const auto joint = " (joint " + std::to_string(i + 1) + ")";
    if (
      !std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || !std::isfinite(deceleration_[i]) ||
      !std::isfinite(jerk_[i]))
    {
      throw std::invalid_argument("joint-limit guard: non-finite value" + joint);
    }
    if (lower_[i] >= upper_[i])
    {
      throw std::invalid_argument("joint-limit guard: lower bound >= upper bound" + joint);
    }
    if (deceleration_[i] <= 0.0 || jerk_[i] <= 0.0)
    {
      throw std::invalid_argument("joint-limit guard: deceleration and jerk must be > 0" + joint);
    }
  }
}

JointLimitGuard JointLimitGuard::from_limits(
  const std::vector<double> & min_position, const std::vector<double> & max_position,
  const std::vector<double> & margin, const ShapingLimits & limits, double period,
  double deceleration_share)
{
  const auto n = min_position.size();
  limits.validate(n);
  if (max_position.size() != n || (margin.size() != 1 && margin.size() != n))
  {
    throw std::invalid_argument(
      "joint-limit guard: one bound per joint, and one margin per joint or one for all");
  }
  if (!(deceleration_share > 0.0 && deceleration_share <= 1.0))
  {
    throw std::invalid_argument("joint-limit guard: deceleration share must be in (0, 1]");
  }
  Eigen::VectorXd lower(n), upper(n), deceleration(n), jerk(n);
  for (std::size_t i = 0; i < n; ++i)
  {
    const double m = margin.size() == 1 ? margin[0] : margin[i];
    if (!(m >= 0.0))
    {
      throw std::invalid_argument("joint-limit guard: margin must be >= 0");
    }
    lower[i] = min_position[i] + m;
    upper[i] = max_position[i] - m;
    deceleration[i] = deceleration_share * limits.max_acceleration[i];
    jerk[i] = limits.max_jerk[i];
  }
  return JointLimitGuard(lower, upper, deceleration, jerk, period);
}

double JointLimitGuard::stopping_distance(Eigen::Index i, double speed, double acceleration) const
{
  const double d = deceleration_[i];
  const double j = jerk_[i];
  double v = std::max(speed, 0.0);
  double a = std::max(acceleration, -d);  // already braking harder than d: count it as d
  const double t0 = period_;
  // One period before the brake command takes effect; the acceleration may still rise by j t0.
  double distance = v * t0 + 0.5 * a * t0 * t0 + j * t0 * t0 * t0 / 6.0;
  const double v0 = v + a * t0 + 0.5 * j * t0 * t0;
  if (v0 <= 0.0)
  {
    return v * t0;  // turns round within the period: it cannot get further than that
  }
  v = v0;
  a += j * t0;
  // Turn the acceleration from a to -d at jerk j; stop early if the speed reaches 0 on the way.
  const auto travel = [&](double t) { return v * t + 0.5 * a * t * t - j * t * t * t / 6.0; };
  const double t1 = (a + d) / j;
  const double v1 = v + a * t1 - 0.5 * j * t1 * t1;
  if (v1 <= 0.0)
  {
    const double t_stop = (a + std::sqrt(a * a + 2.0 * j * v)) / j;  // v + a t - j t^2 / 2 = 0
    return distance + travel(std::min(t_stop, t1));
  }
  distance += travel(t1);
  v = v1;
  // Constant -d, then the ramp of -d back to 0, which takes d / j and removes d^2 / 2j of speed.
  const double ramp_speed = 0.5 * d * d / j;
  if (v > ramp_speed)
  {
    distance += (v * v - ramp_speed * ramp_speed) / (2.0 * d);
    v = ramp_speed;
  }
  // Ramp (or what is left of it): at most v for d / j.
  return distance + v * d / j;
}

double JointLimitGuard::room(Eigen::Index i, double direction, double position) const
{
  return direction > 0.0 ? upper_[i] - position : position - lower_[i];
}

double JointLimitGuard::allowed_speed(
  Eigen::Index i, double direction, double position, double acceleration) const
{
  const double r = room(i, direction, position);
  // Acceleration along the motion direction.
  const double a = direction > 0.0 ? acceleration : -acceleration;
  if (r <= 0.0 || stopping_distance(i, 0.0, a) >= r)
  {
    return 0.0;
  }
  // stopping_distance() grows with the speed: bisect for the speed whose distance is the room.
  double low = 0.0;
  double high = std::sqrt(2.0 * deceleration_[i] * r) + 1.0;
  while (stopping_distance(i, high, a) < r)
  {
    high *= 2.0;
  }
  for (int k = 0; k < 50; ++k)
  {
    const double mid = 0.5 * (low + high);
    (stopping_distance(i, mid, a) < r ? low : high) = mid;
  }
  return low;
}

JointLimitGuard::Scaling JointLimitGuard::scale(
  const Eigen::VectorXd & position, const Eigen::VectorXd & velocity,
  const Eigen::VectorXd & acceleration, const Eigen::VectorXd & target) const
{
  const auto n = size();
  if (
    position.size() != n || velocity.size() != n || acceleration.size() != n || target.size() != n)
  {
    throw std::invalid_argument("joint-limit guard: one value per joint");
  }
  Scaling result;
  for (Eigen::Index i = 0; i < n; ++i)
  {
    // Already moving towards a bound with a stopping distance longer than the room: brake now.
    if (velocity[i] != 0.0)
    {
      const double a = velocity[i] > 0.0 ? acceleration[i] : -acceleration[i];
      if (stopping_distance(i, std::abs(velocity[i]), a) > room(i, velocity[i], position[i]))
      {
        return {0.0, i};
      }
    }
    if (target[i] == 0.0)
    {
      continue;
    }
    const double allowed = allowed_speed(i, target[i], position[i], acceleration[i]);
    if (std::abs(target[i]) > allowed)
    {
      const double factor = allowed / std::abs(target[i]);
      if (factor < result.factor)
      {
        result = {factor, i};
      }
    }
  }
  return result;
}

}  // namespace fer_moveit
