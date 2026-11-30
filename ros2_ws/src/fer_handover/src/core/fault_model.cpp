#include "fer_handover/core/fault_model.hpp"

#include <cmath>
#include <stdexcept>

#include "fer_handover/core/kalman.hpp"

namespace fer_handover
{

void FaultSettings::validate() const
{
  for (const double v :
       {position_noise, orientation_noise, dropout_rate, dropout_duration, outlier_rate,
        outlier_size, outlier_angle})
  {
    if (!std::isfinite(v) || v < 0.0)
    {
      throw std::invalid_argument("fault settings must be finite and >= 0");
    }
  }
}

FaultInjector::FaultInjector(const FaultSettings & settings) : s_(settings), rng_(settings.seed)
{
  s_.validate();
}

Eigen::Vector3d FaultInjector::random_direction()
{
  Eigen::Vector3d d(normal_(rng_), normal_(rng_), normal_(rng_));
  const double n = d.norm();
  return n > 1e-12 ? Eigen::Vector3d(d / n) : Eigen::Vector3d::UnitX();
}

FaultInjector::Sample FaultInjector::apply(
  double t, const Eigen::Vector3d & p, const Eigen::Quaterniond & q)
{
  ++samples_;
  const double dt = has_last_ ? std::max(t - last_t_, 0.0) : 0.0;
  has_last_ = true;
  last_t_ = t;
  Sample out;
  // A dropout starts with probability rate * dt and hides every sample until it ends.
  if (t >= dropout_until_ && s_.dropout_rate > 0.0 && uniform_(rng_) < s_.dropout_rate * dt)
  {
    dropout_until_ = t + s_.dropout_duration;
  }
  if (t < dropout_until_)
  {
    ++dropped_;
    out.publish = false;
    return out;
  }
  Eigen::Vector3d noise(normal_(rng_), normal_(rng_), normal_(rng_));
  out.position = p + s_.position_noise * noise;
  const Eigen::Vector3d turn(normal_(rng_), normal_(rng_), normal_(rng_));
  out.orientation = (from_rotation_vector(s_.orientation_noise * turn) * q).normalized();
  if (s_.outlier_rate > 0.0 && uniform_(rng_) < s_.outlier_rate * dt)
  {
    ++outliers_;
    out.outlier = true;
    out.position += s_.outlier_size * random_direction();
    out.orientation =
      (from_rotation_vector(s_.outlier_angle * random_direction()) * out.orientation).normalized();
  }
  return out;
}

}  // namespace fer_handover
