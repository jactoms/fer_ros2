#include "fer_handover/core/pose_age.hpp"

#include <algorithm>
#include <stdexcept>

namespace fer_handover
{

double pose_age(double now, double stamp)
{
  return stamp == 0.0 ? 0.0 : std::max(0.0, now - stamp);
}

PoseAgeCheck::PoseAgeCheck(double timeout) : timeout_(timeout)
{
  if (!(timeout >= 0.0))
  {
    throw std::invalid_argument("gripper_timeout must be >= 0 (0 = off)");
  }
}

bool PoseAgeCheck::update(double age)
{
  const bool before = stale_;
  if (enabled())
  {
    stale_ = age > (stale_ ? 0.5 * timeout_ : timeout_);
  }
  changed_ = stale_ != before;
  return stale_;
}

}  // namespace fer_handover
