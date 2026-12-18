#include "fer_handover/core/settled_detector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fer_handover
{

void SettledSettings::validate() const
{
  if (!(max_distance > 0.0) || !(max_motion > 0.0) || !(hold > 0.0) || !offset.allFinite())
  {
    throw std::invalid_argument(
      "SettledSettings: max_distance, max_motion and hold must be > 0, offset finite");
  }
}

SettledDetector::SettledDetector(const SettledSettings & settings) : s_(settings) { s_.validate(); }

void SettledDetector::reset()
{
  window_.clear();
  streak_ = 0.0;
  started_ = false;
  settled_ = false;
}

void SettledDetector::set_offset(const Eigen::Vector3d & offset, bool turns)
{
  SettledSettings s = s_;
  s.offset = offset;
  s.offset_turns = turns;
  s.validate();
  s_ = s;
  reset();
}

Settled SettledDetector::update(
  double t, const Eigen::Vector3d & hand, const Eigen::Quaterniond & hand_orientation,
  const Eigen::Vector3d & gripper)
{
  Settled out;
  const double dt = started_ ? t - last_t_ : 0.0;
  if (started_ && !(dt > 0.0))
  {
    out.settled = settled_;
    out.streak = streak_;
    return out;  // not newer
  }
  started_ = true;
  last_t_ = t;
  window_.emplace_back(t, hand);
  while (window_.size() > 1 && window_[1].first <= t - s_.hold)
  {
    window_.pop_front();  // keep the newest sample at least `hold` old
  }
  double motion = 0.0;
  for (const auto & [ti, pi] : window_)
  {
    motion = std::max(motion, (pi - hand).norm());
  }
  const bool full_window = window_.front().first <= t - s_.hold + 1e-9;
  const Eigen::Vector3d offset =
    s_.offset_turns ? Eigen::Vector3d(hand_orientation.normalized() * s_.offset) : s_.offset;
  const Eigen::Vector3d goal = hand + offset;
  out.distance = (gripper - goal).norm();
  out.motion = motion;
  // The hold and the stillness window cover the same last `hold` seconds.
  const bool ok = out.distance <= s_.max_distance && motion <= s_.max_motion;
  streak_ = ok ? streak_ + dt : 0.0;
  const bool now = ok && full_window && streak_ >= s_.hold - 1e-9;
  out.rising = now && !settled_;
  settled_ = now;
  out.settled = now;
  out.streak = streak_;
  return out;
}

ReleaseLatch::ReleaseLatch(double rearm_distance) : rearm_distance_(rearm_distance)
{
  if (!(rearm_distance >= 0.0))
  {
    throw std::invalid_argument("ReleaseLatch: rearm_distance must be >= 0");
  }
}

bool ReleaseLatch::update(const Settled & settled)
{
  if (!armed_ && rearm_distance_ > 0.0 && settled.distance > rearm_distance_)
  {
    armed_ = true;
  }
  if (armed_ && settled.rising)
  {
    armed_ = false;
    return true;
  }
  return false;
}

}  // namespace fer_handover
