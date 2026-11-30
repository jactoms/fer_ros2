#include "fer_handover/core/target_provider.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace fer_handover
{

namespace
{

constexpr double EPS = 1e-9;

void require(bool ok, const std::string & what)
{
  if (!ok)
  {
    throw std::invalid_argument("TargetSettings: " + what);
  }
}

}  // namespace

void TargetSettings::validate() const
{
  require(horizon >= 0.0, "horizon must be >= 0");
  require(max_lead >= 0.0, "max_lead must be >= 0");
  require(near >= 0.0 && far > near, "need 0 <= near < far");
  require(blend_rate > 0.0, "blend_rate must be > 0");
  require(retreat_speed > 0.0, "retreat_speed must be > 0");
  require(retreat_hold >= 0.0, "retreat_hold must be >= 0");
  require(leave_horizon >= 0.0, "leave_horizon must be >= 0");
  require(leave_speed >= 0.0, "leave_speed must be >= 0");
  require(
    workspace_min.allFinite() && workspace_max.allFinite() &&
      (workspace_min.array() < workspace_max.array()).all(),
    "workspace_min must be below workspace_max on every axis");
  require(freeze_lead >= 0.0, "freeze_lead must be >= 0");
  require(release_margin >= 0.0, "release_margin must be >= 0");
  require(resume_distance >= 0.0, "resume_distance must be >= 0");
  require(resume_hold >= 0.0, "resume_hold must be >= 0");
  require(resume_rate > 0.0, "resume_rate must be > 0");
  require(offset.allFinite(), "offset must be finite");
}

TargetProvider::TargetProvider(const TargetSettings & settings) : settings_(settings)
{
  settings_.validate();
}

void TargetProvider::reset()
{
  started_ = false;
  mode_ = TargetMode::TRACKING;
  reason_ = StopReason::NONE;
  latched_near_ = false;
  weight_ = 0.0;
  retreat_time_ = leave_time_ = resume_time_ = 0.0;
  glide_ = 0.0;
}

bool TargetProvider::inside(const Eigen::Vector3d & p, double margin) const
{
  return (p.array() >= settings_.workspace_min.array() - margin).all() &&
         (p.array() <= settings_.workspace_max.array() + margin).all();
}

Target TargetProvider::update(
  const HandState & hand, const Eigen::Vector3d & gripper, const Eigen::Vector3d & gripper_velocity)
{
  const TargetSettings & s = settings_;
  const double dt = started_ ? std::max(0.0, hand.t - last_t_) : 0.0;
  last_t_ = hand.t;

  // Goal point (where the gripper should be) and its velocity, as Follow sees them.
  const Eigen::Quaterniond q = hand.orientation.normalized();
  const Eigen::Vector3d arm = q * s.offset;
  const Eigen::Vector3d goal = hand.position + arm;
  const Eigen::Vector3d goal_velocity = hand.velocity + hand.angular_velocity.cross(arm);
  const Eigen::Vector2d horizontal = goal.head<2>();
  const double radial_speed =
    horizontal.norm() > 1e-6 ? goal_velocity.head<2>().dot(horizontal.normalized()) : 0.0;
  const double distance = (goal - gripper).norm();

  // Distance blend with hysteresis; the weight is rate-limited.
  if (distance < s.near)
  {
    latched_near_ = true;
  }
  else if (distance > s.far)
  {
    latched_near_ = false;
  }
  const double wanted =
    latched_near_ ? 0.0 : std::clamp((distance - s.near) / (s.far - s.near), 0.0, 1.0);
  if (!started_)
  {
    weight_ = wanted;
  }
  else
  {
    const double step = s.blend_rate * dt;
    weight_ += std::clamp(wanted - weight_, -step, step);
  }

  // Live target: hand blended with the predicted hand.
  Eigen::Vector3d lead = hand.velocity * s.horizon;
  if (lead.norm() > s.max_lead)
  {
    lead *= s.max_lead / lead.norm();
  }
  const Eigen::Vector3d live_position = hand.position + weight_ * lead;
  // The orientation is never predicted: Follow's FULL takes the target orientation at goal start
  // as its reference, so the prediction's noise (angular velocity noise x horizon, ~1 deg at rest)
  // would stay in the TCP orientation for the whole goal.
  const Eigen::Quaterniond live_orientation = q;

  // Stop and resume rules, on the goal point. Outside the workspace Follow holds the arm itself,
  // so the stop rules apply only inside it.
  const bool in_workspace = inside(goal, 0.0);
  const bool moving_away = in_workspace && radial_speed > s.retreat_speed;
  const Eigen::Vector3d goal_ahead = goal + goal_velocity * s.leave_horizon;
  const bool leaving = in_workspace && !inside(goal_ahead, 0.0) && radial_speed > s.leave_speed;
  retreat_time_ = moving_away ? retreat_time_ + dt : 0.0;
  leave_time_ = leaving ? leave_time_ + dt : 0.0;
  // Resume streak: inside, and not further from the base axis than the closest since the streak
  // began plus resume_distance; else the streak starts again from here.
  const double radius = horizontal.norm();
  if (!in_workspace || resume_time_ <= 0.0 || radius > resume_radius_ + s.resume_distance)
  {
    resume_radius_ = radius;
    resume_time_ = in_workspace ? EPS : 0.0;  // EPS: the streak has begun at this sample
  }
  else
  {
    resume_radius_ = std::min(resume_radius_, radius);
    resume_time_ += dt;
  }

  Eigen::Vector3d position = live_position;
  Eigen::Quaterniond orientation = live_orientation;
  const bool released = mode_ != TargetMode::TRACKING && !inside(goal, s.release_margin);
  if (mode_ == TargetMode::RESUMING && !released)
  {
    glide_ = std::min(1.0, glide_ + s.resume_rate * dt);
    position = frozen_position_ + glide_ * (live_position - frozen_position_);
    orientation = frozen_orientation_.slerp(glide_, live_orientation).normalized();
  }

  const bool retreat = moving_away && retreat_time_ >= s.retreat_hold - EPS;
  const bool leave = leaving && leave_time_ >= s.retreat_hold - EPS;
  if (released)
  {
    // The hand has left the workspace: Follow holds the arm at the last goal inside (the frozen
    // one). Track the live hand again, so a hand that comes back is followed at once and a later
    // Follow goal never aims at a stale frozen pose.
    mode_ = TargetMode::TRACKING;
    reason_ = StopReason::NONE;
  }
  else if (mode_ != TargetMode::STOPPED && started_ && (retreat || leave))
  {
    // Freeze so that the goal point lies about where the arm comes to rest.
    mode_ = TargetMode::STOPPED;
    reason_ = retreat ? StopReason::RETREAT : StopReason::LEAVING;
    frozen_orientation_ = orientation;
    frozen_position_ = gripper + gripper_velocity * s.freeze_lead - frozen_orientation_ * s.offset;
    resume_time_ = 0.0;  // the streak begins after the stop
  }
  else if (mode_ == TargetMode::STOPPED && resume_time_ >= s.resume_hold - EPS)
  {
    mode_ = TargetMode::RESUMING;
    glide_ = 0.0;
  }
  else if (mode_ == TargetMode::RESUMING && glide_ >= 1.0)
  {
    mode_ = TargetMode::TRACKING;
    reason_ = StopReason::NONE;
  }
  if (mode_ == TargetMode::STOPPED || (mode_ == TargetMode::RESUMING && glide_ == 0.0))
  {
    position = frozen_position_;
    orientation = frozen_orientation_;
  }
  started_ = true;

  Target out;
  out.position = position;
  out.orientation = orientation;
  out.mode = mode_;
  out.reason = reason_;
  out.weight = weight_;
  out.distance = distance;
  out.radial_speed = radial_speed;
  return out;
}

}  // namespace fer_handover
