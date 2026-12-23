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
constexpr double WALL_MARGIN = 0.005;  // m, a frozen goal point stays this far inside the workspace

constexpr double EXIT_HOLD = 0.10;  // s, a LEFT stop's target is sent at least this long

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
  require(workspace_reach_center.allFinite(), "workspace_reach_center must be finite");
  require(freeze_lead >= 0.0, "freeze_lead must be >= 0");
  require(exit_stop_distance >= 0.0, "exit_stop_distance must be >= 0");
  require(release_margin >= 0.0, "release_margin must be >= 0");
  require(resume_distance >= 0.0, "resume_distance must be >= 0");
  require(resume_hold >= 0.0, "resume_hold must be >= 0");
  require(resume_rate > 0.0, "resume_rate must be > 0");
  require(offset.allFinite(), "offset must be finite");
  require(delay >= 0.0, "delay must be >= 0");
  require(reach_speed > 0.0, "reach_speed must be > 0");
  require(horizon_max >= 0.0, "horizon_max must be >= 0");
  require(cv_horizon_max >= 0.0, "cv_horizon_max must be >= 0");
  require(
    gate_speed_low >= 0.0 && gate_speed_high >= gate_speed_low,
    "need 0 <= gate_speed_low <= gate_speed_high");
  require(gate_uncertainty >= 0.0, "gate_uncertainty must be >= 0");
  require(standoff >= 0.0, "standoff must be >= 0");
  require(
    target_max_speed >= 0.0 && target_max_acceleration >= 0.0,
    "target_max_speed and target_max_acceleration must be >= 0");
  require(
    std::hypot(person_direction.x(), person_direction.y()) > 1e-6,
    "person_direction needs a horizontal component");
}

TargetProvider::TargetProvider(const TargetSettings & settings) : settings_(settings)
{
  settings_.validate();
  settings_.person_direction.z() = 0.0;
  settings_.person_direction.normalize();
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
  pull_held_ = false;
  sent_inside_ = false;
  exit_hold_ = 0.0;
  smooth_offset_.setZero();
  smooth_speed_ = 0.0;
  smooth_started_ = false;
}

void TargetProvider::skip(double t)
{
  if (started_ && t > last_t_)
  {
    last_t_ = t;
  }
}

void TargetProvider::set_offset(const Eigen::Vector3d & offset, bool turns)
{
  TargetSettings s = settings_;
  s.offset = offset;
  s.offset_turns = turns;
  s.validate();
  settings_ = s;
  reset();
}

Eigen::Vector3d TargetProvider::goal_offset(const Eigen::Quaterniond & orientation) const
{
  return settings_.offset_turns ? Eigen::Vector3d(orientation * settings_.offset)
                                : settings_.offset;
}

bool TargetProvider::inside(const Eigen::Vector3d & p, double margin) const
{
  return (p.array() >= settings_.workspace_min.array() - margin).all() &&
         (p.array() <= settings_.workspace_max.array() + margin).all() &&
         (settings_.workspace_reach_radius <= 0.0 ||
          (p - settings_.workspace_reach_center).norm() <=
            settings_.workspace_reach_radius + margin);
}

Eigen::Vector3d TargetProvider::into_workspace(Eigen::Vector3d p) const
{
  const TargetSettings & s = settings_;
  const Eigen::Array3d half = 0.5 * (s.workspace_max - s.workspace_min).array();
  const Eigen::Array3d margin = half.min(WALL_MARGIN);
  const Eigen::Array3d low = s.workspace_min.array() + margin;
  const Eigen::Array3d high = s.workspace_max.array() - margin;
  const double radius =
    std::max(0.5 * s.workspace_reach_radius, s.workspace_reach_radius - WALL_MARGIN);
  // Box and reach sphere in turn, both convex: this ends in a point inside both. Without a reach
  // limit the first pass is the nearest point of the box.
  for (int k = 0; k < 100; ++k)
  {
    p = p.array().max(low).min(high).matrix();
    const Eigen::Vector3d reach = p - s.workspace_reach_center;
    if (s.workspace_reach_radius <= 0.0 || reach.norm() <= radius + EPS)
    {
      break;
    }
    p = s.workspace_reach_center + reach * (radius / reach.norm());
  }
  return p;
}

Target TargetProvider::update(
  const HandState & hand, const Eigen::Vector3d & gripper, const Eigen::Vector3d & gripper_velocity)
{
  const TargetSettings & s = settings_;
  const double dt = started_ ? std::max(0.0, hand.t - last_t_) : 0.0;
  last_t_ = hand.t;

  // Goal point (where the gripper should be) and its velocity, as Follow sees them.
  const Eigen::Quaterniond q = hand.orientation.normalized();
  const Eigen::Vector3d arm = goal_offset(q);
  const Eigen::Vector3d goal = hand.position + arm;
  Eigen::Vector3d goal_velocity = hand.velocity;
  if (s.offset_turns)
  {
    goal_velocity += hand.angular_velocity.cross(arm);
  }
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

  // Live target: hand + weight x lead. v1: lead = v x horizon. v2 (optional): a gated
  // constant-velocity lead over the time to reach.
  double gate = 1.0;
  if (s.gate_speed_high > s.gate_speed_low)
  {
    const double x = std::clamp(
      (hand.velocity.norm() - s.gate_speed_low) / (s.gate_speed_high - s.gate_speed_low), 0.0, 1.0);
    gate *= x * x * (3.0 - 2.0 * x);
  }
  double used_gate = gate;
  const auto lead_at = [&](double tau) -> Eigen::Vector3d
  {
    const Eigen::Vector3d cv = hand.velocity * std::min(tau, s.cv_horizon_max);
    double g = gate;
    if (s.gate_uncertainty > 0.0)
    {
      const double noise = s.gate_uncertainty * tau * tau * hand.velocity_covariance.trace();
      const double signal = cv.squaredNorm();
      g *= signal + noise > 0.0 ? signal / (signal + noise) : 0.0;
    }
    used_gate = g;
    return g * cv;
  };
  double tau = s.horizon;
  if (s.reach_horizon)
  {
    tau = s.delay;
    for (int k = 0; k < 3; ++k)
    {
      const Eigen::Vector3d predicted_goal = hand.position + lead_at(tau) + arm;
      tau = std::min(s.horizon_max, s.delay + (predicted_goal - gripper).norm() / s.reach_speed);
    }
  }
  const Eigen::Vector3d lead = lead_at(tau);
  double scale = 1.0;  // standoff and cap
  if (s.standoff > 0.0 && lead.norm() > 0.0)
  {
    scale = std::max(0.0, lead.norm() - s.standoff) / lead.norm();
  }
  if (scale * lead.norm() > s.max_lead)
  {
    scale = s.max_lead / lead.norm();
  }
  // Decision D's distance blend weights the lead.
  const Eigen::Vector3d step = scale * weight_ * lead;
  Eigen::Vector3d live_position = hand.position + step;
  if (s.target_max_speed > 0.0 && s.target_max_acceleration > 0.0)
  {
    if (smooth_started_ && dt > 0.0)
    {
      // The hand's own motion (its velocity x dt) passes through; any other change of the live
      // target (lead changes, a jump of the estimate) becomes an offset that decays with bounded
      // speed and acceleration.
      const Eigen::Vector3d explained = 0.5 * (hand.velocity + last_velocity_) * dt;
      smooth_offset_ -= (live_position - last_live_) - explained;
      const double off = smooth_offset_.norm();
      // Discrete braking curve: from this speed the offset can be removed decelerating at exactly
      // the limit, step by step (the continuous sqrt(2 a d) would brake harder in the last step).
      const double adt = s.target_max_acceleration * dt;
      const double brake = adt * (std::sqrt(0.25 + 2.0 * off / (adt * dt)) - 0.5);
      smooth_speed_ = std::min({s.target_max_speed, brake, smooth_speed_ + adt});
      if (off > 0.0)
      {
        smooth_offset_ *= std::max(0.0, off - smooth_speed_ * dt) / off;
      }
    }
    last_live_ = live_position;
    last_velocity_ = hand.velocity;
    smooth_started_ = true;
    live_position += smooth_offset_;
  }
  // The orientation is never predicted: Follow's FULL takes the target orientation at goal start
  // as its reference, so the prediction's noise (angular velocity noise x horizon, ~1 deg at rest)
  // would stay in the TCP orientation for the whole goal.
  const Eigen::Quaterniond live_orientation = q;

  // Stop and resume rules, on the goal point. Outside the workspace Follow holds the arm itself,
  // so the stop rules apply only inside it.
  const bool in_workspace = inside(goal, 0.0);
  // "Away from the robot" by the retreat reference: a scalar awayness and its rate.
  double away = horizontal.norm(), away_speed = radial_speed;
  if (s.retreat_reference == RetreatReference::PERSON)
  {
    away = goal.dot(s.person_direction);
    away_speed = goal_velocity.dot(s.person_direction);
  }
  const bool moving_away = in_workspace && away_speed > s.retreat_speed;
  const Eigen::Vector3d goal_ahead = goal + goal_velocity * s.leave_horizon;
  // Leaving: predicted outside the box while moving away by the same reference (v1: radially). A
  // speed out of the box alone would stop reaches and crossings that end near a wall (the
  // constant-velocity extrapolation runs past a slowing hand); a sideways exit is held by Follow.
  const bool leaving = in_workspace && !inside(goal_ahead, 0.0) && away_speed > s.leave_speed;
  retreat_time_ = moving_away ? retreat_time_ + dt : 0.0;
  leave_time_ = leaving ? leave_time_ + dt : 0.0;
  // hold_while_pulling_away: from the streak's first sample, where the target was then.
  if (s.hold_while_pulling_away && (moving_away || leaving) && mode_ == TargetMode::TRACKING)
  {
    if (!pull_held_)
    {
      pull_held_ = true;
      pull_position_ = live_position;
      pull_orientation_ = live_orientation;
    }
  }
  else
  {
    pull_held_ = false;
  }
  // Resume streak: inside, and not further from the base axis than the closest since the streak
  // began plus resume_distance; else the streak starts again from here.
  const double radius = away;  // awayness by the retreat reference (v1: distance to the base axis)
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
  // Outside without a stop before it: Follow would go on to the last goal point it saw inside. If
  // that is far from the gripper, stop here first; the frozen point is kept until Follow has it.
  const bool outside = !inside(goal, s.release_margin);
  const bool left = s.exit_stop_distance > 0.0 && outside && sent_inside_ &&
                    mode_ != TargetMode::STOPPED &&
                    (last_inside_ - gripper).norm() > s.exit_stop_distance;
  exit_hold_ = std::max(0.0, exit_hold_ - dt);
  const bool released = mode_ != TargetMode::TRACKING && outside && !left && exit_hold_ <= EPS;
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
  else if (mode_ != TargetMode::STOPPED && started_ && (retreat || leave || left))
  {
    // Freeze so that the goal point lies about where the arm comes to rest, but inside the
    // workspace: Follow ignores a goal outside it and would go on to the last one inside, which is
    // the retreating hand's.
    mode_ = TargetMode::STOPPED;
    reason_ = retreat ? StopReason::RETREAT : StopReason::LEAVING;
    if (left)
    {
      reason_ = StopReason::LEFT;
    }
    exit_hold_ = left ? EXIT_HOLD : 0.0;
    frozen_orientation_ = orientation;
    frozen_position_ =
      into_workspace(gripper + gripper_velocity * s.freeze_lead) - goal_offset(frozen_orientation_);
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
  else if (mode_ == TargetMode::TRACKING && pull_held_)
  {
    position = pull_position_;
    orientation = pull_orientation_;
  }
  started_ = true;

  // What Follow holds once the goal point is outside: the last one sent inside.
  const Eigen::Vector3d sent = position + goal_offset(orientation);
  if (inside(sent, 0.0))
  {
    last_inside_ = sent;
    sent_inside_ = sent_inside_ || in_workspace;
  }
  if (outside && mode_ == TargetMode::TRACKING)
  {
    sent_inside_ = false;  // handled: Follow holds near the gripper; armed again inside
  }

  Target out;
  out.position = position;
  out.orientation = orientation;
  out.mode = mode_;
  out.reason = reason_;
  out.pulling_away = moving_away || leaving;
  out.weight = weight_;
  out.distance = distance;
  out.radial_speed = radial_speed;
  out.horizon = tau;
  out.gate = used_gate;
  out.lead = step.norm();
  out.away_speed = away_speed;
  return out;
}

bool measurement_fresh(double estimate_t, std::optional<double> measurement_t, double timeout)
{
  return measurement_t.has_value() && estimate_t - *measurement_t <= timeout;
}

}  // namespace fer_handover
