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
  require(workspace_reach_center.allFinite(), "workspace_reach_center must be finite");
  require(freeze_lead >= 0.0, "freeze_lead must be >= 0");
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
  require(clip_margin >= 0.0, "clip_margin must be >= 0");
  require(
    target_max_speed >= 0.0 && target_max_acceleration >= 0.0,
    "target_max_speed and target_max_acceleration must be >= 0");
  reach.validate();
  require(
    std::hypot(person_direction.x(), person_direction.y()) > 1e-6,
    "person_direction needs a horizontal component");
}

TargetProvider::TargetProvider(const TargetSettings & settings)
: settings_(settings), reach_(settings.reach)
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
  reach_.reset();
  have_body_ = reach_was_active_ = false;
  smooth_offset_.setZero();
  smooth_speed_ = 0.0;
  smooth_started_ = false;
}

bool TargetProvider::inside(const Eigen::Vector3d & p, double margin) const
{
  return (p.array() >= settings_.workspace_min.array() - margin).all() &&
         (p.array() <= settings_.workspace_max.array() + margin).all() &&
         (settings_.workspace_reach_radius <= 0.0 ||
          (p - settings_.workspace_reach_center).norm() <=
            settings_.workspace_reach_radius + margin);
}

double TargetProvider::inside_factor(
  const Eigen::Vector3d & from, const Eigen::Vector3d & step, double margin) const
{
  double f = 1.0;
  for (int i = 0; i < 3; ++i)
  {
    const double lo = settings_.workspace_min[i] + margin;
    const double hi = settings_.workspace_max[i] - margin;
    if (step[i] > 1e-12)
    {
      f = std::min(f, (hi - from[i]) / step[i]);
    }
    else if (step[i] < -1e-12)
    {
      f = std::min(f, (lo - from[i]) / step[i]);
    }
  }
  return std::clamp(f, 0.0, 1.0);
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

  // Live target: hand + weight x lead. v1: lead = v x horizon. v2 (optional): gated
  // constant-velocity lead over the time to reach, blended with the predicted end of the reach.
  ReachPrediction reach;
  if (s.reach_prediction || s.retreat_reference == RetreatReference::REACH_START)
  {
    reach = reach_.update(hand.t, hand.position);
    if (reach_.active() && !reach_was_active_)
    {
      // A reach that starts outside the workspace starts at the body: the retreat reference.
      const Eigen::Vector3d onset_goal = reach_.onset_position() + arm;
      if (!inside(onset_goal, 0.0) && std::hypot(onset_goal.x(), onset_goal.y()) > 1e-3)
      {
        body_goal_ = onset_goal;
        have_body_ = true;
      }
    }
    reach_was_active_ = reach_.active();
    if (!s.reach_prediction)
    {
      reach = ReachPrediction();  // tracked for the reference only, not predicted
    }
  }
  const double confidence = reach.valid ? reach.confidence : 0.0;
  double gate = 1.0;
  if (s.gate_speed_high > s.gate_speed_low)
  {
    const double x = std::clamp(
      (hand.velocity.norm() - s.gate_speed_low) / (s.gate_speed_high - s.gate_speed_low), 0.0, 1.0);
    gate *= x * x * (3.0 - 2.0 * x);
  }
  if (s.use_still_probability && std::isfinite(hand.still_probability))
  {
    gate *= std::clamp(1.0 - hand.still_probability, 0.0, 1.0);
  }
  double used_gate = gate;
  Eigen::Vector3d cv_part = Eigen::Vector3d::Zero(), end_part = Eigen::Vector3d::Zero();
  const auto lead_at = [&](double tau) -> Eigen::Vector3d
  {
    Eigen::Vector3d cv = hand.velocity * std::min(tau, s.cv_horizon_max);
    if (reach.valid && hand.velocity.norm() > 1e-6)
    {
      // Never past the predicted end: cap the lead's component along the motion at the distance
      // left to the predicted end (0 once the hand is there).
      const Eigen::Vector3d dir = hand.velocity.normalized();
      const double left = std::max(0.0, (reach.endpoint - hand.position).dot(dir));
      const double along = cv.dot(dir);
      if (along > left)
      {
        cv -= (along - left) * dir;
      }
    }
    double g = gate;
    if (s.gate_uncertainty > 0.0)
    {
      const double noise = s.gate_uncertainty * tau * tau * hand.velocity_covariance.trace();
      const double signal = cv.squaredNorm();
      g *= signal + noise > 0.0 ? signal / (signal + noise) : 0.0;
    }
    used_gate = g;
    cv_part = (1.0 - confidence) * g * cv;
    end_part = confidence * (reach.endpoint - hand.position);
    return cv_part + end_part;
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
  double scale = 1.0;  // standoff and cap, applied to both parts alike
  if (s.standoff > 0.0 && lead.norm() > 0.0)
  {
    scale = std::max(0.0, lead.norm() - s.standoff) / lead.norm();
  }
  if (scale * lead.norm() > s.max_lead)
  {
    scale = s.max_lead / lead.norm();
  }
  // Decision D's distance blend weights the lead; with reach_prediction_near the predicted end
  // stays in also near the hand (it caps itself at the predicted stop, so it cannot overshoot).
  Eigen::Vector3d step =
    scale * (weight_ * cv_part + (s.reach_prediction_near ? 1.0 : weight_) * end_part);
  if (s.clip_to_workspace && inside(goal, -s.clip_margin))
  {
    step *= inside_factor(goal, step, s.clip_margin);
  }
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
  if (s.retreat_reference == RetreatReference::REACH_START && have_body_)
  {
    // The person's direction from the robot, estimated from where the reach from outside began.
    // (Not the distance to that point: a hand crossing in front of it first moves towards it.)
    const Eigen::Vector3d dir = Eigen::Vector3d(body_goal_.x(), body_goal_.y(), 0.0).normalized();
    away = goal.dot(dir);
    away_speed = goal_velocity.dot(dir);
  }
  else if (s.retreat_reference == RetreatReference::PERSON)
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
  out.horizon = tau;
  out.gate = used_gate;
  out.reach_confidence = confidence;
  out.reach_progress = reach.progress;
  out.lead = step.norm();
  out.away_speed = away_speed;
  return out;
}

bool measurement_fresh(double estimate_t, std::optional<double> measurement_t, double timeout)
{
  return measurement_t.has_value() && estimate_t - *measurement_t <= timeout;
}

}  // namespace fer_handover
