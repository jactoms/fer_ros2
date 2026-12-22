#include "fer_moveit/motion_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "fer_interfaces/msg/joint_configuration.hpp"
#include "fer_interfaces/msg/outcome.hpp"
#include "fer_moveit/core/checks.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fer_moveit
{

using fer_interfaces::msg::JointConfiguration;
using fer_interfaces::msg::Outcome;
using fer_interfaces::msg::PoseTarget;
using fer_interfaces::msg::WorldObject;

namespace
{

constexpr char BASE_FRAME[] = "base";
constexpr char TCP_FRAME[] = "fer_hand_tcp";

Outcome make_outcome(uint8_t code, const std::string & message)
{
  Outcome outcome;
  outcome.code = code;
  outcome.message = message;
  return outcome;
}

void check_ids(const std::vector<WorldObject> & objects, const std::vector<std::string> & ids)
{
  for (const auto & id : ids)
  {
    const bool known = std::any_of(
      objects.begin(), objects.end(), [&id](const WorldObject & o) { return o.id == id; });
    if (!known)
    {
      throw MotionError(Outcome::NOT_FOUND, "unknown object '" + id + "' in may_touch");
    }
  }
}

Eigen::Isometry3d to_eigen(const geometry_msgs::msg::Transform & t)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
  pose.linear() = Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z)
                    .normalized()
                    .toRotationMatrix();
  return pose;
}

}  // namespace

template <typename ActionT>
typename rclcpp_action::Server<ActionT>::SharedPtr MotionServer::create_action(
  const std::string & name)
{
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
  return rclcpp_action::create_server<ActionT>(
    node_, name,
    [this](
      const rclcpp_action::GoalUUID & /*goal_id*/,
      std::shared_ptr<const typename ActionT::Goal> /*goal*/)
    {
      return ready_ ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                    : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<GoalHandle> /*goal_handle*/)
    { return rclcpp_action::CancelResponse::ACCEPT; },
    [this](const std::shared_ptr<GoalHandle> goal_handle)
    {
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        active_goal_ = goal_handle->get_goal_id();
      }
      std::thread(
        [this, goal_handle]
        {
          if constexpr (std::is_same_v<ActionT, Follow>)
          {
            execute_follow(goal_handle);
          }
          else
          {
            execute<ActionT>(goal_handle);
          }
        })
        .detach();
    },
    rcl_action_server_get_default_options(), group_);
}

template <typename ActionT>
void MotionServer::execute(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle)
{
  std::lock_guard<std::mutex> motion(motion_mutex_);
  const auto goal = goal_handle->get_goal();
  const auto goal_id = goal_handle->get_goal_id();
  auto result = std::make_shared<typename ActionT::Result>();
  auto feedback = std::make_shared<typename ActionT::Feedback>();
  const std::function<bool()> interrupted = [this, goal_handle, goal_id]
  { return goal_handle->is_canceling() || !is_active(goal_id); };
  bool moving = false;
  try
  {
    if (interrupted())
    {
      throw Interrupted();
    }
    const MotionTarget target = target_of(*goal);
    check_robot_mode();
    feedback->phase = ActionT::Feedback::PLANNING;
    goal_handle->publish_feedback(feedback);

    const auto objects = world_model_.snapshot();
    check_ids(objects, target.may_touch);
    move_group_.sync_scene(objects);
    // One sample of the start state for the whole request: the held-contact allowance and
    // move_group's start-state check must see the same state (a held object resting on a
    // surface touches it by micrometres or not, depending on when the state is read).
    const auto trajectory =
      move_group_.plan(target, goal->speed_scaling, current_joints(), interrupted);

    feedback->phase = ActionT::Feedback::EXECUTING;
    moving = true;
    move_group_.execute(
      trajectory, interrupted,
      [&feedback, &goal_handle](double progress)
      {
        feedback->progress = static_cast<float>(progress);
        goal_handle->publish_feedback(feedback);
      });
    result->outcome = make_outcome(Outcome::OK, "");
  }
  catch (const Interrupted &)
  {
    const std::string reason =
      goal_handle->is_canceling() ? "cancelled by the client" : "replaced by a newer goal";
    if (moving && !wait_for_rest())
    {
      result->outcome =
        make_outcome(Outcome::EXECUTION_FAILED, reason + ", but the arm did not come to rest");
    }
    else
    {
      result->outcome = make_outcome(Outcome::CANCELLED, reason);
    }
  }
  catch (const MotionError & e)
  {
    result->outcome = make_outcome(e.code(), e.what());
    if (moving && e.code() == Outcome::EXECUTION_FAILED && robot_mode_)
    {
      if (const auto error = robot_mode_->error())
      {
        result->outcome = make_outcome(Outcome::ROBOT_ERROR, *error);
      }
    }
  }
  catch (const std::exception & e)
  {
    result->outcome = make_outcome(Outcome::EXECUTION_FAILED, e.what());
  }
  finish<ActionT>(goal_handle, result);
}

template <typename ActionT>
void MotionServer::finish(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
  const std::shared_ptr<typename ActionT::Result> & result)
{
  if (result->outcome.code == Outcome::OK)
  {
    goal_handle->succeed(result);
  }
  else if (result->outcome.code == Outcome::CANCELLED && goal_handle->is_canceling())
  {
    goal_handle->canceled(result);
  }
  else
  {
    goal_handle->abort(result);
  }
  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (active_goal_ == goal_handle->get_goal_id())
  {
    active_goal_.reset();
  }
}

void MotionServer::execute_follow(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<Follow>> & goal_handle)
{
  std::lock_guard<std::mutex> motion(motion_mutex_);
  const auto goal = goal_handle->get_goal();
  const auto goal_id = goal_handle->get_goal_id();
  auto result = std::make_shared<Follow::Result>();
  auto feedback = std::make_shared<Follow::Feedback>();
  const std::function<bool()> interrupted = [this, goal_handle, goal_id]
  { return goal_handle->is_canceling() || !is_active(goal_id); };
  CartesianStreamer * moving = nullptr;  // set once the arm is commanded
  const auto stop = [this, &moving, &result](uint8_t code, const std::string & message)
  {
    if (moving && !halt(*moving))
    {
      result->outcome =
        make_outcome(Outcome::EXECUTION_FAILED, message + ", but the arm did not come to rest");
      return;
    }
    result->outcome = make_outcome(code, message);
  };
  try
  {
    if (interrupted())
    {
      throw Interrupted();
    }
    check_speed(goal->speed_scaling);
    if (goal->target_topic.empty())
    {
      throw MotionError(Outcome::INVALID_GOAL, "target_topic is empty");
    }
    if (!(goal->target_timeout > 0.0))
    {
      throw MotionError(Outcome::INVALID_GOAL, "target_timeout must be > 0");
    }
    if (
      goal->orientation_mode != Follow::Goal::ORIENTATION_HOLD &&
      goal->orientation_mode != Follow::Goal::ORIENTATION_FULL)
    {
      throw MotionError(
        Outcome::INVALID_GOAL, "orientation_mode must be HOLD (0) or FULL (1), got " +
                                 std::to_string(goal->orientation_mode));
    }
    check_robot_mode();
    auto & stream = streamer();
    follow(
      *goal, stream, interrupted, [&moving, &stream] { moving = &stream; },
      [&feedback, &goal_handle](float distance, uint8_t status)
      {
        feedback->distance = distance;
        feedback->status = status;
        goal_handle->publish_feedback(feedback);
      });
  }
  catch (const Interrupted &)
  {
    stop(
      Outcome::CANCELLED,
      goal_handle->is_canceling() ? "cancelled by the client" : "replaced by a newer goal");
  }
  catch (const MotionError & e)
  {
    auto code = e.code();
    std::string message = e.what();
    if (code == Outcome::EXECUTION_FAILED && robot_mode_)
    {
      if (const auto error = robot_mode_->error())
      {
        code = Outcome::ROBOT_ERROR;
        message = *error;
      }
    }
    stop(code, message);
  }
  catch (const std::exception & e)
  {
    stop(Outcome::EXECUTION_FAILED, e.what());
  }
  finish<Follow>(goal_handle, result);
}

void MotionServer::follow(
  const Follow::Goal & goal, CartesianStreamer & streamer,
  const std::function<bool()> & interrupted, const std::function<void()> & on_started,
  const std::function<void(float, uint8_t)> & on_feedback)
{
  // speed_scaling is a fraction of the joints' velocity limits (the streamer's shaping), not of
  // a TCP speed: the optional caps follow_max_speed / follow_max_rotation_speed stay as they are.
  FollowGains gains = follow_gains_;
  if (gains.approach_acceleration < 0.0)
  {
    gains.approach_acceleration = streamer.approach_acceleration();  // the profile's
  }
  if (gains.stop_acceleration < 0.0)
  {
    gains.stop_acceleration = streamer.stop_acceleration();  // the profile's
  }
  if (gains.stop_rotation_acceleration < 0.0)
  {
    gains.stop_rotation_acceleration = streamer.stop_rotation_acceleration();
  }
  const Eigen::Vector3d offset_vector(goal.offset.x, goal.offset.y, goal.offset.z);
  Eigen::Isometry3d offset = Eigen::Isometry3d::Identity();
  offset.translation() = offset_vector;

  // The target: the newest nav_msgs/Odometry on target_topic (subscribed for this goal only).
  struct Latest
  {
    std::mutex mutex;
    nav_msgs::msg::Odometry::ConstSharedPtr message;
  };
  const auto latest = std::make_shared<Latest>();
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group_;
  const auto subscription = node_->create_subscription<nav_msgs::msg::Odometry>(
    goal.target_topic, rclcpp::QoS(10),
    [latest](nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
      std::lock_guard<std::mutex> lock(latest->mutex);
      latest->message = msg;
    },
    sub_options);
  const auto newest = [&latest]
  {
    std::lock_guard<std::mutex> lock(latest->mutex);
    return latest->message;
  };
  // Pose in base, velocity and angular velocity in base (the twist comes in child_frame_id).
  struct TargetSample
  {
    double stamp{0.0};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
  };
  const auto in_base = [this, &goal](const nav_msgs::msg::Odometry & msg)
  {
    TargetSample sample;
    sample.stamp = rclcpp::Time(msg.header.stamp).seconds();
    const auto & p = msg.pose.pose.position;
    const auto & o = msg.pose.pose.orientation;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    pose.linear() = Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized().toRotationMatrix();
    if (!msg.header.frame_id.empty() && msg.header.frame_id != BASE_FRAME)
    {
      try
      {
        pose =
          to_eigen(tf_buffer_->lookupTransform(BASE_FRAME, msg.header.frame_id, tf2::TimePointZero)
                     .transform) *
          pose;
      }
      catch (const tf2::TransformException & e)
      {
        throw MotionError(
          Outcome::NOT_FOUND, "target on '" + goal.target_topic + "': no TF base -> " +
                                msg.header.frame_id + ": " + e.what());
      }
    }
    sample.pose = pose;
    const auto & v = msg.twist.twist.linear;
    const auto & w = msg.twist.twist.angular;
    sample.velocity = pose.linear() * Eigen::Vector3d(v.x, v.y, v.z);
    sample.angular_velocity = pose.linear() * Eigen::Vector3d(w.x, w.y, w.z);
    return sample;
  };

  // Wait for the first target message, at most target_timeout.
  const auto wait_until =
    std::chrono::steady_clock::now() + std::chrono::duration<double>(goal.target_timeout);
  nav_msgs::msg::Odometry::ConstSharedPtr message = newest();
  while (!message)
  {
    if (interrupted())
    {
      throw Interrupted();
    }
    if (std::chrono::steady_clock::now() > wait_until)
    {
      throw MotionError(
        Outcome::NOT_FOUND, "no target on '" + goal.target_topic + "' within " +
                              std::to_string(goal.target_timeout) + " s");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    message = newest();
  }
  TargetSample target = in_base(*message);
  // HOLD keeps the TCP orientation of now and the offset in the target frame of now; FULL turns
  // both as the target turns from now (follow_goal()).
  const bool full = goal.orientation_mode == Follow::Goal::ORIENTATION_FULL;
  const OrientationMode mode = full ? OrientationMode::FULL : OrientationMode::HOLD;
  const Eigen::Matrix3d target_start = target.pose.linear();
  // The TCP pose (TF or joint states) must be recent (PoseFreshness), also the one the goal
  // starts from.
  const FreshnessLimits & fresh_limits = follow_tcp_freshness_;
  const std::string tcp_source = tcp_source_text();
  const char * const tcp_hint = tcp_kinematics_ ? "is joint_state_broadcaster publishing it"
                                                : "is robot_state_publisher running";
  const auto tcp_lost = [&fresh_limits, &tcp_source, tcp_hint](double age)
  {
    char text[320];
    std::snprintf(
      text, sizeof(text),
      "TCP pose (%s) older than %.2f s for %.1f s (now %.2f s old): %s, and on the same clock as "
      "the motion server?",
      tcp_source.c_str(), fresh_limits.timeout, fresh_limits.lost, age, tcp_hint);
    return MotionError(Outcome::EXECUTION_FAILED, text);
  };
  double tcp_stamp = 0.0;
  Eigen::Isometry3d start = tcp_pose(&tcp_stamp);
  const auto fresh_until =
    std::chrono::steady_clock::now() + std::chrono::duration<double>(fresh_limits.lost);
  while (fresh_limits.timeout > 0.0 &&
         pose_age(node_->now().seconds(), tcp_stamp) > fresh_limits.timeout)
  {
    if (interrupted())
    {
      throw Interrupted();
    }
    if (std::chrono::steady_clock::now() > fresh_until)
    {
      throw tcp_lost(pose_age(node_->now().seconds(), tcp_stamp));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    start = tcp_pose(&tcp_stamp);
  }
  if (tcp_kinematics_)
  {
    // Check the kinematics against TF once per goal: at rest both agree up to the TF pose's age;
    // a lasting offset means another robot model or TCP than robot_state_publisher's.
    try
    {
      const Eigen::Isometry3d from_tf = lookup(TCP_FRAME);
      const double offset = (from_tf.translation() - start.translation()).norm();
      const double angle = Eigen::AngleAxisd(from_tf.linear().transpose() * start.linear()).angle();
      if (offset > 0.005 || angle > 0.0175)
      {
        RCLCPP_WARN(
          node_->get_logger(),
          "follow: the TCP pose from the joint states is %.1f mm and %.2f deg from TF's (arm "
          "moving, or another robot model or TCP?)",
          1000.0 * offset, angle * 180.0 / M_PI);
      }
      else
      {
        RCLCPP_INFO(
          node_->get_logger(), "follow: TCP pose from the joint states within %.1f mm of TF's",
          1000.0 * offset);
      }
    }
    catch (const MotionError &)
    {
      RCLCPP_INFO(node_->get_logger(), "follow: no TF base -> %s to check the TCP pose", TCP_FRAME);
    }
  }
  const Eigen::Matrix3d tcp_start = start.linear();

  streamer.start(goal.speed_scaling);
  RCLCPP_INFO(
    node_->get_logger(),
    "follow: '%s', orientation %s, speed_scaling %.2f (of the joint velocity limits), approach "
    "acceleration %.2f m/s²%s, stop-safe %.2f m/s² / %.2f rad/s²%s",
    goal.target_topic.c_str(), full ? "FULL" : "HOLD", goal.speed_scaling,
    gains.approach_acceleration, gains.approach_acceleration > 0.0 ? "" : " (off: proportional)",
    gains.stop_acceleration, gains.stop_rotation_acceleration,
    gains.stop_acceleration > 0.0 || gains.stop_rotation_acceleration > 0.0 ? "" : " (off)");
  on_started();
  const auto period = rclcpp::Duration::from_seconds(streamer.period());
  auto next = node_->now();
  auto target_seen = next;  // last time the target had a new sample
  double last_stamp = target.stamp;
  auto feedback_due = next;
  std::optional<uint8_t> reported;  // Follow status in the last feedback
  auto last_status = StreamStatus::Code::OK;
  std::optional<rclcpp::Time> halted_since;  // the stream has reported HALTED since then
  // Commanded, but the TCP does not follow. speed_scaling slows the joints, not the command, so
  // the TCP may cover only that fraction of what is commanded without being stalled. A cap must
  // not put every command below min_speed, which would switch the watchdog off.
  StallLimits stall_limits = follow_stall_;
  stall_limits.min_ratio *= goal.speed_scaling;
  if (gains.max_speed > 0.0)
  {
    stall_limits.min_speed = std::min(stall_limits.min_speed, 0.5 * gains.max_speed);
  }
  StallDetector stall(stall_limits);
  PoseFreshness tcp_fresh(fresh_limits);
  // The TCP pose ages of this goal, logged at its end (also to check follow_tcp_timeout).
  struct TcpAges
  {
    rclcpp::Logger logger;
    std::string source;
    double max{0.0};
    int stale_spells{0};
    ~TcpAges()
    {
      RCLCPP_INFO(
        logger, "follow: TCP pose up to %.3f s old, stale %d time(s) (%s)", max, stale_spells,
        source.c_str());
    }
  } tcp_ages{node_->get_logger(), tcp_source};
  Eigen::Vector3d held = start.translation();  // last goal inside the workspace
  bool holding = false;
  while (true)
  {
    if (interrupted())
    {
      throw Interrupted();
    }
    check_robot_mode();

    target = in_base(*newest());
    // Stamp 0: a static target, always current. Otherwise the target's own stamps say whether a
    // sample is new (only their order counts, so a target on another clock still works).
    const auto now = node_->now();
    const Eigen::Isometry3d goal_pose =
      follow_goal(target.pose, target_start, offset, tcp_start, mode);
    if (target.stamp == 0.0 || target.stamp > last_stamp)
    {
      last_stamp = target.stamp;
      target_seen = now;
    }
    else if ((now - target_seen).seconds() > goal.target_timeout)
    {
      throw MotionError(
        Outcome::NOT_FOUND, "target on '" + goal.target_topic + "' not updated for " +
                              std::to_string(goal.target_timeout) + " s");
    }

    // Follow only while the goal is in the workspace, away from the arm's singular regions.
    // Outside it, hold the last goal that was inside and wait: sliding along the wall instead
    // could bring the TCP onto the target (a goal above the hand, held at the box top, would
    // be at the hand).
    const bool inside = follow_workspace_.contains(goal_pose.translation());
    if (inside)
    {
      held = goal_pose.translation();
    }
    if (inside == holding)
    {
      RCLCPP_INFO(
        node_->get_logger(), "follow: %s",
        inside ? "goal inside the workspace again" : "goal outside the workspace, holding");
      holding = !inside;
    }
    Eigen::Isometry3d command = goal_pose;
    command.translation() = held;
    // Feed the target velocity forward only while its samples are fresh: a tracker that stopped
    // sending would otherwise carry the TCP past the last known position until target_timeout.
    // The goal point's velocity from the target's: with FULL the offset turns with the target, so
    // the goal point also moves by angular velocity x the turned offset.
    const double target_age = (now - target_seen).seconds();
    const double feedforward = inside ? follow_velocity_fade_.weight(target_age) : 0.0;
    const Eigen::Vector3d goal_velocity =
      full
        ? Eigen::Vector3d(
            target.velocity + target.angular_velocity.cross(target.pose.linear() * offset_vector))
        : target.velocity;
    const Eigen::Vector3d velocity = feedforward * goal_velocity;
    const Eigen::Vector3d angular_velocity =
      full ? Eigen::Vector3d(feedforward * target.angular_velocity) : Eigen::Vector3d::Zero();
    const Eigen::Isometry3d tcp = tcp_pose(&tcp_stamp);
    const double tcp_age = pose_age(now.seconds(), tcp_stamp);
    tcp_ages.max = std::max(tcp_ages.max, tcp_age);
    const bool was_stale = tcp_fresh.stale();
    const double weight = tcp_fresh.update(now.seconds(), tcp_age);
    // One status, the first that holds: the TCP pose is old, the arm stands, holds outside, has
    // an old target, is slowed by stop-safe, or simply follows.
    uint8_t follow_status = Follow::Feedback::STATUS_TRACKING;
    if (tcp_fresh.stale())
    {
      // Steering by an old TCP pose would drive the arm past its goal: brake within the
      // stream's limits and hold until the pose is fresh again; end the goal if it stays old.
      if (!was_stale)
      {
        ++tcp_ages.stale_spells;
        RCLCPP_WARN(
          node_->get_logger(),
          "follow: TCP pose (%s) is %.3f s old (limit %.3f s): braking, holding until it is "
          "fresh again",
          tcp_source.c_str(), tcp_age, fresh_limits.timeout);
      }
      if (tcp_fresh.lost())
      {
        throw tcp_lost(tcp_age);
      }
      streamer.halt();
      halted_since.reset();
      stall.reset();
      follow_status = Follow::Feedback::STATUS_TCP_STALE;
    }
    else
    {
      if (was_stale)
      {
        RCLCPP_INFO(
          node_->get_logger(),
          "follow: TCP pose fresh again (%.3f s old); the command ramps back in over %.2f s",
          tcp_age, fresh_limits.resume);
      }
      bool braking = false;
      const Eigen::Matrix<double, 6, 1> twist =
        weight * follow_twist(tcp, command, velocity, gains, angular_velocity, &braking);
      const auto status = streamer.step(twist);
      if (status.code == StreamStatus::Code::INVALID)
      {
        throw MotionError(Outcome::EXECUTION_FAILED, "Cartesian stream: " + status.message);
      }
      if (status.code != last_status)
      {
        RCLCPP_INFO(node_->get_logger(), "follow: %s", status.message.c_str());
        last_status = status.code;
      }
      // A halt that lasts (e.g. Servo at a singularity: it then blocks every direction) does
      // not end by itself; give the arm back to the caller, who can recover with a planned move.
      if (status.code != StreamStatus::Code::HALTED)
      {
        halted_since.reset();
      }
      else if (!halted_since)
      {
        halted_since = now;
      }
      else if ((now - *halted_since).seconds() >= follow_halt_timeout_)
      {
        throw MotionError(
          Outcome::UNREACHABLE, "Cartesian stream halted for " +
                                  std::to_string(follow_halt_timeout_) + " s: " + status.message);
      }
      // A stream can also slow down almost to zero without ever reporting a halt (Servo near a
      // singularity: SLOWED down to ~0 % of the command). Judge what the TCP really does.
      if (stall.update(now.seconds(), twist.head<3>(), tcp.translation()))
      {
        char speeds[96];
        std::snprintf(
          speeds, sizeof(speeds), "TCP moved %.3f m/s along the commanded %.3f m/s, for %.1f s",
          stall.measured_speed(), stall.commanded_speed(), follow_stall_.timeout);
        throw MotionError(Outcome::UNREACHABLE, std::string(speeds) + " (" + status.message + ")");
      }
      if (status.code == StreamStatus::Code::HALTED)
      {
        follow_status = Follow::Feedback::STATUS_HALTED;
      }
      else if (!inside)
      {
        follow_status = Follow::Feedback::STATUS_OUTSIDE_WORKSPACE;
      }
      else if (target_age > follow_velocity_fade_.hold)
      {
        follow_status = Follow::Feedback::STATUS_TARGET_STALE;
      }
      else if (braking)
      {
        follow_status = Follow::Feedback::STATUS_BRAKING;
      }
    }
    if (now >= feedback_due || reported != follow_status)
    {
      on_feedback(
        static_cast<float>((goal_pose.translation() - tcp.translation()).norm()), follow_status);
      reported = follow_status;
      feedback_due = now + rclcpp::Duration::from_seconds(follow_feedback_period_);
    }

    next += period;
    if (node_->now() - next > period)
    {
      next = node_->now();  // fell behind: do not try to catch up
    }
    sleep_until(next);
  }
}

CartesianStreamer & MotionServer::streamer()
{
  if (!streamer_)
  {
    if (!make_streamer_)
    {
      throw MotionError(Outcome::UNSUPPORTED, "no Cartesian streamer configured");
    }
    try
    {
      streamer_ = make_streamer_();
    }
    catch (const std::exception & e)
    {
      throw MotionError(Outcome::UNSUPPORTED, std::string("Cartesian streamer: ") + e.what());
    }
  }
  return *streamer_;
}

bool MotionServer::halt(CartesianStreamer & streamer)
{
  try
  {
    const auto period = rclcpp::Duration::from_seconds(streamer.period());
    const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(rest_timeout_);
    auto next = node_->now();
    while (!streamer.halt())
    {
      if (std::chrono::steady_clock::now() > deadline)
      {
        return false;
      }
      next += period;
      sleep_until(next);
    }
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(node_->get_logger(), "follow: stopping failed: %s", e.what());
    return false;
  }
  return wait_for_rest();
}

void MotionServer::sleep_until(const rclcpp::Time & time)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (rclcpp::ok() && node_->now() < time)
  {
    if (std::chrono::steady_clock::now() > deadline)
    {
      throw MotionError(Outcome::TIMEOUT, "the clock stopped advancing");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

Eigen::Isometry3d MotionServer::lookup(const std::string & frame, double * stamp) const
{
  try
  {
    const auto transform = tf_buffer_->lookupTransform(BASE_FRAME, frame, tf2::TimePointZero);
    if (stamp)
    {
      *stamp = rclcpp::Time(transform.header.stamp).seconds();
    }
    return to_eigen(transform.transform);
  }
  catch (const tf2::TransformException & e)
  {
    throw MotionError(Outcome::EXECUTION_FAILED, "no TF base -> " + frame + ": " + e.what());
  }
}

Eigen::Isometry3d MotionServer::tcp_pose(double * stamp)
{
  if (!tcp_kinematics_)
  {
    return lookup(TCP_FRAME, stamp);
  }
  std::vector<double> positions;
  {
    std::lock_guard<std::mutex> lock(tcp_joint_mutex_);
    if (!tcp_joint_seen_)
    {
      throw MotionError(
        Outcome::EXECUTION_FAILED,
        "no arm joint state on '" + follow_joint_topic_ + "' for the TCP pose");
    }
    positions = tcp_positions_;
    if (stamp)
    {
      *stamp = tcp_joint_stamp_;
    }
  }
  return tcp_kinematics_(move_group_.joint_names(), positions);
}

std::string MotionServer::tcp_source_text() const
{
  return tcp_kinematics_ ? "joint states on " + follow_joint_topic_
                         : std::string("TF base -> ") + TCP_FRAME;
}

void MotionServer::on_tcp_joint_state(const sensor_msgs::msg::JointState::ConstSharedPtr & msg)
{
  const auto & names = move_group_.joint_names();
  std::vector<double> positions;
  positions.reserve(names.size());
  for (const auto & name : names)
  {
    const auto it = std::find(msg->name.begin(), msg->name.end(), name);
    if (it == msg->name.end())
    {
      return;  // not this arm's joints
    }
    positions.push_back(msg->position.at(static_cast<size_t>(it - msg->name.begin())));
  }
  // The stamp is when the robot was read. An unstamped state is aged from its arrival instead:
  // stamp 0 would count as "static, always current" (pose_age) and switch the age check off.
  rclcpp::Time time(msg->header.stamp, node_->get_clock()->get_clock_type());
  if (time.nanoseconds() == 0)
  {
    time = node_->now();
  }
  const double stamp = time.seconds();
  bool publish = false;
  {
    std::lock_guard<std::mutex> lock(tcp_joint_mutex_);
    // The callback group is reentrant: a state overtaken by a newer one is dropped.
    if (tcp_joint_seen_ && stamp < tcp_joint_stamp_)
    {
      return;
    }
    tcp_positions_ = positions;
    tcp_joint_stamp_ = stamp;
    tcp_joint_seen_ = true;
    if (tcp_pose_pub_ && stamp - tcp_pose_published_ >= 1.0 / follow_tcp_pose_rate_ - 1e-6)
    {
      tcp_pose_published_ = stamp;
      publish = true;
    }
  }
  if (publish)
  {
    const Eigen::Isometry3d tcp = tcp_kinematics_(names, positions);
    const Eigen::Quaterniond q(tcp.linear());
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = time;
    pose.header.frame_id = BASE_FRAME;
    pose.pose.position.x = tcp.translation().x();
    pose.pose.position.y = tcp.translation().y();
    pose.pose.position.z = tcp.translation().z();
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    tcp_pose_pub_->publish(pose);
  }
}

MotionServer::MotionServer(
  const rclcpp::Node::SharedPtr & node, WorldModelClient & world_model,
  MoveGroupClient & move_group, const RobotModeMonitor * robot_mode,
  const rclcpp::CallbackGroup::SharedPtr & group, StreamerFactory make_streamer,
  const KinematicsFactory & make_kinematics)
: node_(node),
  world_model_(world_model),
  move_group_(move_group),
  robot_mode_(robot_mode),
  group_(group),
  tf_timeout_(node->declare_parameter("tf_timeout", 0.2)),
  rest_velocity_(node->declare_parameter("rest_velocity", 0.01)),
  rest_timeout_(node->declare_parameter("rest_timeout", 3.0)),
  startup_timeout_(node->declare_parameter("startup_timeout", 10.0)),
  follow_gains_{
    node->declare_parameter("follow_gain", 2.0),
    node->declare_parameter("follow_max_speed", 0.0),
    node->declare_parameter("follow_rotation_gain", 2.0),
    node->declare_parameter("follow_max_rotation_speed", 0.0),
    node->declare_parameter("follow_approach_acceleration", -1.0),
    node->declare_parameter("follow_stop_acceleration", -1.0),
    node->declare_parameter("follow_stop_rotation_acceleration", -1.0),
    node->declare_parameter("follow_stop_delay", 0.12),
    node->declare_parameter("follow_feedforward_ahead_band", 0.0),
    node->declare_parameter("follow_feedforward_ahead_min_speed", 0.05)},
  follow_velocity_fade_{
    node->declare_parameter("follow_velocity_hold", 0.05),
    node->declare_parameter("follow_velocity_fade", 0.05)},
  follow_feedback_period_(node->declare_parameter("follow_feedback_period", 0.1)),
  follow_workspace_(Workspace::from(
    node->declare_parameter("follow_workspace_min", std::vector<double>{0.25, -0.30, 0.25}),
    node->declare_parameter("follow_workspace_max", std::vector<double>{0.60, 0.30, 0.50}),
    node->declare_parameter("follow_workspace_reach_center", std::vector<double>{0.0, 0.0, 0.123}),
    node->declare_parameter("follow_workspace_reach_radius", 0.0))),
  follow_halt_timeout_(node->declare_parameter("follow_halt_timeout", 1.0)),
  follow_stall_{
    node->declare_parameter("follow_stall_window", 0.5),
    node->declare_parameter("follow_stall_min_speed", 0.03),
    node->declare_parameter("follow_stall_ratio", 0.2),
    node->declare_parameter("follow_stall_timeout", 1.5)},
  follow_tcp_freshness_{
    node->declare_parameter("follow_tcp_timeout", 0.1),
    node->declare_parameter("follow_tcp_resume", 0.3),
    node->declare_parameter("follow_tcp_lost_timeout", 5.0)},
  follow_tcp_source_(node->declare_parameter("follow_tcp_source", std::string("tf"))),
  follow_joint_topic_(node->declare_parameter("follow_joint_topic", std::string("/joint_states"))),
  follow_tcp_pose_topic_(
    node->declare_parameter("follow_tcp_pose_topic", std::string("/motion/tcp_pose"))),
  follow_tcp_pose_rate_(node->declare_parameter("follow_tcp_pose_rate", 200.0)),
  make_streamer_(std::move(make_streamer)),
  startup_begin_(std::chrono::steady_clock::now())
{
  // Fail at startup, not on the first Follow goal.
  follow_velocity_fade_.validate();
  follow_stall_.validate();
  follow_tcp_freshness_.validate();
  if (!(follow_gains_.max_speed >= 0.0) || !(follow_gains_.max_rotation_speed >= 0.0))
  {
    throw std::invalid_argument(
      "follow_max_speed and follow_max_rotation_speed must be >= 0 (0 = no cap)");
  }
  if (
    !std::isfinite(follow_gains_.stop_acceleration) ||
    !std::isfinite(follow_gains_.stop_rotation_acceleration) || !(follow_gains_.stop_delay >= 0.0))
  {
    throw std::invalid_argument(
      "follow_stop_acceleration and follow_stop_rotation_acceleration must be finite (< 0 = the "
      "shaping profile's, 0 = off) and follow_stop_delay >= 0");
  }
  if (!(follow_gains_.ahead_band >= 0.0) || !(follow_gains_.ahead_min_speed >= 0.0))
  {
    throw std::invalid_argument(
      "follow_feedforward_ahead_band and follow_feedforward_ahead_min_speed must be >= 0 (band 0 "
      "= off)");
  }
  const auto cap = [](double value, const char * unit)
  { return value > 0.0 ? std::to_string(value) + " " + unit : std::string("no cap"); };
  const double a = follow_gains_.approach_acceleration;
  const std::string approach = a < 0.0   ? "from the shaping profile"
                               : a > 0.0 ? std::to_string(a) + " m/s²"
                                         : "off";
  RCLCPP_INFO(
    node->get_logger(), "follow: gain %.2f 1/s, max speed %s, max rotation speed %s, approach %s",
    follow_gains_.gain, cap(follow_gains_.max_speed, "m/s").c_str(),
    cap(follow_gains_.max_rotation_speed, "rad/s").c_str(), approach.c_str());
  const auto stop = [](double value, const char * unit)
  {
    return value < 0.0   ? std::string("from the shaping profile")
           : value > 0.0 ? std::to_string(value) + " " + unit
                         : std::string("off");
  };
  RCLCPP_INFO(
    node->get_logger(), "follow: stop-safe %s / %s, reaction delay %.2f s",
    stop(follow_gains_.stop_acceleration, "m/s²").c_str(),
    stop(follow_gains_.stop_rotation_acceleration, "rad/s²").c_str(), follow_gains_.stop_delay);
  if (follow_gains_.ahead_band > 0.0)
  {
    RCLCPP_WARN(
      node->get_logger(),
      "NON-DEFAULT follow: feed-forward only behind the goal, faded over %.3f m of lead (goal "
      "speeds from %.3f m/s)",
      follow_gains_.ahead_band, follow_gains_.ahead_min_speed);
  }
  if (!(follow_tcp_freshness_.timeout > 0.0))
  {
    RCLCPP_WARN(
      node->get_logger(),
      "NON-DEFAULT follow: follow_tcp_timeout 0, the age check of the TCP pose is OFF: an old pose "
      "keeps the arm moving towards a goal it has already passed");
  }
  if (follow_tcp_source_ != "tf" && follow_tcp_source_ != "joints")
  {
    throw std::invalid_argument(
      "follow_tcp_source must be 'tf' or 'joints', got '" + follow_tcp_source_ + "'");
  }
  if (follow_tcp_source_ == "joints")
  {
    if (!make_kinematics)
    {
      throw std::invalid_argument(
        "follow_tcp_source 'joints' needs the forward kinematics of the robot model, and this "
        "server was given none");
    }
    if (follow_joint_topic_.empty())
    {
      throw std::invalid_argument("follow_joint_topic must name a sensor_msgs/JointState topic");
    }
    if (!(follow_tcp_pose_rate_ >= 0.0) || !std::isfinite(follow_tcp_pose_rate_))
    {
      throw std::invalid_argument("follow_tcp_pose_rate must be >= 0 (Hz, 0 = not published)");
    }
    tcp_kinematics_ = make_kinematics();
    RCLCPP_WARN(
      node->get_logger(),
      "NON-DEFAULT follow: TCP pose by forward kinematics of the arm joints on '%s', aged by their "
      "stamps (package default: TF base -> %s)",
      follow_joint_topic_.c_str(), TCP_FRAME);
  }
  else
  {
    RCLCPP_INFO(node->get_logger(), "follow: TCP pose from TF base -> %s", TCP_FRAME);
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node);

  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  joint_state_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::QoS(10),
    [this](const sensor_msgs::msg::JointState::ConstSharedPtr & msg) { on_joint_state(msg); },
    options);
  if (tcp_kinematics_)
  {
    // The same pose for the handover nodes and tools, so that all see what Follow steers by.
    // Reliable, so that reliable and best-effort readers both connect.
    if (follow_tcp_pose_rate_ > 0.0 && !follow_tcp_pose_topic_.empty())
    {
      tcp_pose_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
        follow_tcp_pose_topic_, rclcpp::QoS(10));
      RCLCPP_INFO(
        node->get_logger(), "follow: TCP pose published on '%s' at up to %.0f Hz",
        follow_tcp_pose_topic_.c_str(), follow_tcp_pose_rate_);
    }
    // Only the newest state counts: best effort, as a sensor stream (on the real robot 1 kHz).
    tcp_joint_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
      follow_joint_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState::ConstSharedPtr & msg) { on_tcp_joint_state(msg); },
      options);
  }

  pose_server_ = create_action<MoveToPose>("/motion/move_to_pose");
  joints_server_ = create_action<MoveToJoints>("/motion/move_to_joints");
  follow_server_ = create_action<Follow>("/motion/follow");
  reachable_service_ = node->create_service<CheckReachable>(
    "/motion/check_reachable",
    [this](
      const std::shared_ptr<CheckReachable::Request> request,
      std::shared_ptr<CheckReachable::Response> response)
    { on_check_reachable(request, response); },
    rclcpp::ServicesQoS(), group);

  startup_timer_ =
    node->create_wall_timer(std::chrono::milliseconds(100), [this] { on_startup(); }, group);
}

MotionTarget MotionServer::target_of(const MoveToPose::Goal & goal) const
{
  check_speed(goal.speed_scaling);
  return pose_target(goal.target);
}

MotionTarget MotionServer::target_of(const MoveToJoints::Goal & goal) const
{
  check_speed(goal.speed_scaling);
  MotionTarget target;
  target.kind = MotionTarget::Kind::JOINTS;
  target.joints.assign(goal.joints.positions.begin(), goal.joints.positions.end());
  return target;
}

MotionTarget MotionServer::pose_target(const PoseTarget & target) const
{
  if (target.path != PoseTarget::PATH_FREE && target.path != PoseTarget::PATH_STRAIGHT)
  {
    throw MotionError(Outcome::INVALID_GOAL, "unknown path type " + std::to_string(target.path));
  }
  if (target.pose.header.frame_id.empty())
  {
    throw MotionError(Outcome::INVALID_GOAL, "pose has no frame_id");
  }
  auto pose = target.pose;
  pose.header.stamp = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
  MotionTarget result;
  try
  {
    result.pose = tf_buffer_->transform(pose, BASE_FRAME, tf2::durationFromSec(tf_timeout_));
  }
  catch (const tf2::TransformException & e)
  {
    throw MotionError(
      Outcome::INVALID_GOAL, "cannot transform '" + target.pose.header.frame_id + "' to '" +
                               BASE_FRAME + "': " + e.what());
  }
  result.kind = target.path == PoseTarget::PATH_STRAIGHT ? MotionTarget::Kind::POSE_STRAIGHT
                                                         : MotionTarget::Kind::POSE_FREE;
  result.may_touch = target.may_touch;
  return result;
}

void MotionServer::check_speed(double speed_scaling) const
{
  if (!speed_valid(speed_scaling))
  {
    throw MotionError(
      Outcome::INVALID_GOAL,
      "speed_scaling must be in (0, 1], got " + std::to_string(speed_scaling));
  }
}

void MotionServer::check_robot_mode() const
{
  if (robot_mode_)
  {
    if (const auto error = robot_mode_->error())
    {
      throw MotionError(Outcome::ROBOT_ERROR, *error);
    }
  }
}

bool MotionServer::is_active(const rclcpp_action::GoalUUID & goal_id)
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  return active_goal_ == goal_id;
}

bool MotionServer::wait_for_rest()
{
  uint64_t seen;
  {
    std::lock_guard<std::mutex> lock(joint_mutex_);
    seen = joint_count_;
  }
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::duration<double>(rest_timeout_);
  while (std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(POLL_PERIOD);
    std::lock_guard<std::mutex> lock(joint_mutex_);
    if (joint_count_ > seen && at_rest(velocities_, rest_velocity_))
    {
      return true;
    }
  }
  return false;
}

std::optional<sensor_msgs::msg::JointState> MotionServer::current_joints()
{
  std::lock_guard<std::mutex> lock(joint_mutex_);
  if (joint_count_ == 0)
  {
    return std::nullopt;
  }
  sensor_msgs::msg::JointState state;
  state.name = move_group_.joint_names();
  state.position = positions_;
  return state;
}

void MotionServer::on_joint_state(const sensor_msgs::msg::JointState::ConstSharedPtr & msg)
{
  const auto & names = move_group_.joint_names();
  std::vector<double> positions;
  std::vector<double> velocities;
  for (const auto & name : names)
  {
    const auto it = std::find(msg->name.begin(), msg->name.end(), name);
    if (it == msg->name.end())
    {
      return;
    }
    const auto i = static_cast<size_t>(it - msg->name.begin());
    positions.push_back(msg->position.at(i));
    if (msg->velocity.size() == msg->name.size())
    {
      velocities.push_back(msg->velocity[i]);
    }
  }
  const rclcpp::Time stamp(msg->header.stamp, node_->get_clock()->get_clock_type());
  std::lock_guard<std::mutex> lock(joint_mutex_);
  if (velocities.size() != positions.size())
  {
    // No velocities published: estimate them from consecutive positions.
    const double dt = joint_count_ > 0 ? (stamp - joint_stamp_).seconds() : 0.0;
    velocities.assign(positions.size(), std::numeric_limits<double>::infinity());
    if (dt > 0.0 && positions_.size() == positions.size())
    {
      for (size_t i = 0; i < positions.size(); ++i)
      {
        velocities[i] = (positions[i] - positions_[i]) / dt;
      }
    }
  }
  positions_ = std::move(positions);
  velocities_ = std::move(velocities);
  joint_stamp_ = stamp;
  ++joint_count_;
}

void MotionServer::on_check_reachable(
  const std::shared_ptr<CheckReachable::Request> request,
  std::shared_ptr<CheckReachable::Response> response)
{
  response->outcome = make_outcome(Outcome::OK, "");
  const auto & names = move_group_.joint_names();
  size_t index = 0;
  try
  {
    if (!ready_)
    {
      throw MotionError(Outcome::TIMEOUT, "motion server not ready");
    }
    if (request->targets.empty())
    {
      throw MotionError(Outcome::INVALID_GOAL, "no targets");
    }
    check_speed(request->speed_scaling);

    std::vector<MotionTarget> targets;
    for (index = 0; index < request->targets.size(); ++index)
    {
      targets.push_back(pose_target(request->targets[index]));
    }
    index = 0;
    const auto objects = world_model_.snapshot();
    for (index = 0; index < targets.size(); ++index)
    {
      check_ids(objects, targets[index].may_touch);
    }
    index = 0;
    move_group_.sync_scene(objects);
    auto start = current_joints();
    for (index = 0; index < targets.size(); ++index)
    {
      const auto trajectory =
        move_group_.plan(targets[index], request->speed_scaling, start, [] { return false; });
      const auto & joint_trajectory = trajectory.joint_trajectory;
      sensor_msgs::msg::JointState reached;
      reached.name = joint_trajectory.joint_names;
      reached.position = joint_trajectory.points.back().positions;
      JointConfiguration configuration;
      for (size_t j = 0; j < names.size() && j < configuration.positions.size(); ++j)
      {
        const auto it = std::find(reached.name.begin(), reached.name.end(), names[j]);
        if (it != reached.name.end())
        {
          configuration.positions[j] =
            reached.position.at(static_cast<size_t>(it - reached.name.begin()));
        }
      }
      response->configurations.push_back(configuration);
      start = reached;
    }
  }
  catch (const MotionError & e)
  {
    response->outcome = make_outcome(e.code(), e.what());
    response->failed_index = static_cast<uint32_t>(index);
  }
}

void MotionServer::on_startup()
{
  if (ready_)
  {
    return;
  }
  bool joint_state_seen;
  {
    std::lock_guard<std::mutex> lock(joint_mutex_);
    joint_state_seen = joint_count_ > 0;
  }
  if (joint_state_seen && move_group_.ready())
  {
    ready_ = true;
    startup_timer_->cancel();
    RCLCPP_INFO(node_->get_logger(), "Motion server ready");
    return;
  }
  const std::chrono::duration<double> waited = std::chrono::steady_clock::now() - startup_begin_;
  if (waited.count() > startup_timeout_)
  {
    startup_timer_->cancel();
    RCLCPP_FATAL(
      node_->get_logger(),
      "move_group (/move_action, /execute_trajectory, /apply_planning_scene, "
      "/get_planning_scene, /trajectory_execution_event) or /joint_states not available after "
      "%.1f s",
      startup_timeout_);
    node_->get_node_base_interface()->get_context()->shutdown("motion server startup failed");
  }
}

}  // namespace fer_moveit
