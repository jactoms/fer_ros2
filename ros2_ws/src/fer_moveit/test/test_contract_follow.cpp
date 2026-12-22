// Contract of /motion/follow: the real MotionServer with a FakeStreamer (no Servo, no arm).
// The TCP sits still at (0.3, 0, 0.5) in base. Targets are nav_msgs/Odometry topics
// (TargetTopic): the static target /goal is 10 cm ahead in x, /high is above the workspace
// (default box z <= 0.50), /at_tcp is on the TCP. follow_halt_timeout is 0.3 s; the stall
// watchdog ends a goal that commands a motion after 1.3 s (contract_fixture.hpp). With
// moving_tcp_ the TCP is republished at 100 Hz with fresh stamps instead (as
// robot_state_publisher does) until freeze_tcp_; a TCP pose older than follow_tcp_timeout (0.1 s)
// for 0.6 s ends a goal. With tcp_from_joints_ the server takes the TCP from the arm joints on
// /fer/joint_states (ArmJointTopic) by a fake forward kinematics (TCP x = 0.3 + 0.1 * joint 1) and
// the TF frame fer_hand_tcp is put at x 0.0, where the server must not look.
// Each feedback status (Feedback::STATUS_*) is checked where the test produces it.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "contract_fixture.hpp"
#include "fer_interfaces/action/follow.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace fer_moveit
{

using fer_interfaces::action::Follow;
using Feedback = Follow::Feedback;

/// A Follow target on a topic, republished at 100 Hz like the handover target. Static: stamp 0
/// (always current); move_to() puts it elsewhere. Otherwise fresh stamps: with \p velocity_x
/// (m/s) it moves along x, with \p yaw_rate (rad/s) it turns about z from \p yaw, and its twist
/// carries both, in its own frame (the Odometry convention). freeze() stops it.
class TargetTopic
{
public:
  TargetTopic(
    const rclcpp::Node::SharedPtr & node, const std::string & topic, double x, double y, double z,
    double yaw = 0.0, double velocity_x = 0.0, double yaw_rate = 0.0, bool fixed = true,
    const std::string & frame_id = "base")
  : x_(x), y_(y), z_(z), yaw_(yaw)
  {
    publisher_ = node->create_publisher<nav_msgs::msg::Odometry>(topic, 10);
    const rclcpp::Time t0 = node->now();
    timer_ = node->create_wall_timer(
      std::chrono::milliseconds(10),
      [this, node, t0, velocity_x, yaw_rate, fixed, frame_id, x0 = x, yaw0 = yaw]
      {
        nav_msgs::msg::Odometry msg;
        msg.header.frame_id = frame_id;
        msg.child_frame_id = "target";
        if (!fixed)
        {
          msg.header.stamp = node->now();
          const double t = (rclcpp::Time(msg.header.stamp) - t0).seconds();
          x_ = x0 + velocity_x * t;
          yaw_ = yaw0 + yaw_rate * t;
        }
        const double yaw = yaw_;
        msg.pose.pose.position.x = x_;
        msg.pose.pose.position.y = y_;
        msg.pose.pose.position.z = z_;
        msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
        msg.pose.pose.orientation.w = std::cos(yaw / 2.0);
        // Velocity along base x, in the target's frame (turned by yaw about z).
        msg.twist.twist.linear.x = std::cos(yaw) * velocity_x;
        msg.twist.twist.linear.y = -std::sin(yaw) * velocity_x;
        msg.twist.twist.angular.z = yaw_rate;
        publisher_->publish(msg);
      });
  }

  void freeze() { timer_->cancel(); }
  void move_to(double x, double y, double z)
  {
    y_ = y;
    z_ = z;
    x_ = x;
  }
  double x() const { return x_; }
  double yaw() const { return yaw_; }

private:
  std::atomic<double> x_, y_, z_, yaw_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

/// The arm joints on \p topic at 100 Hz, arm only, like joint_state_broadcaster's
/// /fer/joint_states on the real robot: joint 1 at q1, the others 0, stamped age s before now.
/// frozen stops it.
class ArmJointTopic
{
public:
  ArmJointTopic(const rclcpp::Node::SharedPtr & node, const std::string & topic)
  {
    publisher_ = node->create_publisher<sensor_msgs::msg::JointState>(topic, 10);
    timer_ = node->create_wall_timer(
      std::chrono::milliseconds(10),
      [this, node]
      {
        if (frozen)
        {
          return;
        }
        sensor_msgs::msg::JointState msg;
        msg.header.stamp = node->now() - rclcpp::Duration::from_seconds(age.load());
        msg.name = arm_joints();
        msg.position.assign(msg.name.size(), 0.0);
        msg.position[0] = q1;
        publisher_->publish(msg);
      });
  }

  std::atomic<double> q1{0.0};   // rad
  std::atomic<double> age{0.0};  // s
  std::atomic<bool> frozen{false};

private:
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

/// Fake forward kinematics for the tests: TCP at x = 0.3 + 0.1 * fer_joint1, y 0, z 0.5, not turned.
inline Eigen::Isometry3d fake_kinematics(
  const std::vector<std::string> & names, const std::vector<double> & positions)
{
  Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
  tcp.translation() = Eigen::Vector3d(0.3, 0.0, 0.5);
  for (size_t i = 0; i < names.size(); ++i)
  {
    if (names[i] == "fer_joint1")
    {
      tcp.translation().x() += 0.1 * positions.at(i);
    }
  }
  return tcp;
}

class FollowContract : public Contract
{
protected:
  /// \param with_streamer false: the server gets no streamer factory.
  /// \param approach      the streamer's (= its shaping profile's) approach acceleration, m/s².
  /// \param stop          the streamer's stop acceleration, m/s² (and rad/s²).
  void start_follow(
    bool with_streamer = true, uint8_t start_error = 0, double approach = 0.0, double stop = 0.0)
  {
    if (with_streamer)
    {
      make_streamer_ = [this, start_error, approach, stop]
      {
        auto streamer = std::make_unique<FakeStreamer>(start_error, approach, stop);
        streamer_ = streamer.get();
        return streamer;
      };
    }
    if (tcp_from_joints_)
    {
      extra_parameters_.emplace_back("follow_tcp_source", "joints");
      extra_parameters_.emplace_back("follow_joint_topic", "/fer/joint_states");
      make_kinematics_ = [] { return MotionServer::TcpKinematics(fake_kinematics); };
    }
    ASSERT_NO_FATAL_FAILURE(start());
    if (tcp_from_joints_)
    {
      joints_ = std::make_unique<ArmJointTopic>(fakes_, "/fer/joint_states");
      // TF says x 0.0: a server that still looked there would command 0.8 m/s, not 0.2.
      frames_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(fakes_);
      frames_->sendTransform(frame(fakes_, "fer_hand_tcp", 0.0, 0.0, 0.5));
    }
    else if (moving_tcp_)
    {
      tcp_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(fakes_);
      tcp_timer_ = fakes_->create_wall_timer(
        10ms,
        [this]
        {
          if (!freeze_tcp_)
          {
            tcp_broadcaster_->sendTransform(frame(fakes_, "fer_hand_tcp", 0.3, 0.0, 0.5));
          }
        });
    }
    else
    {
      frames_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(fakes_);
      frames_->sendTransform(frame(fakes_, "fer_hand_tcp", 0.3, 0.0, 0.5));
    }
    goal_ = std::make_unique<TargetTopic>(fakes_, "/goal", 0.4, 0.0, 0.5, goal_yaw_);
    high_ = std::make_unique<TargetTopic>(fakes_, "/high", 0.4, 0.0, 0.9);
    at_tcp_ = std::make_unique<TargetTopic>(fakes_, "/at_tcp", 0.3, 0.0, 0.5);
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(fakes_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    ASSERT_TRUE(wait_until([this] { return can_see("fer_hand_tcp") && can_see("camera"); }));
    std::this_thread::sleep_for(200ms);  // the server's listener gets the same messages
    follow_client_ = rclcpp_action::create_client<Follow>(fakes_, "/motion/follow");
    ASSERT_TRUE(follow_client_->wait_for_action_server(5s));
  }

  bool can_see(const std::string & child)
  {
    return tf_buffer_->canTransform("base", child, tf2::TimePointZero);
  }

  Follow::Goal follow_goal(const std::string & topic = "/goal")
  {
    Follow::Goal goal;
    goal.target_topic = topic;
    goal.speed_scaling = 0.5;
    return goal;
  }

  /// Send \p goal; the latest feedback distance goes to distance_, its status to status_, and
  /// every status received to seen_ (bit 1 << status).
  rclcpp_action::ClientGoalHandle<Follow>::SharedPtr send_follow(const Follow::Goal & goal)
  {
    rclcpp_action::Client<Follow>::SendGoalOptions options;
    options.feedback_callback = [this](
                                  rclcpp_action::ClientGoalHandle<Follow>::SharedPtr,
                                  const std::shared_ptr<const Follow::Feedback> feedback)
    {
      distance_ = feedback->distance;
      status_ = feedback->status;
      seen_ |= 1u << feedback->status;
    };
    auto future = follow_client_->async_send_goal(goal, options);
    EXPECT_TRUE(wait(future));
    auto handle = future.get();
    EXPECT_TRUE(handle);
    return handle;
  }

  bool saw(uint8_t status) const { return seen_.load() & (1u << status); }

  bool streaming(int steps)
  {
    return wait_until(
      [this, steps]
      {
        const auto * s = streamer_.load();
        return s && s->steps.load() > steps;
      });
  }

  int starts() const
  {
    const auto * s = streamer_.load();
    return s ? s->starts.load() : 0;
  }
  int halts() const
  {
    const auto * s = streamer_.load();
    return s ? s->halts.load() : 0;
  }
  int steps() const
  {
    const auto * s = streamer_.load();
    return s ? s->steps.load() : 0;
  }

  double goal_yaw_{0.0};
  bool moving_tcp_{false};
  bool tcp_from_joints_{false};
  std::unique_ptr<ArmJointTopic> joints_;  // with tcp_from_joints_
  std::atomic<bool> freeze_tcp_{false};
  std::shared_ptr<tf2_ros::TransformBroadcaster> tcp_broadcaster_;
  rclcpp::TimerBase::SharedPtr tcp_timer_;
  std::atomic<FakeStreamer *> streamer_{nullptr};  // owned by the server
  std::atomic<float> distance_{-1.0f};
  std::atomic<int> status_{-1};
  std::atomic<unsigned> seen_{0};
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> frames_;
  std::unique_ptr<TargetTopic> goal_, high_, at_tcp_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<Follow>::SharedPtr follow_client_;
};

TEST_F(FollowContract, InvalidGoalsAreRejectedBeforeTheArmMoves)
{
  start_follow();
  auto bad_speed = follow_goal();
  bad_speed.speed_scaling = 1.5;
  Follow::Goal no_speed;  // speed_scaling left at its default 0
  no_speed.target_topic = "/goal";
  auto no_frame = follow_goal("");
  auto no_timeout = follow_goal();
  no_timeout.target_timeout = 0.0;
  for (const auto & goal : {bad_speed, no_speed, no_frame, no_timeout})
  {
    const auto result = run<Follow>(follow_client_, goal);
    EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(result.result->outcome.code, Outcome::INVALID_GOAL);
  }
  auto unknown_mode = follow_goal();
  unknown_mode.orientation_mode = 7;
  EXPECT_EQ(run<Follow>(follow_client_, unknown_mode).result->outcome.code, Outcome::INVALID_GOAL);
  auto mode_2 = follow_goal();  // 2 was the removed cone mode
  mode_2.orientation_mode = 2;
  EXPECT_EQ(run<Follow>(follow_client_, mode_2).result->outcome.code, Outcome::INVALID_GOAL);
  EXPECT_EQ(starts(), 0);
}

TEST_F(FollowContract, WithoutStreamerFollowIsUnsupported)
{
  start_follow(false);
  EXPECT_EQ(run<Follow>(follow_client_, follow_goal()).result->outcome.code, Outcome::UNSUPPORTED);
}

TEST_F(FollowContract, UnknownTargetIsNotFoundWithoutMoving)
{
  start_follow();
  // Nobody publishes on /nowhere: NOT_FOUND after target_timeout, before the arm is commanded.
  const auto result = run<Follow>(follow_client_, follow_goal("/nowhere"));
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->outcome.code, Outcome::NOT_FOUND);
  EXPECT_NE(result.result->outcome.message.find("no target"), std::string::npos);
  EXPECT_EQ(starts(), 0);
  EXPECT_EQ(halts(), 0);
}

TEST_F(FollowContract, StreamThatCannotStartEndsWithItsErrorWithoutBraking)
{
  start_follow(true, Outcome::TIMEOUT);
  EXPECT_EQ(run<Follow>(follow_client_, follow_goal()).result->outcome.code, Outcome::TIMEOUT);
  EXPECT_EQ(halts(), 0);  // never commanded, so nothing to stop
}

TEST_F(FollowContract, StreamsTowardsTheTargetUntilCancelled)
{
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));

  // 10 cm behind in x, gain 2/s: 0.2 m/s; no TCP speed cap by default. speed_scaling 0.5 goes to
  // the streamer as the fraction of the joint velocity limits.
  const auto twist = streamer_.load()->last_twist();
  EXPECT_NEAR(twist(0), 0.2, 1e-6);
  EXPECT_DOUBLE_EQ(streamer_.load()->last_velocity_scaling.load(), 0.5);
  EXPECT_NEAR(twist(1), 0.0, 1e-6);
  EXPECT_NEAR(twist(2), 0.0, 1e-6);
  EXPECT_NEAR(twist.tail<3>().norm(), 0.0, 1e-6);  // orientation held
  ASSERT_TRUE(wait_until([this] { return distance_.load() >= 0.0f; }));
  EXPECT_NEAR(distance_.load(), 0.1, 1e-4);
  EXPECT_EQ(status_.load(), Feedback::STATUS_TRACKING);  // no stop-safe by default
  EXPECT_EQ(seen_.load(), 1u << Feedback::STATUS_TRACKING);

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
  EXPECT_EQ(starts(), 1);
  EXPECT_GE(halts(), 1);
}

TEST_F(FollowContract, ApproachAccelerationComesFromTheStreamersProfile)
{
  // follow_approach_acceleration is not set (default -1): the streamer's profile decides. With
  // 0.1 m/s² and the goal 10 cm away: d0 = a / gain² = 2.5 cm, so sqrt(2 a (d - d0 / 2)) =
  // sqrt(0.0175) = 0.132 m/s instead of the plain 2/s * 0.1 m = 0.2 m/s.
  start_follow(true, 0, 0.1);
  auto goal = follow_goal();
  goal.speed_scaling = 1.0;
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));
  EXPECT_NEAR(streamer_.load()->last_twist()(0), std::sqrt(0.0175), 1e-6);
  EXPECT_DOUBLE_EQ(streamer_.load()->last_velocity_scaling.load(), 1.0);
  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, StopSafeComesFromTheStreamersProfile)
{
  // follow_stop_acceleration / _rotation_ are not set (default -1): the streamer's profile
  // decides; follow_stop_delay defaults to 0.12 s. With 0.1 m/s² and the goal 10 cm away the TCP
  // may move at most 0.1 (-0.12 + sqrt(0.0144 + 2)) = 0.1299 m/s towards it (it can still stop
  // in time), instead of the plain 2/s * 0.1 m = 0.2 m/s.
  start_follow(true, 0, 0.0, 0.1);
  auto goal = follow_goal();
  goal.speed_scaling = 1.0;
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));
  EXPECT_NEAR(streamer_.load()->last_twist()(0), 0.1 * (-0.12 + std::sqrt(0.0144 + 2.0)), 1e-6);
  // The cut is reported: the arm follows, slower than the position law alone would.
  ASSERT_TRUE(wait_until([this] { return status_.load() >= 0; }));
  EXPECT_EQ(status_.load(), Feedback::STATUS_BRAKING);
  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, TargetInAnotherFrameIsTransformedToBase)
{
  // The same goal point as /goal, given in the fixture's camera frame (base z + 1 m).
  start_follow();
  TargetTopic in_camera(fakes_, "/in_camera", 0.4, 0.0, -0.5, 0.0, 0.0, 0.0, true, "camera");
  auto handle = send_follow(follow_goal("/in_camera"));
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));
  const auto twist = streamer_.load()->last_twist();
  EXPECT_NEAR(twist(0), 0.2, 1e-6);  // 2/s * 0.1 m, as for /goal
  EXPECT_NEAR(twist(2), 0.0, 1e-6);
  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, OffsetIsInTheTargetFrameAndTheOrientationIsHeld)
{
  goal_yaw_ = M_PI / 2.0;  // target turned 90 deg about z: its x axis is base y
  start_follow();
  auto goal = follow_goal();
  goal.speed_scaling = 1.0;
  goal.offset.x = -0.1;  // 10 cm behind the target, in the target's frame
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));

  // Goal (0.4, -0.1, 0.5), TCP (0.3, 0, 0.5): error (0.1, -0.1), gain 2 -> (0.2, -0.2) m/s.
  const auto twist = streamer_.load()->last_twist();
  EXPECT_NEAR(twist(0), 0.2, 1e-6);
  EXPECT_NEAR(twist(1), -0.2, 1e-6);
  EXPECT_NEAR(twist.tail<3>().norm(), 0.0, 1e-6);  // the target is turned, the TCP is not

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, HoldIgnoresATurningTarget)
{
  // The hand turns about z at 1 rad/s, 10 cm ahead of the still TCP. HOLD takes the offset in
  // the hand's frame of the goal start, so the goal stays put however far the hand turns: the
  // command does not change, and nothing angular is commanded. (The old position-only Follow
  // took the offset in the hand's frame of now: its goal circled the hand, ~0.2 m/s of change
  // in the command over the 17° turn below.)
  start_follow();
  TargetTopic hand(fakes_, "/hand", 0.4, 0.0, 0.5, 0.0, 0.0, 1.0, false);
  auto goal = follow_goal("/hand");
  goal.speed_scaling = 1.0;
  goal.offset.x = -0.1;  // about onto the TCP (the hand has turned a little already)
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));

  const auto first = streamer_.load()->last_twist();
  const double yaw_first = hand.yaw();
  std::this_thread::sleep_for(300ms);
  const auto later = streamer_.load()->last_twist();
  EXPECT_GT(hand.yaw() - yaw_first, 0.25);  // the hand did turn
  EXPECT_NEAR((later - first).norm(), 0.0, 1e-6);
  EXPECT_NEAR(later.tail<3>().norm(), 0.0, 1e-9);
  EXPECT_LT(later.head<3>().norm(), 0.03);  // only the small start offset, below stall min_speed
  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, FullTurnsWithTheTargetWithItsTurnRateFedForward)
{
  // The hand at the still TCP, turning about z at 0.5 rad/s: FULL commands the turn rate (from
  // the target's twist) plus 2/s times the angle the (fake, still) TCP is behind, about z only;
  // nothing linear.
  start_follow();
  TargetTopic hand(fakes_, "/hand", 0.3, 0.0, 0.5, 0.0, 0.0, 0.5, false);
  auto goal = follow_goal("/hand");
  goal.speed_scaling = 1.0;
  goal.orientation_mode = Follow::Goal::ORIENTATION_FULL;
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  const double yaw_at_start = hand.yaw();
  ASSERT_TRUE(streaming(40));

  const auto twist = streamer_.load()->last_twist();
  const double behind = hand.yaw() - yaw_at_start;  // the TCP has not turned at all
  EXPECT_GT(behind, 0.1);
  EXPECT_NEAR(twist(5) - 2.0 * behind, 0.5, 0.1);
  EXPECT_NEAR(twist.head<5>().norm(), 0.0, 1e-3);

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, TargetThatStopsUpdatingIsNotFoundAndTheArmStops)
{
  start_follow();
  TargetTopic hand(fakes_, "/hand", 0.4, 0.0, 0.5, 0.0, 0.0, 0.0, false);
  auto goal = follow_goal("/hand");
  goal.target_timeout = 0.3;
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(10));

  hand.freeze();
  const auto frozen_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(wait(result));
  EXPECT_GE(std::chrono::steady_clock::now() - frozen_at, 250ms);
  // The warning came before the end: stale after follow_velocity_hold, NOT_FOUND at the timeout.
  EXPECT_TRUE(saw(Feedback::STATUS_TARGET_STALE));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->outcome.code, Outcome::NOT_FOUND);
  EXPECT_NE(result.get().result->outcome.message.find("not updated"), std::string::npos);
  EXPECT_GE(halts(), 1);
}

TEST_F(FollowContract, TargetVelocityIsFedForwardOnlyWhileTheTargetIsFresh)
{
  start_follow();
  // 3 cm ahead of the still TCP, moving away at 0.05 m/s (the velocity comes with the target):
  // command = 0.05 + 2/s * error, below the cap. Fast enough to finish before the stall
  // watchdog (1.3 s) ends the goal.
  TargetTopic hand(fakes_, "/hand", 0.33, 0.0, 0.5, 0.0, 0.05, 0.0, false);
  auto goal = follow_goal("/hand");
  goal.speed_scaling = 1.0;
  goal.target_timeout = 1.0;
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(30));

  // Fresh: the commanded speed is the feedforward 0.05 on top of the position term.
  const double fresh = streamer_.load()->last_twist()(0) - 2.0 * (hand.x() - 0.3);
  EXPECT_NEAR(fresh, 0.05, 0.01);

  hand.freeze();
  std::this_thread::sleep_for(250ms);  // > follow_velocity_hold + fade (0.1 s), < target_timeout
  ASSERT_EQ(result.wait_for(0s), std::future_status::timeout);  // still following
  EXPECT_EQ(status_.load(), Feedback::STATUS_TARGET_STALE);
  // Stale: only the position term towards the last sample is left.
  const double stale = streamer_.load()->last_twist()(0) - 2.0 * (hand.x() - 0.3);
  EXPECT_NEAR(stale, 0.0, 1e-3);

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, InvalidStreamIsExecutionFailedAndTheArmStops)
{
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(5));
  streamer_.load()->step_code = StreamStatus::Code::INVALID;
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_GE(halts(), 1);
}

TEST_F(FollowContract, GoalOutsideTheWorkspaceFromTheStartHoldsTheArm)
{
  start_follow();
  auto handle = send_follow(follow_goal("/high"));
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));

  // (0.4, 0, 0.9) is above the box (z <= 0.50): the TCP holds where it started.
  EXPECT_NEAR(streamer_.load()->last_twist().norm(), 0.0, 1e-6);
  // The feedback is the distance to the real goal, so it shows the goal is out of reach.
  ASSERT_TRUE(wait_until([this] { return distance_.load() >= 0.0f; }));
  EXPECT_NEAR(distance_.load(), std::hypot(0.1, 0.4), 1e-4);
  EXPECT_EQ(status_.load(), Feedback::STATUS_OUTSIDE_WORKSPACE);

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, GoalThatLeavesTheWorkspaceIsHeldWhereItLeft)
{
  start_follow();
  auto goal = follow_goal();
  goal.speed_scaling = 1.0;
  auto handle = send_follow(goal);
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));
  EXPECT_NEAR(streamer_.load()->last_twist()(0), 0.2, 1e-6);  // 2/s * 0.1 m to (0.4, 0, 0.5)

  // The target jumps to (0.5, 0, 0.9), above the box. Sliding along the wall would aim at
  // (0.5, 0, 0.5) (0.25 m/s after the cap); holding keeps aiming at (0.4, 0, 0.5).
  goal_->move_to(0.5, 0.0, 0.9);
  ASSERT_TRUE(wait_until([this] { return distance_.load() > 0.4f; }));
  EXPECT_EQ(status_.load(), Feedback::STATUS_OUTSIDE_WORKSPACE);
  EXPECT_TRUE(saw(Feedback::STATUS_TRACKING));  // before it left
  ASSERT_TRUE(streaming(streamer_.load()->steps.load() + 5));
  const auto twist = streamer_.load()->last_twist();
  EXPECT_NEAR(twist(0), 0.2, 1e-6);
  EXPECT_NEAR(twist(2), 0.0, 1e-6);

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, StreamHaltedTooLongIsUnreachableAndTheArmStops)
{
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(5));
  streamer_.load()->step_code = StreamStatus::Code::HALTED;
  const auto halted_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(wait(result));
  EXPECT_GE(std::chrono::steady_clock::now() - halted_at, 250ms);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->outcome.code, Outcome::UNREACHABLE);
  EXPECT_NE(result.get().result->outcome.message.find("halted"), std::string::npos);
  EXPECT_GE(halts(), 1);
}

TEST_F(FollowContract, ShortHaltIsRiddenOut)
{
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(5));
  streamer_.load()->step_code = StreamStatus::Code::HALTED;
  std::this_thread::sleep_for(100ms);
  // Sent as soon as it changed, and the change back too.
  EXPECT_EQ(status_.load(), Feedback::STATUS_HALTED);
  streamer_.load()->step_code = StreamStatus::Code::OK;
  std::this_thread::sleep_for(500ms);                           // longer than the halt timeout
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);  // still following
  EXPECT_EQ(status_.load(), Feedback::STATUS_TRACKING);

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, StreamThatCrawlsWithoutHaltingIsUnreachableAndTheArmStops)
{
  // Servo near a singularity: SLOWED in every cycle, never HALTED, so the halt watchdog does
  // not fire. The fake TCP does not move while 0.125 m/s is commanded: the stall watchdog
  // ends the goal after window + timeout (1.3 s here).
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(5));
  streamer_.load()->step_code = StreamStatus::Code::SLOWED;
  const auto slowed_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(wait(result));
  EXPECT_GE(std::chrono::steady_clock::now() - slowed_at, 1000ms);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->outcome.code, Outcome::UNREACHABLE);
  EXPECT_NE(result.get().result->outcome.message.find("commanded"), std::string::npos);
  EXPECT_GE(halts(), 1);
}

TEST_F(FollowContract, TcpOnTheGoalIsNotAStall)
{
  // The goal is the TCP itself: nothing to command, so a TCP at rest is fine however long.
  start_follow();
  auto handle = send_follow(follow_goal("/at_tcp"));
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(5));
  std::this_thread::sleep_for(2000ms);                          // longer than window + timeout
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);  // still following

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, HaltedOutranksOutsideTheWorkspace)
{
  // Both hold at once: the goal is above the box and the stream halts. The status is the one
  // that matters most to the client: the arm stands (HALTED), not only holds (OUTSIDE).
  start_follow();
  auto handle = send_follow(follow_goal("/high"));
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(5));
  ASSERT_TRUE(wait_until([this] { return status_.load() == Feedback::STATUS_OUTSIDE_WORKSPACE; }));
  streamer_.load()->step_code = StreamStatus::Code::HALTED;
  ASSERT_TRUE(wait_until([this] { return status_.load() == Feedback::STATUS_HALTED; }));
  streamer_.load()->step_code = StreamStatus::Code::OK;
  ASSERT_TRUE(wait_until([this] { return status_.load() == Feedback::STATUS_OUTSIDE_WORKSPACE; }));

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, NewGoalReplacesFollow)
{
  start_follow();
  move_group_fake_->trajectory_duration = 0.3;
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(5));

  auto joints = send<MoveToJoints>(joints_client_, joints_goal());
  auto joints_result = joints_client_->async_get_result(joints);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
  EXPECT_EQ(result.get().result->outcome.message, "replaced by a newer goal");
  EXPECT_GE(halts(), 1);
  ASSERT_TRUE(wait(joints_result));
  EXPECT_EQ(joints_result.get().result->outcome.code, Outcome::OK);
}

TEST_F(FollowContract, OldTcpPoseBrakesAndHoldsThenFollowingRampsBackIn)
{
  moving_tcp_ = true;
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));
  EXPECT_NEAR(streamer_.load()->last_twist()(0), 0.2, 1e-6);

  // The TCP pose stops updating (a lost TF sample): after 0.1 s the arm brakes and holds; no
  // more commands from the follow law.
  freeze_tcp_ = true;
  ASSERT_TRUE(wait_until([this] { return status_.load() == Feedback::STATUS_TCP_STALE; }));
  const int halts_then = halts();
  const int steps_then = steps();
  std::this_thread::sleep_for(200ms);
  EXPECT_GT(halts(), halts_then);
  EXPECT_EQ(steps(), steps_then);
  ASSERT_EQ(result.wait_for(0s), std::future_status::timeout);  // holding, not ended

  // Fresh again: following resumes, ramped back in from 0 over follow_tcp_resume (0.3 s).
  freeze_tcp_ = false;
  ASSERT_TRUE(wait_until([this] { return status_.load() == Feedback::STATUS_TRACKING; }));
  ASSERT_TRUE(wait_until([this, steps_then] { return steps() > steps_then; }));
  EXPECT_LT(streamer_.load()->last_twist()(0), 0.15);
  ASSERT_TRUE(wait_until([this] { return streamer_.load()->last_twist()(0) > 0.2 - 1e-6; }, 1s));

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, TcpPoseOldTooLongIsExecutionFailedAndTheArmStops)
{
  moving_tcp_ = true;
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(10));

  freeze_tcp_ = true;
  const auto frozen_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(wait(result));
  // Stale after 0.1 s, ended 0.6 s later (follow_tcp_lost_timeout of the fixture).
  EXPECT_GE(std::chrono::steady_clock::now() - frozen_at, 650ms);
  EXPECT_TRUE(saw(Feedback::STATUS_TCP_STALE));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_NE(result.get().result->outcome.message.find("TCP pose"), std::string::npos);
  EXPECT_GE(halts(), 1);
}

TEST_F(FollowContract, GoalStartsOnlyFromAFreshTcpPose)
{
  moving_tcp_ = true;
  start_follow();
  freeze_tcp_ = true;
  std::this_thread::sleep_for(150ms);  // the TCP pose is older than 0.1 s now
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(starts(), 0);  // waiting, the arm not commanded
  freeze_tcp_ = false;
  ASSERT_TRUE(streaming(5));
  EXPECT_EQ(starts(), 1);
  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);

  // A pose that never becomes fresh: EXECUTION_FAILED after follow_tcp_lost_timeout, the arm
  // never commanded.
  freeze_tcp_ = true;
  std::this_thread::sleep_for(150ms);
  const auto stale = run<Follow>(follow_client_, follow_goal());
  EXPECT_EQ(stale.result->outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_NE(stale.result->outcome.message.find("TCP pose"), std::string::npos);
  EXPECT_EQ(starts(), 1);
}

TEST_F(FollowContract, TcpFromTheJointStatesSteersByForwardKinematics)
{
  tcp_from_joints_ = true;
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(20));
  // The kinematics puts the TCP at x 0.3 (joint 1 at 0), 10 cm before /goal: 2.0 1/s x 0.1 m.
  // TF puts it at x 0.0, which would give 0.8 m/s.
  EXPECT_NEAR(streamer_.load()->last_twist()(0), 0.2, 1e-6);

  // The joints move the TCP to x 0.35: the command follows them.
  joints_->q1 = 0.5;
  ASSERT_TRUE(
    wait_until([this] { return std::abs(streamer_.load()->last_twist()(0) - 0.1) < 1e-6; }));

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, TcpAgeComesFromTheJointStateStamps)
{
  tcp_from_joints_ = true;
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(10));

  // The joint states keep arriving, but they were measured 0.15 s ago: older than
  // follow_tcp_timeout (0.1 s). The arm brakes and holds; no more commands from the follow law.
  joints_->age = 0.15;
  ASSERT_TRUE(wait_until([this] { return status_.load() == Feedback::STATUS_TCP_STALE; }));
  const int halts_then = halts();
  const int steps_then = steps();
  std::this_thread::sleep_for(150ms);
  EXPECT_GT(halts(), halts_then);
  EXPECT_EQ(steps(), steps_then);
  ASSERT_EQ(result.wait_for(0s), std::future_status::timeout);  // holding, not ended

  // Fresh stamps again: following resumes.
  joints_->age = 0.0;
  ASSERT_TRUE(wait_until([this] { return status_.load() == Feedback::STATUS_TRACKING; }));
  ASSERT_TRUE(wait_until([this, steps_then] { return steps() > steps_then; }));

  follow_client_->async_cancel_goal(handle);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::CANCELLED);
}

TEST_F(FollowContract, JointStatesThatStopEndTheGoalNamingTheirTopic)
{
  tcp_from_joints_ = true;
  start_follow();
  auto handle = send_follow(follow_goal());
  auto result = follow_client_->async_get_result(handle);
  ASSERT_TRUE(streaming(10));

  joints_->frozen = true;
  ASSERT_TRUE(wait(result));
  // Stale after 0.1 s, ended 0.6 s later (follow_tcp_lost_timeout of the fixture).
  EXPECT_TRUE(saw(Feedback::STATUS_TCP_STALE));
  EXPECT_EQ(result.get().result->outcome.code, Outcome::EXECUTION_FAILED);
  const std::string & message = result.get().result->outcome.message;
  EXPECT_NE(message.find("TCP pose"), std::string::npos) << message;
  EXPECT_NE(message.find("/fer/joint_states"), std::string::npos) << message;
  EXPECT_GE(halts(), 1);
}

TEST_F(FollowContract, TcpPoseIsPublishedFromTheJointStatesAtMostAtItsRate)
{
  tcp_from_joints_ = true;
  extra_parameters_.emplace_back("follow_tcp_pose_rate", 50.0);  // the joints come at 100 Hz
  start_follow();
  std::mutex mutex;
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  auto subscription = fakes_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/motion/tcp_pose", rclcpp::SensorDataQoS(),
    [&mutex, &poses](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
    {
      std::lock_guard<std::mutex> lock(mutex);
      poses.push_back(*msg);
    });
  joints_->q1 = 0.5;    // kinematics: x 0.35
  joints_->age = 0.05;  // measured 50 ms before it is sent
  std::this_thread::sleep_for(300ms);
  {
    std::lock_guard<std::mutex> lock(mutex);
    poses.clear();
  }
  std::this_thread::sleep_for(1s);
  std::lock_guard<std::mutex> lock(mutex);
  // 50 Hz of the 100 Hz joint states, without a Follow goal.
  EXPECT_GE(poses.size(), 35u);
  EXPECT_LE(poses.size(), 60u);
  ASSERT_FALSE(poses.empty());
  const auto & last = poses.back();
  EXPECT_EQ(last.header.frame_id, "base");
  EXPECT_NEAR(last.pose.position.x, 0.35, 1e-9);
  EXPECT_NEAR(last.pose.position.z, 0.5, 1e-9);
  EXPECT_NEAR(last.pose.orientation.w, 1.0, 1e-9);
  // Stamped like the joint state: when the robot was read, not when the pose was sent.
  const double age = (fakes_->now() - rclcpp::Time(last.header.stamp)).seconds();
  EXPECT_GE(age, 0.045);
  EXPECT_LT(age, 0.2);
}

TEST_F(FollowContract, TcpSourceIsCheckedAtStartup)
{
  rclcpp::init(0, nullptr);
  const auto server_with = [](
                             const std::string & name, const std::string & source,
                             MotionServer::KinematicsFactory make_kinematics, double rate = 200.0)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"follow_tcp_source", source}, {"follow_tcp_pose_rate", rate}});
    auto node = std::make_shared<rclcpp::Node>(name, options);
    auto group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    WorldModelClient world_model(node, group);
    MoveGroupClient move_group(node, group);
    MotionServer server(node, world_model, move_group, nullptr, group, {}, make_kinematics);
  };
  const MotionServer::KinematicsFactory fake = []
  { return MotionServer::TcpKinematics(fake_kinematics); };

  EXPECT_THROW(server_with("unknown_source", "encoders", fake), std::invalid_argument);
  // joints, but the server was given no robot model to compute the TCP with.
  EXPECT_THROW(server_with("joints_without_model", "joints", {}), std::invalid_argument);
  EXPECT_THROW(server_with("negative_rate", "joints", fake, -1.0), std::invalid_argument);
  EXPECT_NO_THROW(server_with("joints_with_model", "joints", fake));
  EXPECT_NO_THROW(server_with("tf_default", "tf", {}));
}

}  // namespace fer_moveit
