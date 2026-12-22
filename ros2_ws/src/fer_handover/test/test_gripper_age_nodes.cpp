// handover_settled and handover_target (the real executables, started by
// gripper_age_nodes_test.launch.py) against an old gripper pose. This binary publishes the
// hand (/hand_estimator/odometry, 100 Hz) and the gripper, fresh or stalled (nothing sent: the
// nodes keep the last pose, which ages as after a lost sample), on the source the nodes read
// (environment GRIPPER_SOURCE): TF base -> fer_hand_tcp (tf, default) or the motion server's
// /motion/tcp_pose (topic), and only there,
// and stands in for the motion server whose workspace parameters handover_target reads. It also
// sets handover_settled's offset while it runs, and moves the hand to see which velocity
// handover_target sends.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

using namespace std::chrono_literals;

namespace
{

struct Point
{
  double x, y, z;
};

double distance(const Point & a, const Point & b)
{
  return std::sqrt(
    (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

/// The motion server's workspace parameters, as handover_target reads them.
class FakeMotionServer : public rclcpp::Node
{
public:
  FakeMotionServer() : rclcpp::Node("fake_motion_server")
  {
    declare_parameter("follow_workspace_min", std::vector<double>{0.0, -0.5, 0.0});
    declare_parameter("follow_workspace_max", std::vector<double>{1.0, 0.5, 1.0});
    declare_parameter("follow_workspace_reach_center", std::vector<double>{0.0, 0.0, 0.333});
    declare_parameter("follow_workspace_reach_radius", 0.9);
  }
};

/// Hand and gripper source; records what the two nodes publish.
class Driver : public rclcpp::Node
{
public:
  struct TargetSample
  {
    double t;  // receipt, this node's clock
    Point position;
    double speed;
  };

  Driver() : rclcpp::Node("gripper_age_driver"), broadcaster_(*this)
  {
    const char * source = std::getenv("GRIPPER_SOURCE");
    gripper_on_topic_ = source != nullptr && std::string(source) == "topic";
    if (gripper_on_topic_)
    {
      gripper_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/motion/tcp_pose", 10);
    }
    hand_pub_ = create_publisher<nav_msgs::msg::Odometry>("/hand_estimator/odometry", 20);
    release_sub_ = create_subscription<std_msgs::msg::Header>(
      "/handover/release", 10,
      [this](std_msgs::msg::Header::ConstSharedPtr)
      {
        std::lock_guard<std::mutex> lock(mutex_);
        releases_.push_back(now().seconds());
      });
    target_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/handover_target/odometry", 50,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg)
      {
        const auto & p = msg->pose.pose.position;
        const auto & v = msg->twist.twist.linear;
        std::lock_guard<std::mutex> lock(mutex_);
        targets_.push_back(
          {now().seconds(), {p.x, p.y, p.z}, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z)});
      });
    reset_client_ = create_client<std_srvs::srv::Trigger>("/handover_settled/reset");
    settled_parameters_ =
      std::make_shared<rclcpp::AsyncParametersClient>(this, "/handover_settled");
    timer_ = create_wall_timer(10ms, [this] { tick(); });
  }

  void set_gripper_fresh(bool fresh)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gripper_fresh_ = fresh;
  }

  void set_hand(const Point & p)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    hand_ = p;
  }

  /// Move the hand along x with \p velocity (m/s) for \p steps samples of 10 ms, then hold it.
  void move_hand(double velocity, int steps)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    velocity_ = velocity;
    steps_ = steps;
  }

  std::vector<double> releases()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return releases_;
  }

  std::vector<TargetSample> targets()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return targets_;
  }

  /// Re-arm handover_settled and restart its streak; false if the service did not answer.
  bool reset_settled()
  {
    if (!reset_client_->wait_for_service(20s))
    {
      return false;
    }
    auto future =
      reset_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    return future.wait_for(5s) == std::future_status::ready && future.get()->success;
  }

  /// Set handover_settled's offset; true if it took it.
  bool set_settled_offset(const std::vector<double> & offset)
  {
    auto future =
      settled_parameters_->set_parameters_atomically({rclcpp::Parameter("offset", offset)});
    return future.wait_for(5s) == std::future_status::ready && future.get().successful;
  }

  static constexpr Point kHand{0.5, 0.0, 0.3};

private:
  void tick()
  {
    Point hand, gripper;
    bool fresh = false;
    double velocity = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (steps_ > 0)
      {
        --steps_;
        velocity = velocity_;
        hand_.x += velocity * 0.01;
      }
      hand = hand_;
      gripper = gripper_;
      fresh = gripper_fresh_;
    }
    const rclcpp::Time stamp = now();
    if (fresh && gripper_on_topic_)
    {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = stamp;
      pose.header.frame_id = "base";
      pose.pose.position.x = gripper.x;
      pose.pose.position.y = gripper.y;
      pose.pose.position.z = gripper.z;
      pose.pose.orientation.w = 1.0;
      gripper_pub_->publish(pose);
    }
    else if (fresh)
    {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = "base";
      tf.child_frame_id = "fer_hand_tcp";
      tf.transform.translation.x = gripper.x;
      tf.transform.translation.y = gripper.y;
      tf.transform.translation.z = gripper.z;
      tf.transform.rotation.w = 1.0;
      broadcaster_.sendTransform(tf);
    }
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = "base";
    odometry.child_frame_id = "hand";
    odometry.pose.pose.position.x = hand.x;
    odometry.pose.pose.position.y = hand.y;
    odometry.pose.pose.position.z = hand.z;
    odometry.pose.pose.orientation.w = 1.0;
    odometry.twist.twist.linear.x = velocity;
    hand_pub_->publish(odometry);
  }

  std::mutex mutex_;
  Point hand_{kHand};
  Point gripper_{kHand};  // the gripper at the hand's goal point (offset 0): success once still
  bool gripper_fresh_{true};
  double velocity_{0.0};  // m/s, along x
  int steps_{0};          // samples left to move
  std::vector<double> releases_;
  std::vector<TargetSample> targets_;
  tf2_ros::TransformBroadcaster broadcaster_;
  bool gripper_on_topic_{false};  // GRIPPER_SOURCE=topic: /motion/tcp_pose instead of TF
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr gripper_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr hand_pub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr release_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr target_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  std::shared_ptr<rclcpp::AsyncParametersClient> settled_parameters_;
  rclcpp::TimerBase::SharedPtr timer_;
};

std::shared_ptr<Driver> driver;

class GripperAgeNodes : public ::testing::Test
{
protected:
  void SetUp() override
  {
    driver->set_hand(Driver::kHand);
    driver->set_gripper_fresh(true);
    // handover_target publishes once it has read the workspace.
    const auto until = std::chrono::steady_clock::now() + 30s;
    while (driver->targets().empty() && std::chrono::steady_clock::now() < until)
    {
      std::this_thread::sleep_for(50ms);
    }
    ASSERT_FALSE(driver->targets().empty()) << "no target from handover_target";
    std::this_thread::sleep_for(200ms);  // fresh poses in both listeners
    reset_t_ = driver->now().seconds();
    ASSERT_TRUE(driver->reset_settled()) << "handover_settled/reset did not answer";
    // A release sent before the reset can arrive after it: count only from 0.1 s on, well before
    // the hold of 0.3 s can end again.
    std::this_thread::sleep_for(100ms);
    count_from_ = reset_t_ + 0.1;
  }

  double reset_t_{0.0};
  double count_from_{0.0};

  static std::size_t count_after(const std::vector<double> & times, double t)
  {
    std::size_t n = 0;
    for (const double x : times)
    {
      n += x > t ? 1 : 0;
    }
    return n;
  }
};

TEST_F(GripperAgeNodes, FreshPoseReleasesAfterTheHold)
{
  std::this_thread::sleep_for(1500ms);
  const auto releases = driver->releases();
  ASSERT_EQ(count_after(releases, count_from_), 1u);
  EXPECT_GE(releases.back() - reset_t_, 0.25);  // hold 0.3 s on samples after the reset
}

TEST_F(GripperAgeNodes, StalledPoseInTheHoldGivesNoReleaseFreshAgainNeedsAFullHold)
{
  // 0.1 s of the 0.3 s hold on fresh poses (SetUp), then the pose stalls: the frozen pose still
  // shows the gripper at the still hand, so without the check the hold would end in the stall.
  driver->set_gripper_fresh(false);
  std::this_thread::sleep_for(800ms);
  EXPECT_EQ(count_after(driver->releases(), count_from_), 0u)
    << "released on a stalled gripper pose";
  const double fresh = driver->now().seconds();
  driver->set_gripper_fresh(true);
  std::this_thread::sleep_for(1200ms);
  const auto releases = driver->releases();
  ASSERT_EQ(count_after(releases, count_from_), 1u) << "no release once the pose was fresh again";
  EXPECT_GE(releases.back() - fresh, 0.25) << "the hold did not start again";
}

TEST_F(GripperAgeNodes, TargetHoldsStillWhileThePoseIsOldThenFollowsTheHandAgain)
{
  driver->set_gripper_fresh(false);
  std::this_thread::sleep_for(300ms);  // stale in handover_target
  const Point moved{Driver::kHand.x, Driver::kHand.y, Driver::kHand.z + 0.05};
  const double hand_moved = driver->now().seconds();
  driver->set_hand(moved);  // up, along the base axis: no retreat rule
  std::this_thread::sleep_for(500ms);
  const double fresh = driver->now().seconds();
  driver->set_gripper_fresh(true);
  std::this_thread::sleep_for(1000ms);

  std::vector<Driver::TargetSample> held, after;
  for (const auto & s : driver->targets())
  {
    if (s.t > hand_moved + 0.05 && s.t < fresh)
    {
      held.push_back(s);
    }
    else if (s.t > fresh + 0.7)
    {
      after.push_back(s);
    }
  }
  // Still published (Follow sees no lost target), at the point before the hand moved, still.
  ASSERT_GT(held.size(), 20u);
  for (const auto & s : held)
  {
    EXPECT_LT(distance(s.position, Driver::kHand), 1e-3);
    EXPECT_EQ(s.speed, 0.0);
  }
  ASSERT_FALSE(after.empty());
  EXPECT_LT(distance(after.back().position, moved), 5e-3) << "the target did not follow again";
}

TEST_F(GripperAgeNodes, NoVelocityIsSentWhileTheHandPullsAway)
{
  const auto top_speed = [](double from)
  {
    double top = 0.0;
    for (const auto & s : driver->targets())
    {
      top = s.t > from ? std::max(top, s.speed) : top;
    }
    return top;
  };
  // Away for 0.06 s, less than retreat_hold: the target follows, without a velocity.
  const double away = driver->now().seconds();
  driver->move_hand(0.3, 6);
  std::this_thread::sleep_for(300ms);
  EXPECT_NEAR(driver->targets().back().position.x, Driver::kHand.x + 0.018, 1e-3);
  EXPECT_EQ(top_speed(away), 0.0);
  // Towards the robot the velocity is sent.
  const double back = driver->now().seconds();
  driver->move_hand(-0.3, 6);
  std::this_thread::sleep_for(300ms);
  EXPECT_NEAR(driver->targets().back().position.x, Driver::kHand.x, 1e-3);
  EXPECT_GT(top_speed(back), 0.1);
}

TEST_F(GripperAgeNodes, ANewOffsetCountsFromTheNextSampleAndAWrongOneIsRefused)
{
  EXPECT_FALSE(driver->set_settled_offset({0.0, 0.1}));
  // The gripper is at the hand: with a 10 cm offset that is no success.
  ASSERT_TRUE(driver->set_settled_offset({0.0, 0.0, 0.1}));
  ASSERT_TRUE(driver->reset_settled());
  std::this_thread::sleep_for(100ms);
  const double wrong_offset = driver->now().seconds();
  std::this_thread::sleep_for(1000ms);
  EXPECT_EQ(count_after(driver->releases(), wrong_offset), 0u);
  ASSERT_TRUE(driver->set_settled_offset({0.0, 0.0, 0.0}));
  std::this_thread::sleep_for(1200ms);
  EXPECT_EQ(count_after(driver->releases(), wrong_offset), 1u);
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  driver = std::make_shared<Driver>();
  auto server = std::make_shared<FakeMotionServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(server);
  std::thread spin([&executor] { executor.spin(); });
  const int result = RUN_ALL_TESTS();
  executor.cancel();
  spin.join();
  driver.reset();
  rclcpp::shutdown();
  return result;
}
