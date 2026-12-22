// handover_settled: reports when the handover has reached its goal (core/settled_detector) and,
// with release_source auto, turns that into the release signal.
//
// Reads the estimated hand (hand_estimator ~/odometry, its pose) and the gripper (gripper_source:
// TF <reference_frame> -> <gripper_frame>, or the motion server's TCP pose on <gripper_topic>, see
// gripper_source.hpp), and publishes:
//   ~/state            std_msgs/Float64MultiArray  [t, settled (0/1), distance, motion, streak]
//   <release_topic>    std_msgs/Header  once per success (release_source auto): stamp = the hand
//                      sample's stamp, frame_id = "auto". With release_source manual nothing is
//                      published here: the release signal comes from outside (a person, a test
//                      driver, later a force sensor), as an injectable black-box signal:
//                      ros2 topic pub --once /handover/release std_msgs/msg/Header "{frame_id: manual}"
// At most one release per handover: after a release the node re-arms by itself once the gripper is
// more than rearm_distance from the hand's goal point (core ReleaseLatch), so consecutive handovers
// need no reset. ~/reset (std_srvs/Trigger) re-arms at once; rearm_distance 0 = only ~/reset.
// An old gripper pose (older than gripper_timeout: a lost TF sample is resent only with the
// next DDS heartbeat, and the lookup returns the old pose meanwhile) could show the gripper at the
// hand while it is elsewhere: no sample counts then, nothing is published, and the success streak
// starts again (a full `hold` on fresh poses) once the pose is at most half of it old.
// offset and offset_turns (the Follow goal's offset and orientation mode) may change while the node
// runs; the success streak then starts again.

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "fer_handover/core/pose_age.hpp"
#include "fer_handover/core/settled_detector.hpp"
#include "gripper_source.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "offset_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace fer_handover
{

class HandoverSettled : public rclcpp::Node
{
public:
  HandoverSettled()
  : rclcpp::Node("handover_settled"),
    reference_(declare_parameter("reference_frame", std::string("base"))),
    gripper_frame_(declare_parameter("gripper_frame", std::string("fer_hand_tcp"))),
    offset_(*this),
    detector_(read_settings()),
    latch_(declare_parameter("rearm_distance", 0.10)),
    gripper_check_(declare_parameter("gripper_timeout", 0.1)),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    gripper_source_(*this, tf_buffer_, reference_, gripper_frame_)
  {
    const std::string source = declare_parameter("release_source", std::string("auto"));
    if (source != "auto" && source != "manual")
    {
      throw std::invalid_argument("handover_settled: release_source must be auto or manual");
    }
    auto_release_ = source == "auto";
    if (!gripper_check_.enabled())
    {
      RCLCPP_WARN(
        get_logger(),
        "NON-DEFAULT handover_settled: gripper_timeout 0, the age check of the gripper pose is "
        "OFF: an old gripper pose can count as success and send the release signal");
    }
    const auto pose_topic =
      declare_parameter("odometry_topic", std::string("/hand_estimator/odometry"));
    const auto release_topic = declare_parameter("release_topic", std::string("/handover/release"));
    state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/state", 50);
    release_pub_ = create_publisher<std_msgs::msg::Header>(release_topic, 10);
    pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      pose_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { step(*msg); });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        detector_.reset();
        latch_.reset();
        response->success = true;
        response->message = "settled detector reset";
      });
    const SettledSettings & s = detector_.settings();
    RCLCPP_INFO(
      get_logger(),
      "handover_settled: %s vs %s; settled = within %.3f m of hand + offset [%.3f %.3f %.3f] %s, "
      "hand moved <= %.3f m, for %.2f s; release source %s on %s, re-armed beyond %.3f m",
      pose_topic.c_str(), gripper_source_.text().c_str(), s.max_distance, s.offset.x(),
      s.offset.y(), s.offset.z(), OffsetParameters::text(offset_.value()), s.max_motion, s.hold,
      source.c_str(), release_topic.c_str(), get_parameter("rearm_distance").as_double());
    if (const double r = get_parameter("rearm_distance").as_double();
        r > 0.0 && r <= s.max_distance)
    {
      throw std::invalid_argument("handover_settled: rearm_distance must be 0 or > max_distance");
    }
    offset_.on_change([this](const Offset & o) { detector_.set_offset(o.vector, o.turns); });
  }

private:
  SettledSettings read_settings()
  {
    SettledSettings s;
    s.max_distance = declare_parameter("max_distance", s.max_distance);
    s.max_motion = declare_parameter("max_motion", s.max_motion);
    s.hold = declare_parameter("hold", s.hold);
    s.offset = offset_.value().vector;
    s.offset_turns = offset_.value().turns;
    s.validate();
    return s;
  }

  void step(const nav_msgs::msg::Odometry & msg)
  {
    Eigen::Vector3d gripper;
    double stamp = 0.0;
    std::string why;
    if (!gripper_source_.latest(gripper, stamp, why))
    {
      return;
    }
    const double age = pose_age(now().seconds(), stamp);
    const bool stale = gripper_check_.update(age);
    if (gripper_check_.changed() && stale)
    {
      RCLCPP_WARN(
        get_logger(),
        "handover_settled: gripper pose (%s) is %.3f s old (limit %.3f s): no success until it "
        "is fresh again",
        gripper_source_.text().c_str(), age, gripper_check_.timeout());
    }
    else if (gripper_check_.changed())
    {
      RCLCPP_INFO(get_logger(), "handover_settled: gripper pose fresh again (%.3f s old)", age);
    }
    if (stale)
    {
      detector_.reset();
      return;
    }
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    const auto & p = msg.pose.pose.position;
    const auto & o = msg.pose.pose.orientation;
    const Settled out = detector_.update(
      t, Eigen::Vector3d(p.x, p.y, p.z), Eigen::Quaterniond(o.w, o.x, o.y, o.z), gripper);
    std_msgs::msg::Float64MultiArray state;
    state.data = {t, out.settled ? 1.0 : 0.0, out.distance, out.motion, out.streak};
    state_pub_->publish(state);
    const bool was_armed = latch_.armed();
    const bool release_now = latch_.update(out);
    if (!was_armed && latch_.armed())
    {
      RCLCPP_INFO(
        get_logger(), "handover_settled: re-armed (gripper %.0f mm from the goal)",
        out.distance * 1000.0);
    }
    if (out.rising)
    {
      RCLCPP_INFO(
        get_logger(),
        "handover_settled: settled (gripper %.1f mm from the goal, hand moved %.1f mm)",
        out.distance * 1000.0, out.motion * 1000.0);
    }
    if (release_now && auto_release_)
    {
      std_msgs::msg::Header release;
      release.stamp = msg.header.stamp;
      release.frame_id = "auto";
      release_pub_->publish(release);
      RCLCPP_INFO(get_logger(), "handover_settled: release signal sent (auto)");
    }
  }

  std::string reference_, gripper_frame_;
  OffsetParameters offset_;  // before detector_, whose settings need it
  SettledDetector detector_;
  ReleaseLatch latch_;
  PoseAgeCheck gripper_check_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  GripperSource gripper_source_;  // after tf_buffer_, which it reads
  bool auto_release_{true};
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr release_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
};

}  // namespace fer_handover

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fer_handover::HandoverSettled>());
  rclcpp::shutdown();
  return 0;
}
