#pragma once

#include <Eigen/Dense>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.hpp"

namespace fer_handover
{

/// \brief Where a node takes the gripper position from (parameter `gripper_source`):
/// - `tf` (the default): TF <reference_frame> -> <gripper_frame>, as robot_state_publisher
///   publishes it (on the real robot at most 20 Hz);
/// - `topic`: geometry_msgs/PoseStamped on `gripper_topic` in <reference_frame>, the TCP pose the
///   motion server publishes with follow_tcp_source joints (forward kinematics of the 1 kHz joint
///   states, stamped when the robot was read), so the node sees what Follow steers by.
/// Not thread-safe: for a node on a single-threaded executor.
class GripperSource
{
public:
  /// Declares gripper_source and gripper_topic on \p node.
  /// \throws std::invalid_argument for an unknown source or an empty topic.
  GripperSource(
    rclcpp::Node & node, const tf2_ros::Buffer & buffer, std::string reference, std::string frame)
  : node_(node), buffer_(buffer), reference_(std::move(reference)), frame_(std::move(frame))
  {
    const auto source = node_.declare_parameter("gripper_source", std::string("tf"));
    topic_ = node_.declare_parameter("gripper_topic", std::string("/motion/tcp_pose"));
    if (source != "tf" && source != "topic")
    {
      throw std::invalid_argument(
        std::string(node_.get_name()) + ": gripper_source must be tf or topic, got '" + source +
        "'");
    }
    from_topic_ = source == "topic";
    if (!from_topic_)
    {
      text_ = "TF " + reference_ + " -> " + frame_;
      return;
    }
    if (topic_.empty())
    {
      throw std::invalid_argument(std::string(node_.get_name()) + ": gripper_topic is empty");
    }
    text_ = "topic " + topic_;
    subscription_ = node_.create_subscription<geometry_msgs::msg::PoseStamped>(
      topic_, rclcpp::SensorDataQoS(),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { take(*msg); });
  }

  /// \brief The newest gripper position in <reference_frame> and its stamp (s; 0 for a static
  /// transform); false, with the reason in \p why, while there is none.
  bool latest(Eigen::Vector3d & position, double & stamp, std::string & why) const
  {
    if (from_topic_)
    {
      if (!stamp_)
      {
        why = "no pose on " + topic_ + " yet";
        return false;
      }
      position = position_;
      stamp = *stamp_;
      return true;
    }
    try
    {
      const auto tr = buffer_.lookupTransform(reference_, frame_, tf2::TimePointZero);
      const auto & t = tr.transform.translation;
      position = Eigen::Vector3d(t.x, t.y, t.z);
      stamp = rclcpp::Time(tr.header.stamp).seconds();
      return true;
    }
    catch (const tf2::TransformException & e)
    {
      why = e.what();
      return false;
    }
  }

  /// "TF base -> fer_hand_tcp" or "topic /motion/tcp_pose", for messages.
  const std::string & text() const { return text_; }

private:
  void take(const geometry_msgs::msg::PoseStamped & msg)
  {
    if (msg.header.frame_id != reference_)
    {
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000,
        "%s: gripper pose on %s in frame '%s', not '%s': ignored", node_.get_name(), topic_.c_str(),
        msg.header.frame_id.c_str(), reference_.c_str());
      return;
    }
    // An unstamped pose is aged from its arrival: stamp 0 would count as "static, always current".
    double stamp = rclcpp::Time(msg.header.stamp).seconds();
    if (stamp == 0.0)
    {
      stamp = node_.now().seconds();
    }
    if (stamp_ && stamp < *stamp_)
    {
      return;  // older than the one we have
    }
    const auto & p = msg.pose.position;
    position_ = Eigen::Vector3d(p.x, p.y, p.z);
    stamp_ = stamp;
  }

  rclcpp::Node & node_;
  const tf2_ros::Buffer & buffer_;
  std::string reference_, frame_, topic_, text_;
  bool from_topic_{false};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
  std::optional<double> stamp_;
};

}  // namespace fer_handover
