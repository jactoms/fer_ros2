// handover_target: the frame Follow follows during a handover (anticipation v1, core/target_provider).
//
// Reads the estimated hand (hand_estimator's ~/pose and ~/twist, paired by stamp) and the gripper
// (TF <reference_frame> -> <gripper_frame>; its velocity by finite difference, low-pass), and
// publishes, stamped with the hand sample's stamp:
//   TF <reference_frame> -> <output_frame>   the target (hand blended with the predicted hand by
//                                             distance; frozen while the hand retreats)
//   ~/state  std_msgs/Float64MultiArray  [t, mode (0 tracking, 1 stopped, 2 resuming),
//                                         reason (0 none, 1 retreat, 2 leaving), weight,
//                                         distance, radial_speed, horizon, gate,
//                                         reach_confidence, reach_progress, lead,
//                                         still_probability (NaN: none), away_speed]
// Anticipation v2 (optional, see core/target_provider): look-ahead from the time to reach, the
// certainty gate (velocity covariance from ~/twist, still probability from the estimator's
// ~/motion when it runs the IMM), reach-end prediction, standoff, workspace clip, smoothing.
// Nothing is published while no new hand sample arrives, so Follow's staleness check sees a
// tracker dropout as on the hand itself. Mode changes are logged.

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "fer_handover/core/target_provider.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace fer_handover
{

namespace
{

const char * mode_name(TargetMode mode);

const char * mode_name(TargetMode mode, TargetMode before)
{
  if (mode == TargetMode::TRACKING && before != TargetMode::RESUMING)
  {
    return "tracking (released: the hand left the workspace, Follow holds)";
  }
  return mode_name(mode);
}

const char * mode_name(TargetMode mode)
{
  switch (mode)
  {
    case TargetMode::TRACKING:
      return "tracking";
    case TargetMode::STOPPED:
      return "stopped";
    case TargetMode::RESUMING:
      return "resuming";
  }
  return "?";
}

const char * reason_name(StopReason reason)
{
  switch (reason)
  {
    case StopReason::NONE:
      return "";
    case StopReason::RETREAT:
      return " (hand retreating)";
    case StopReason::LEAVING:
      return " (hand predicted to leave the workspace)";
  }
  return "";
}

Eigen::Vector3d vector3(const std::vector<double> & v, const std::string & name)
{
  if (v.size() != 3)
  {
    throw std::invalid_argument("handover_target: " + name + " needs 3 values");
  }
  return {v[0], v[1], v[2]};
}

}  // namespace

class HandoverTarget : public rclcpp::Node
{
public:
  HandoverTarget()
  : rclcpp::Node("handover_target"),
    reference_(declare_parameter("reference_frame", std::string("base"))),
    gripper_frame_(declare_parameter("gripper_frame", std::string("fer_hand_tcp"))),
    output_(declare_parameter("output_frame", std::string("handover_target"))),
    gripper_time_constant_(declare_parameter("gripper_velocity_time_constant", 0.05)),
    provider_(read_settings()),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    broadcaster_(*this)
  {
    if (!(gripper_time_constant_ >= 0.0))
    {
      throw std::invalid_argument("handover_target: gripper_velocity_time_constant must be >= 0");
    }
    const auto pose_topic = declare_parameter("pose_topic", std::string("/hand_estimator/pose"));
    const auto twist_topic = declare_parameter("twist_topic", std::string("/hand_estimator/twist"));
    const auto motion_topic =
      declare_parameter("motion_topic", std::string("/hand_estimator/motion"));
    motion_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      motion_topic, 20,
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg)
      {
        if (msg->data.size() >= 2)
        {
          motion_t_ = msg->data[0];
          still_ = msg->data[1];
        }
      });
    state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/state", 50);
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_topic, 20,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
      {
        pose_ = msg;
        pair();
      });
    twist_sub_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      twist_topic, 20,
      [this](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr msg)
      {
        twist_ = msg;
        pair();
      });
    const TargetSettings & s = provider_.settings();
    RCLCPP_INFO(
      get_logger(),
      "handover_target: %s + %s -> %s in %s, gripper %s; blend %.2f-%.2f m (horizon %.2f s, lead "
      "<= %.2f m); stop on retreat > %.2f m/s or leaving the workspace within %.2f s (for "
      "%.2f s); offset [%.3f %.3f %.3f]",
      pose_topic.c_str(), twist_topic.c_str(), output_.c_str(), reference_.c_str(),
      gripper_frame_.c_str(), s.near, s.far, s.horizon, s.max_lead, s.retreat_speed,
      s.leave_horizon, s.retreat_hold, s.offset.x(), s.offset.y(), s.offset.z());
    RCLCPP_INFO(
      get_logger(),
      "handover_target v2: reach horizon %s (delay %.2f s, %.2f m/s, <= %.2f s); gate speed "
      "%.2f-%.2f m/s, uncertainty %.2f, still probability %s; reach prediction %s (near %s); "
      "standoff "
      "%.3f m; workspace clip %s; smoothing %.2f m/s %.2f m/s2; lead <= %.2f m, cv look-ahead <= "
      "%.2f s; retreat reference %s; workspace reach radius %.2f m",
      s.reach_horizon ? "on" : "off", s.delay, s.reach_speed, s.horizon_max, s.gate_speed_low,
      s.gate_speed_high, s.gate_uncertainty, s.use_still_probability ? "on" : "off",
      s.reach_prediction ? "on" : "off", s.reach_prediction_near ? "on" : "off", s.standoff,
      s.clip_to_workspace ? "on" : "off", s.target_max_speed, s.target_max_acceleration, s.max_lead,
      s.cv_horizon_max,
      s.retreat_reference == RetreatReference::BASE          ? "base axis (v1)"
      : s.retreat_reference == RetreatReference::REACH_START ? "reach start"
                                                             : "person direction",
      s.workspace_reach_radius);
  }

private:
  TargetSettings read_settings()
  {
    TargetSettings s;
    s.horizon = declare_parameter("horizon", s.horizon);
    s.max_lead = declare_parameter("max_lead", s.max_lead);
    s.near = declare_parameter("near", s.near);
    s.far = declare_parameter("far", s.far);
    s.blend_rate = declare_parameter("blend_rate", s.blend_rate);
    s.retreat_speed = declare_parameter("retreat_speed", s.retreat_speed);
    s.retreat_hold = declare_parameter("retreat_hold", s.retreat_hold);
    s.leave_horizon = declare_parameter("leave_horizon", s.leave_horizon);
    s.leave_speed = declare_parameter("leave_speed", s.leave_speed);
    s.workspace_min = vector3(
      declare_parameter("workspace_min", std::vector<double>{0.25, -0.30, 0.25}), "workspace_min");
    s.workspace_max = vector3(
      declare_parameter("workspace_max", std::vector<double>{0.60, 0.30, 0.50}), "workspace_max");
    s.workspace_reach_center = vector3(
      declare_parameter("workspace_reach_center", std::vector<double>{0.0, 0.0, 0.123}),
      "workspace_reach_center");
    s.workspace_reach_radius =
      declare_parameter("workspace_reach_radius", s.workspace_reach_radius);
    s.freeze_lead = declare_parameter("freeze_lead", s.freeze_lead);
    s.release_margin = declare_parameter("release_margin", s.release_margin);
    s.resume_distance = declare_parameter("resume_distance", s.resume_distance);
    s.resume_hold = declare_parameter("resume_hold", s.resume_hold);
    s.resume_rate = declare_parameter("resume_rate", s.resume_rate);
    s.offset = vector3(declare_parameter("offset", std::vector<double>{0.0, 0.0, 0.0}), "offset");
    s.reach_horizon = declare_parameter("reach_horizon", s.reach_horizon);
    s.delay = declare_parameter("delay", s.delay);
    s.reach_speed = declare_parameter("reach_speed", s.reach_speed);
    s.horizon_max = declare_parameter("horizon_max", s.horizon_max);
    s.cv_horizon_max = declare_parameter("cv_horizon_max", s.cv_horizon_max);
    s.reach.speed_window = declare_parameter("reach.speed_window", s.reach.speed_window);
    s.gate_speed_low = declare_parameter("gate_speed_low", s.gate_speed_low);
    s.gate_speed_high = declare_parameter("gate_speed_high", s.gate_speed_high);
    s.gate_uncertainty = declare_parameter("gate_uncertainty", s.gate_uncertainty);
    s.use_still_probability = declare_parameter("use_still_probability", s.use_still_probability);
    s.reach_prediction = declare_parameter("reach_prediction", s.reach_prediction);
    s.reach_prediction_near = declare_parameter("reach_prediction_near", s.reach_prediction_near);
    s.reach.onset_speed = declare_parameter("reach.onset_speed", s.reach.onset_speed);
    s.reach.stop_speed = declare_parameter("reach.stop_speed", s.reach.stop_speed);
    s.reach.stop_hold = declare_parameter("reach.stop_hold", s.reach.stop_hold);
    s.reach.min_duration = declare_parameter("reach.min_duration", s.reach.min_duration);
    s.reach.max_duration = declare_parameter("reach.max_duration", s.reach.max_duration);
    s.reach.min_progress = declare_parameter("reach.min_progress", s.reach.min_progress);
    s.reach.full_progress = declare_parameter("reach.full_progress", s.reach.full_progress);
    s.reach.max_residual = declare_parameter("reach.max_residual", s.reach.max_residual);
    s.reach.max_distance = declare_parameter("reach.max_distance", s.reach.max_distance);
    s.standoff = declare_parameter("standoff", s.standoff);
    s.clip_to_workspace = declare_parameter("clip_to_workspace", s.clip_to_workspace);
    s.clip_margin = declare_parameter("clip_margin", s.clip_margin);
    s.target_max_speed = declare_parameter("target_max_speed", s.target_max_speed);
    s.target_max_acceleration =
      declare_parameter("target_max_acceleration", s.target_max_acceleration);
    const std::string reference = declare_parameter("retreat_reference", std::string("base"));
    if (reference == "base")
    {
      s.retreat_reference = RetreatReference::BASE;
    }
    else if (reference == "reach_start")
    {
      s.retreat_reference = RetreatReference::REACH_START;
    }
    else if (reference == "person")
    {
      s.retreat_reference = RetreatReference::PERSON;
    }
    else
    {
      throw std::invalid_argument(
        "handover_target: retreat_reference must be base, reach_start or person");
    }
    s.person_direction = vector3(
      declare_parameter("person_direction", std::vector<double>{1.0, 0.0, 0.0}),
      "person_direction");
    s.validate();
    return s;
  }

  /// Gripper position and velocity from TF; false while it is not available.
  bool gripper(Eigen::Vector3d & position, Eigen::Vector3d & velocity)
  {
    geometry_msgs::msg::TransformStamped tr;
    try
    {
      tr = tf_buffer_.lookupTransform(reference_, gripper_frame_, tf2::TimePointZero);
    }
    catch (const tf2::TransformException & e)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "handover_target: no gripper frame yet: %s", e.what());
      return false;
    }
    const double t = rclcpp::Time(tr.header.stamp).seconds();
    const Eigen::Vector3d p(
      tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z);
    if (gripper_t_ && t > *gripper_t_)
    {
      const double dt = t - *gripper_t_;
      const double a = dt / (gripper_time_constant_ + dt);
      gripper_v_ += a * ((p - gripper_p_) / dt - gripper_v_);
    }
    if (!gripper_t_ || t > *gripper_t_)
    {
      gripper_t_ = t;
      gripper_p_ = p;
    }
    position = p;
    velocity = gripper_v_;
    return true;
  }

  /// Step once per hand sample, when its pose and twist (same stamp) have both arrived.
  void pair()
  {
    if (!pose_ || !twist_ || pose_->header.stamp != twist_->header.stamp)
    {
      return;
    }
    const double t = rclcpp::Time(pose_->header.stamp).seconds();
    if (last_t_ && !(t > *last_t_))
    {
      return;
    }
    Eigen::Vector3d g, gv;
    if (!gripper(g, gv))
    {
      return;
    }
    last_t_ = t;
    HandState hand;
    hand.t = t;
    const auto & p = pose_->pose.pose.position;
    const auto & o = pose_->pose.pose.orientation;
    const auto & v = twist_->twist.twist.linear;
    const auto & w = twist_->twist.twist.angular;
    hand.position = {p.x, p.y, p.z};
    hand.orientation = Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized();
    hand.velocity = {v.x, v.y, v.z};
    hand.angular_velocity = {w.x, w.y, w.z};
    const auto & cov = twist_->twist.covariance;  // 6 x 6 row-major [linear, angular]
    for (int i = 0; i < 3; ++i)
    {
      for (int j = 0; j < 3; ++j)
      {
        hand.velocity_covariance(i, j) = cov[static_cast<std::size_t>(i * 6 + j)];
      }
    }
    if (motion_t_ && std::abs(*motion_t_ - t) < 0.05)
    {
      hand.still_probability = still_;
    }
    const Target target = provider_.update(hand, g, gv);

    if (target.mode != last_mode_)
    {
      RCLCPP_INFO(
        get_logger(), "handover_target: %s%s; hand %.3f m from the gripper, radial %.3f m/s",
        mode_name(target.mode, last_mode_), reason_name(target.reason), target.distance,
        target.radial_speed);
      last_mode_ = target.mode;
    }

    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = pose_->header.stamp;
    out.header.frame_id = reference_;
    out.child_frame_id = output_;
    out.transform.translation.x = target.position.x();
    out.transform.translation.y = target.position.y();
    out.transform.translation.z = target.position.z();
    out.transform.rotation.x = target.orientation.x();
    out.transform.rotation.y = target.orientation.y();
    out.transform.rotation.z = target.orientation.z();
    out.transform.rotation.w = target.orientation.w();
    broadcaster_.sendTransform(out);

    std_msgs::msg::Float64MultiArray state;
    state.data = {
      t,
      static_cast<double>(target.mode),
      static_cast<double>(target.reason),
      target.weight,
      target.distance,
      target.radial_speed,
      target.horizon,
      target.gate,
      target.reach_confidence,
      target.reach_progress,
      target.lead,
      std::isfinite(hand.still_probability) ? hand.still_probability
                                            : std::numeric_limits<double>::quiet_NaN(),
      target.away_speed};
    state_pub_->publish(state);
  }

  std::string reference_, gripper_frame_, output_;
  double gripper_time_constant_;
  TargetProvider provider_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr motion_sub_;
  std::optional<double> motion_t_;
  double still_{0.0};
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose_;
  geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr twist_;
  std::optional<double> last_t_;
  std::optional<double> gripper_t_;
  Eigen::Vector3d gripper_p_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gripper_v_{Eigen::Vector3d::Zero()};
  TargetMode last_mode_{TargetMode::TRACKING};
};

}  // namespace fer_handover

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fer_handover::HandoverTarget>());
  rclcpp::shutdown();
  return 0;
}
