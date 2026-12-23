// handover_target: the frame Follow follows during a handover (anticipation v1, core/target_provider).
//
// Reads the estimated hand (<odometry_topic>, nav_msgs/Odometry: pose and velocity under one
// stamp, the twist in the hand's frame) and the gripper (gripper_source: TF <reference_frame> ->
// <gripper_frame>, or the motion server's TCP pose on <gripper_topic>, see gripper_source.hpp; its
// velocity by finite difference, low-pass), and publishes, stamped with the hand sample's
// stamp:
//   ~/odometry  nav_msgs/Odometry  the target Follow follows (hand blended with the predicted
//               hand by distance; frozen while the hand retreats), with its velocity: 0 while
//               stopped or the hand pulls away, else the difference of the target's positions (low-pass
//               target_velocity_time_constant) and the hand's angular velocity; the twist in the
//               target's frame (child_frame_id <output_frame>)
//   TF <reference_frame> -> <output_frame>   the same target, for RViz
// The workspace box and its reach limit are Follow's: read once at start from the motion server's
// parameters (follow_workspace_min/max, follow_workspace_reach_center/radius of <workspace_from>),
// so the box is defined in one place only. Until they are read, nothing is published.
//   ~/state  std_msgs/Float64MultiArray  [t, mode (0 tracking, 1 stopped, 2 resuming),
//                                         reason (0 none, 1 retreat, 2 leaving, 3 left), weight,
//                                         distance, radial_speed, horizon, gate, lead,
//                                         away_speed]
// Anticipation v2 (optional, see core/target_provider): look-ahead from the time to reach, the
// certainty gate (hand speed, velocity covariance from the odometry), standoff, smoothing.
// Nothing is published while no new hand sample arrives, so Follow's staleness check sees a
// tracker dropout as on the hand itself. With <measurement_topic> set, nothing is published either
// while the newest raw measurement is more than measurement_timeout older than the hand sample:
// an estimator that keeps predicting after the tracker stops (robot_localization) would otherwise
// keep the target fresh, and Follow would never see a lost hand. Mode changes are logged.
// An old gripper pose (older than gripper_timeout: a lost TF sample is resent only with the
// next DDS heartbeat, and the lookup returns the old pose meanwhile) steers neither the blend nor
// a freeze point: the last target is published again, still and with the new stamp, and the
// time counts in no rule (TargetProvider::skip()) until the pose is at most half of it old.
// offset and offset_turns (the Follow goal's offset and orientation mode) may change while the node
// runs, between Follow goals: every rule then starts again.

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "fer_handover/core/pose_age.hpp"
#include "fer_handover/core/target_provider.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "gripper_source.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "offset_parameters.hpp"
#include "rclcpp/parameter_client.hpp"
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
    case StopReason::LEFT:
      return " (hand left the workspace without a stop)";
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
    target_time_constant_(declare_parameter("target_velocity_time_constant", 0.05)),
    offset_(*this),
    settings_(read_settings()),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    broadcaster_(*this),
    gripper_source_(*this, tf_buffer_, reference_, gripper_frame_)
  {
    if (!(gripper_time_constant_ >= 0.0) || !(target_time_constant_ >= 0.0))
    {
      throw std::invalid_argument(
        "handover_target: gripper_ and target_velocity_time_constant must be >= 0");
    }
    const auto odometry_topic =
      declare_parameter("odometry_topic", std::string("/hand_estimator/odometry"));
    gripper_check_ = PoseAgeCheck(declare_parameter("gripper_timeout", 0.1));
    if (!gripper_check_.enabled())
    {
      RCLCPP_WARN(
        get_logger(),
        "NON-DEFAULT handover_target: gripper_timeout 0, the age check of the gripper pose is "
        "OFF: an old gripper pose steers the blend and the stop rules");
    }
    measurement_topic_ = declare_parameter("measurement_topic", std::string(""));
    measurement_timeout_ = declare_parameter("measurement_timeout", 0.08);
    if (!(measurement_timeout_ > 0.0))
    {
      throw std::invalid_argument("handover_target: measurement_timeout must be > 0");
    }
    if (!measurement_topic_.empty())
    {
      measurement_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        measurement_topic_, 50,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
        {
          const double t = rclcpp::Time(msg->header.stamp).seconds();
          if (!measurement_t_ || t > *measurement_t_)
          {
            measurement_t_ = t;
          }
        });
      RCLCPP_INFO(
        get_logger(),
        "handover_target: no target while the newest measurement on %s is more than %.3f s "
        "older than the hand sample",
        measurement_topic_.c_str(), measurement_timeout_);
    }
    state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/state", 50);
    odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odometry", 10);
    hand_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { step(*msg); });
    workspace_from_ = declare_parameter("workspace_from", std::string("/fer_moveit_motion_server"));
    workspace_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, workspace_from_);
    workspace_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { workspace(); });
    const TargetSettings & s = settings_;
    RCLCPP_INFO(
      get_logger(),
      "handover_target: %s -> ~/odometry, TF %s in %s, gripper %s; blend %.2f-%.2f m (horizon "
      "%.2f s, lead <= %.2f m); stop on retreat > %.2f m/s or leaving the workspace within %.2f s "
      "(for %.2f s); offset [%.3f %.3f %.3f] %s; workspace from %s",
      odometry_topic.c_str(), output_.c_str(), reference_.c_str(), gripper_source_.text().c_str(),
      s.near, s.far, s.horizon, s.max_lead, s.retreat_speed, s.leave_horizon, s.retreat_hold,
      s.offset.x(), s.offset.y(), s.offset.z(), OffsetParameters::text(offset_.value()),
      workspace_from_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "handover_target v2: reach horizon %s (delay %.2f s, %.2f m/s, <= %.2f s); gate speed "
      "%.2f-%.2f m/s, uncertainty %.2f; standoff %.3f m; smoothing %.2f m/s %.2f m/s2; lead <= "
      "%.2f m, cv look-ahead <= %.2f s; retreat reference %s",
      s.reach_horizon ? "on" : "off", s.delay, s.reach_speed, s.horizon_max, s.gate_speed_low,
      s.gate_speed_high, s.gate_uncertainty, s.standoff, s.target_max_speed,
      s.target_max_acceleration, s.max_lead, s.cv_horizon_max,
      s.retreat_reference == RetreatReference::BASE ? "base axis (v1)" : "person direction");
    RCLCPP_INFO(
      get_logger(), "handover_target: exit_stop_distance %.3f m%s", s.exit_stop_distance,
      s.exit_stop_distance > 0.0 ? "" : " (off)");
    offset_.on_change(
      [this](const Offset & o)
      {
        settings_.offset = o.vector;
        settings_.offset_turns = o.turns;
        if (provider_)
        {
          provider_->set_offset(o.vector, o.turns);
        }
      });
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
    s.freeze_lead = declare_parameter("freeze_lead", s.freeze_lead);
    s.hold_while_pulling_away =
      declare_parameter("hold_while_pulling_away", s.hold_while_pulling_away);
    s.exit_stop_distance = declare_parameter("exit_stop_distance", s.exit_stop_distance);
    s.release_margin = declare_parameter("release_margin", s.release_margin);
    s.resume_distance = declare_parameter("resume_distance", s.resume_distance);
    s.resume_hold = declare_parameter("resume_hold", s.resume_hold);
    s.resume_rate = declare_parameter("resume_rate", s.resume_rate);
    s.offset = offset_.value().vector;
    s.offset_turns = offset_.value().turns;
    s.reach_horizon = declare_parameter("reach_horizon", s.reach_horizon);
    s.delay = declare_parameter("delay", s.delay);
    s.reach_speed = declare_parameter("reach_speed", s.reach_speed);
    s.horizon_max = declare_parameter("horizon_max", s.horizon_max);
    s.cv_horizon_max = declare_parameter("cv_horizon_max", s.cv_horizon_max);
    s.gate_speed_low = declare_parameter("gate_speed_low", s.gate_speed_low);
    s.gate_speed_high = declare_parameter("gate_speed_high", s.gate_speed_high);
    s.gate_uncertainty = declare_parameter("gate_uncertainty", s.gate_uncertainty);
    s.standoff = declare_parameter("standoff", s.standoff);
    s.target_max_speed = declare_parameter("target_max_speed", s.target_max_speed);
    s.target_max_acceleration =
      declare_parameter("target_max_acceleration", s.target_max_acceleration);
    const std::string reference = declare_parameter("retreat_reference", std::string("base"));
    if (reference == "base")
    {
      s.retreat_reference = RetreatReference::BASE;
    }
    else if (reference == "person")
    {
      s.retreat_reference = RetreatReference::PERSON;
    }
    else
    {
      throw std::invalid_argument("handover_target: retreat_reference must be base or person");
    }
    s.person_direction = vector3(
      declare_parameter("person_direction", std::vector<double>{1.0, 0.0, 0.0}),
      "person_direction");
    s.validate();
    return s;
  }

  /// Read Follow's workspace from the motion server's parameters, once; then start the provider.
  void workspace()
  {
    if (provider_)
    {
      return;
    }
    // A reply can be lost while the server is starting (its writer not yet matched to this
    // client): ask again when none came within 2 s.
    if (pending_)
    {
      if (std::chrono::steady_clock::now() - requested_ < std::chrono::seconds(2))
      {
        return;
      }
      RCLCPP_INFO(
        get_logger(), "handover_target: no reply from %s yet, asking again",
        workspace_from_.c_str());
      pending_ = false;
    }
    if (!workspace_client_->service_is_ready())
    {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "handover_target: waiting for the workspace parameters of %s", workspace_from_.c_str());
      return;
    }
    pending_ = true;
    requested_ = std::chrono::steady_clock::now();
    workspace_client_->get_parameters(
      {"follow_workspace_min", "follow_workspace_max", "follow_workspace_reach_center",
       "follow_workspace_reach_radius"},
      [this](std::shared_future<std::vector<rclcpp::Parameter>> future)
      {
        pending_ = false;
        if (provider_)
        {
          return;  // a late reply to an earlier request
        }
        try
        {
          const auto p = future.get();
          if (p.size() != 4)
          {
            throw std::runtime_error("expected 4 parameters");
          }
          TargetSettings s = settings_;
          s.workspace_min = vector3(p[0].as_double_array(), "follow_workspace_min");
          s.workspace_max = vector3(p[1].as_double_array(), "follow_workspace_max");
          s.workspace_reach_center =
            vector3(p[2].as_double_array(), "follow_workspace_reach_center");
          s.workspace_reach_radius = p[3].as_double();
          s.validate();
          settings_ = s;
          provider_.emplace(settings_);
          workspace_timer_->cancel();
          RCLCPP_INFO(
            get_logger(),
            "handover_target: workspace from %s: box [%.2f %.2f %.2f] - [%.2f %.2f %.2f] m, reach "
            "radius %.2f m",
            workspace_from_.c_str(), s.workspace_min.x(), s.workspace_min.y(), s.workspace_min.z(),
            s.workspace_max.x(), s.workspace_max.y(), s.workspace_max.z(),
            s.workspace_reach_radius);
        }
        catch (const std::exception & e)
        {
          RCLCPP_WARN(
            get_logger(), "handover_target: workspace parameters of %s: %s (retrying)",
            workspace_from_.c_str(), e.what());
        }
      });
  }

  /// Gripper position and velocity (gripper_source), and the pose's age in s (0 for a static
  /// transform); false while it is not available.
  bool gripper(Eigen::Vector3d & position, Eigen::Vector3d & velocity, double & age)
  {
    Eigen::Vector3d p;
    double t = 0.0;
    std::string why;
    if (!gripper_source_.latest(p, t, why))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "handover_target: no gripper pose yet: %s", why.c_str());
      return false;
    }
    age = pose_age(now().seconds(), t);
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

  /// Step once per hand sample.
  void step(const nav_msgs::msg::Odometry & in)
  {
    if (!provider_)
    {
      return;  // the workspace is not known yet
    }
    const double t = rclcpp::Time(in.header.stamp).seconds();
    if (last_t_ && !(t > *last_t_))
    {
      return;
    }
    if (!measurement_topic_.empty())
    {
      if (!measurement_fresh(t, measurement_t_, measurement_timeout_))
      {
        if (!hand_lost_)
        {
          RCLCPP_WARN(
            get_logger(),
            "handover_target: hand lost: no measurement on %s for more than %.3f s; the target is "
            "not published (Follow's target_timeout ends the goal)",
            measurement_topic_.c_str(), measurement_timeout_);
          hand_lost_ = true;
        }
        return;
      }
      if (hand_lost_)
      {
        RCLCPP_INFO(get_logger(), "handover_target: measurements again, target published");
        hand_lost_ = false;
      }
    }
    Eigen::Vector3d g, gv;
    double gripper_age = 0.0;
    if (!gripper(g, gv, gripper_age))
    {
      return;
    }
    const bool stale = gripper_check_.update(gripper_age);
    if (gripper_check_.changed() && stale)
    {
      RCLCPP_WARN(
        get_logger(),
        "handover_target: gripper pose (%s) is %.3f s old (limit %.3f s): the target holds "
        "until it is fresh again",
        gripper_source_.text().c_str(), gripper_age, gripper_check_.timeout());
    }
    else if (gripper_check_.changed())
    {
      RCLCPP_INFO(
        get_logger(), "handover_target: gripper pose fresh again (%.3f s old)", gripper_age);
    }
    if (stale)
    {
      last_t_ = t;
      provider_->skip(t);
      hold(in.header.stamp);
      return;
    }
    last_t_ = t;
    HandState hand;
    hand.t = t;
    const auto & p = in.pose.pose.position;
    const auto & o = in.pose.pose.orientation;
    const auto & v = in.twist.twist.linear;
    const auto & w = in.twist.twist.angular;
    hand.position = {p.x, p.y, p.z};
    hand.orientation = Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized();
    // The twist is in the hand's frame (Odometry convention): turn it into the reference frame.
    const Eigen::Matrix3d r = hand.orientation.toRotationMatrix();
    hand.velocity = r * Eigen::Vector3d(v.x, v.y, v.z);
    hand.angular_velocity = r * Eigen::Vector3d(w.x, w.y, w.z);
    const auto & cov = in.twist.covariance;  // 6 x 6 row-major [linear, angular]
    Eigen::Matrix3d vc;
    for (int i = 0; i < 3; ++i)
    {
      for (int j = 0; j < 3; ++j)
      {
        vc(i, j) = cov[static_cast<std::size_t>(i * 6 + j)];
      }
    }
    hand.velocity_covariance = r * vc * r.transpose();
    const Target target = provider_->update(hand, g, gv);

    if (target.mode != last_mode_)
    {
      RCLCPP_INFO(
        get_logger(), "handover_target: %s%s; hand %.3f m from the gripper, radial %.3f m/s",
        mode_name(target.mode, last_mode_), reason_name(target.reason), target.distance,
        target.radial_speed);
      last_mode_ = target.mode;
    }

    // The target's own velocity: 0 while it is frozen or the hand pulls away (the stop follows
    // after retreat_hold; the arm would carry out a velocity sent now after it), else the
    // low-passed difference of its positions; its orientation is the hand's, so it turns with
    // the hand's angular velocity.
    // The first sample after a still phase starts afresh: the target may jump back to the live hand
    // then (hold_while_pulling_away, a release), and that jump is no velocity.
    const bool still = target.mode == TargetMode::STOPPED || target.pulling_away;
    if (!still && !target_was_still_ && target_t_ && t > *target_t_)
    {
      const double dt = t - *target_t_;
      const double a = dt / (target_time_constant_ + dt);
      target_v_ += a * ((target.position - target_p_) / dt - target_v_);
    }
    if (still)
    {
      target_v_.setZero();
    }
    target_t_ = t;
    target_p_ = target.position;
    target_was_still_ = still;
    const Eigen::Vector3d target_w = still ? Eigen::Vector3d::Zero() : hand.angular_velocity;
    const Eigen::Matrix3d rt = target.orientation.toRotationMatrix().transpose();
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = in.header.stamp;
    odometry.header.frame_id = reference_;
    odometry.child_frame_id = output_;
    odometry.pose.pose.position.x = target.position.x();
    odometry.pose.pose.position.y = target.position.y();
    odometry.pose.pose.position.z = target.position.z();
    odometry.pose.pose.orientation.x = target.orientation.x();
    odometry.pose.pose.orientation.y = target.orientation.y();
    odometry.pose.pose.orientation.z = target.orientation.z();
    odometry.pose.pose.orientation.w = target.orientation.w();
    odometry.pose.covariance = in.pose.covariance;
    const Eigen::Vector3d vt = rt * target_v_;
    const Eigen::Vector3d wt = rt * target_w;
    odometry.twist.twist.linear.x = vt.x();
    odometry.twist.twist.linear.y = vt.y();
    odometry.twist.twist.linear.z = vt.z();
    odometry.twist.twist.angular.x = wt.x();
    odometry.twist.twist.angular.y = wt.y();
    odometry.twist.twist.angular.z = wt.z();
    odometry_pub_->publish(odometry);
    last_odometry_ = odometry;

    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = in.header.stamp;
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
      target.lead,
      target.away_speed};
    state_pub_->publish(state);
  }

  /// Publish the last target again, still, stamped \p stamp (nothing before the first one).
  void hold(const builtin_interfaces::msg::Time & stamp)
  {
    target_v_.setZero();
    if (!last_odometry_)
    {
      return;
    }
    nav_msgs::msg::Odometry odometry = *last_odometry_;
    odometry.header.stamp = stamp;
    odometry.twist.twist = geometry_msgs::msg::Twist();
    odometry_pub_->publish(odometry);
    geometry_msgs::msg::TransformStamped out;
    out.header = odometry.header;
    out.child_frame_id = odometry.child_frame_id;
    out.transform.translation.x = odometry.pose.pose.position.x;
    out.transform.translation.y = odometry.pose.pose.position.y;
    out.transform.translation.z = odometry.pose.pose.position.z;
    out.transform.rotation = odometry.pose.pose.orientation;
    broadcaster_.sendTransform(out);
  }

  std::string reference_, gripper_frame_, output_;
  double gripper_time_constant_;
  double target_time_constant_;
  OffsetParameters offset_;  // before settings_, which need it
  TargetSettings settings_;
  std::optional<TargetProvider> provider_;
  std::string workspace_from_;
  std::shared_ptr<rclcpp::AsyncParametersClient> workspace_client_;
  rclcpp::TimerBase::SharedPtr workspace_timer_;
  bool pending_{false};
  std::chrono::steady_clock::time_point requested_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  GripperSource gripper_source_;  // after tf_buffer_, which it reads
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr hand_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr measurement_sub_;
  std::string measurement_topic_;
  double measurement_timeout_{0.08};
  std::optional<double> measurement_t_;
  bool hand_lost_{false};
  std::optional<double> last_t_;
  std::optional<double> target_t_;
  Eigen::Vector3d target_p_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d target_v_{Eigen::Vector3d::Zero()};
  bool target_was_still_{false};  // the last sample was STOPPED or pulling away
  PoseAgeCheck gripper_check_{0.0};
  std::optional<nav_msgs::msg::Odometry> last_odometry_;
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
