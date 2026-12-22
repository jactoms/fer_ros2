#ifndef FER_MOVEIT__MOTION_SERVER_HPP_
#define FER_MOVEIT__MOTION_SERVER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "fer_interfaces/action/follow.hpp"
#include "fer_interfaces/action/move_to_joints.hpp"
#include "fer_interfaces/action/move_to_pose.hpp"
#include "fer_interfaces/msg/pose_target.hpp"
#include "fer_interfaces/msg/world_object.hpp"
#include "fer_interfaces/srv/check_reachable.hpp"
#include "fer_moveit/adapters/cartesian_streamer.hpp"
#include "fer_moveit/adapters/move_group_client.hpp"
#include "fer_moveit/adapters/robot_mode_monitor.hpp"
#include "fer_moveit/adapters/world_model_client.hpp"
#include "fer_moveit/core/follow_law.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace fer_moveit
{

/// \brief Serves /motion/move_to_pose, /motion/move_to_joints, /motion/follow and
/// /motion/check_reachable.
///
/// One motion runs at a time; a newer goal stops the running one, which ends CANCELLED once
/// the arm is at rest.
class MotionServer
{
public:
  /// Creates the Cartesian stage of /motion/follow on its first goal.
  using StreamerFactory = std::function<std::unique_ptr<CartesianStreamer>()>;
  /// The TCP pose in base for the arm joints \p names at \p positions (forward kinematics).
  using TcpKinematics = std::function<Eigen::Isometry3d(
    const std::vector<std::string> & names, const std::vector<double> & positions)>;
  /// Creates the TcpKinematics for follow_tcp_source "joints", at startup.
  using KinematicsFactory = std::function<TcpKinematics()>;

  /// \param robot_mode null when the hardware reports no robot mode (MuJoCo, mock).
  /// \param make_streamer empty: /motion/follow answers UNSUPPORTED.
  /// \param make_kinematics used only with follow_tcp_source "joints", which it must then be
  ///        given for.
  /// \throws std::invalid_argument for invalid parameters.
  MotionServer(
    const rclcpp::Node::SharedPtr & node, WorldModelClient & world_model,
    MoveGroupClient & move_group, const RobotModeMonitor * robot_mode,
    const rclcpp::CallbackGroup::SharedPtr & group, StreamerFactory make_streamer = {},
    const KinematicsFactory & make_kinematics = {});

  /// \brief True once move_group is reachable and a joint state has arrived.
  bool ready() const { return ready_; }

private:
  using MoveToPose = fer_interfaces::action::MoveToPose;
  using MoveToJoints = fer_interfaces::action::MoveToJoints;
  using Follow = fer_interfaces::action::Follow;
  using CheckReachable = fer_interfaces::srv::CheckReachable;

  template <typename ActionT>
  typename rclcpp_action::Server<ActionT>::SharedPtr create_action(const std::string & name);

  template <typename ActionT>
  void execute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle);

  /// End the goal with \p result and release it.
  template <typename ActionT>
  void finish(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
    const std::shared_ptr<typename ActionT::Result> & result);

  void execute_follow(const std::shared_ptr<rclcpp_action::ServerGoalHandle<Follow>> & goal_handle);
  /// The follow loop; returns only by throwing (Interrupted, MotionError).
  /// \p on_started is called once the arm is commanded, \p on_feedback with the feedback
  /// (distance, Follow::Feedback::STATUS_*).
  void follow(
    const Follow::Goal & goal, CartesianStreamer & streamer,
    const std::function<bool()> & interrupted, const std::function<void()> & on_started,
    const std::function<void(float, uint8_t)> & on_feedback);
  CartesianStreamer & streamer();
  /// Brake the stream until the arm rests; false if it does not within rest_timeout.
  bool halt(CartesianStreamer & streamer);
  /// Sleep until \p time on the node clock.
  /// \throws MotionError TIMEOUT if that clock (sim time) stops advancing.
  void sleep_until(const rclcpp::Time & time);
  /// \param stamp if not null: set to the transform's stamp (s; 0 for a static transform).
  Eigen::Isometry3d lookup(const std::string & frame, double * stamp = nullptr) const;
  /// \brief The TCP pose in base that Follow steers by, and in \p stamp its stamp (s): from TF,
  /// or with follow_tcp_source "joints" the forward kinematics of the newest arm joint state on
  /// follow_joint_topic, stamped with that state's stamp.
  /// \throws MotionError EXECUTION_FAILED if there is none yet.
  Eigen::Isometry3d tcp_pose(double * stamp);
  /// Where tcp_pose() comes from, for messages: "TF base -> fer_hand_tcp" or the joint topic.
  std::string tcp_source_text() const;

  MotionTarget target_of(const MoveToPose::Goal & goal) const;
  MotionTarget target_of(const MoveToJoints::Goal & goal) const;
  MotionTarget pose_target(const fer_interfaces::msg::PoseTarget & target) const;
  void check_speed(double speed_scaling) const;
  void check_robot_mode() const;
  bool is_active(const rclcpp_action::GoalUUID & goal_id);
  bool wait_for_rest();
  std::optional<sensor_msgs::msg::JointState> current_joints();

  void on_check_reachable(
    const std::shared_ptr<CheckReachable::Request> request,
    std::shared_ptr<CheckReachable::Response> response);
  void on_joint_state(const sensor_msgs::msg::JointState::ConstSharedPtr & msg);
  void on_tcp_joint_state(const sensor_msgs::msg::JointState::ConstSharedPtr & msg);
  void on_startup();

  rclcpp::Node::SharedPtr node_;
  WorldModelClient & world_model_;
  MoveGroupClient & move_group_;
  const RobotModeMonitor * robot_mode_;
  rclcpp::CallbackGroup::SharedPtr group_;

  double tf_timeout_;
  double rest_velocity_;
  double rest_timeout_;
  double startup_timeout_;
  FollowGains follow_gains_;
  VelocityFade follow_velocity_fade_;
  double follow_feedback_period_;
  Workspace follow_workspace_;
  double follow_halt_timeout_;
  StallLimits follow_stall_;
  FreshnessLimits follow_tcp_freshness_;
  std::string follow_tcp_source_;  // "tf" or "joints"
  std::string follow_joint_topic_;
  std::string follow_tcp_pose_topic_;
  double follow_tcp_pose_rate_;  // Hz, 0 = not published

  StreamerFactory make_streamer_;
  TcpKinematics tcp_kinematics_;  // empty for follow_tcp_source "tf"
  std::unique_ptr<CartesianStreamer> streamer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp_action::Server<MoveToPose>::SharedPtr pose_server_;
  rclcpp_action::Server<MoveToJoints>::SharedPtr joints_server_;
  rclcpp_action::Server<Follow>::SharedPtr follow_server_;

  rclcpp::Service<CheckReachable>::SharedPtr reachable_service_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr tcp_joint_sub_;  // "joints" only
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pose_pub_;   // "joints" only
  rclcpp::TimerBase::SharedPtr startup_timer_;
  std::chrono::steady_clock::time_point startup_begin_;

  std::atomic<bool> ready_{false};
  std::mutex goal_mutex_;
  std::optional<rclcpp_action::GoalUUID> active_goal_;
  // Held by the goal that plans and moves; a replaced goal releases it once the arm rests.
  std::mutex motion_mutex_;

  std::mutex joint_mutex_;
  std::vector<double> positions_;
  std::vector<double> velocities_;
  rclcpp::Time joint_stamp_;
  uint64_t joint_count_{0};

  // Newest arm joint state on follow_joint_topic, for tcp_pose() with "joints".
  std::mutex tcp_joint_mutex_;
  std::vector<double> tcp_positions_;
  double tcp_joint_stamp_{0.0};  // s
  bool tcp_joint_seen_{false};
  double tcp_pose_published_{-1e9};  // s, stamp of the last pose on follow_tcp_pose_topic
};

}  // namespace fer_moveit

#endif  // FER_MOVEIT__MOTION_SERVER_HPP_
