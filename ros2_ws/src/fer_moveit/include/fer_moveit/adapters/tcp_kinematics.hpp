#ifndef FER_MOVEIT__ADAPTERS__TCP_KINEMATICS_HPP_
#define FER_MOVEIT__ADAPTERS__TCP_KINEMATICS_HPP_

#include <Eigen/Geometry>
#include <functional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace fer_moveit
{

/// \brief Forward kinematics of the robot model in \p node's parameters (robot_description,
/// robot_description_semantic, as move_group and Servo get them): the pose of link \p tip in link
/// \p base for joints given by name. Joints not given stay at their default positions. The
/// returned function is thread-safe.
/// \throws std::runtime_error if the model cannot be loaded or lacks \p base or \p tip.
std::function<Eigen::Isometry3d(const std::vector<std::string> &, const std::vector<double> &)>
make_tcp_kinematics(
  const rclcpp::Node::SharedPtr & node, const std::string & base, const std::string & tip);

}  // namespace fer_moveit

#endif  // FER_MOVEIT__ADAPTERS__TCP_KINEMATICS_HPP_
