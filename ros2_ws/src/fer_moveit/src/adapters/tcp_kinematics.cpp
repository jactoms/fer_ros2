#include "fer_moveit/adapters/tcp_kinematics.hpp"

#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "moveit/robot_model_loader/robot_model_loader.hpp"
#include "moveit/robot_state/robot_state.hpp"

namespace fer_moveit
{

std::function<Eigen::Isometry3d(const std::vector<std::string> &, const std::vector<double> &)>
make_tcp_kinematics(
  const rclcpp::Node::SharedPtr & node, const std::string & base, const std::string & tip)
{
  // Only the model: no kinematics solver plugins, the chain is evaluated forwards.
  robot_model_loader::RobotModelLoader loader(node, "robot_description", false);
  const moveit::core::RobotModelPtr model = loader.getModel();
  if (!model)
  {
    throw std::runtime_error(
      "TCP kinematics: no robot model from the parameters robot_description and "
      "robot_description_semantic");
  }
  for (const std::string & link : {base, tip})
  {
    if (!model->hasLinkModel(link))
    {
      throw std::runtime_error("TCP kinematics: the robot model has no link '" + link + "'");
    }
  }

  struct Chain
  {
    explicit Chain(const moveit::core::RobotModelPtr & model) : state(model)
    {
      state.setToDefaultValues();
    }
    std::mutex mutex;
    moveit::core::RobotState state;
    const moveit::core::LinkModel * base{nullptr};
    const moveit::core::LinkModel * tip{nullptr};
  };
  auto chain = std::make_shared<Chain>(model);
  chain->base = model->getLinkModel(base);
  chain->tip = model->getLinkModel(tip);
  RCLCPP_INFO(
    node->get_logger(), "TCP kinematics: robot model '%s', %s -> %s", model->getName().c_str(),
    base.c_str(), tip.c_str());

  return [chain](const std::vector<std::string> & names, const std::vector<double> & positions)
  {
    std::lock_guard<std::mutex> lock(chain->mutex);
    chain->state.setVariablePositions(names, positions);
    chain->state.updateLinkTransforms();
    return Eigen::Isometry3d(
      chain->state.getGlobalLinkTransform(chain->base).inverse() *
      chain->state.getGlobalLinkTransform(chain->tip));
  };
}

}  // namespace fer_moveit
