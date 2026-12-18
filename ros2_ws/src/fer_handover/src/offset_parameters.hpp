#pragma once

#include <Eigen/Dense>
#include <functional>
#include <stdexcept>
#include <vector>

#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"

namespace fer_handover
{

/// \brief The Follow goal's offset as a node sees it.
struct Offset
{
  Eigen::Vector3d vector{0.0, 0.0, 0.0};  ///< m
  bool turns{true};                       ///< turns with the hand (Follow FULL); false: HOLD
};

/// \brief The parameters `offset` and `offset_turns`, which may change while the node runs (the
/// next Follow goal has another offset or orientation mode). A wrong value is refused.
class OffsetParameters
{
public:
  /// \throws std::invalid_argument if the start value is wrong.
  explicit OffsetParameters(rclcpp::Node & node) : node_(node)
  {
    node_.declare_parameter("offset", std::vector<double>{0.0, 0.0, 0.0});
    node_.declare_parameter("offset_turns", true);
    value_ = changed(node_.get_parameters({"offset", "offset_turns"}));
  }

  const Offset & value() const { return value_; }

  /// \brief Call \p apply with every new value from now on.
  void on_change(const std::function<void(const Offset &)> & apply)
  {
    check_ = node_.add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters)
      {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        try
        {
          changed(parameters);
        }
        catch (const std::exception & e)
        {
          result.successful = false;
          result.reason = e.what();
        }
        return result;
      });
    applied_ = node_.add_post_set_parameters_callback(
      [this, apply](const std::vector<rclcpp::Parameter> & parameters)
      {
        const Offset next = changed(parameters);
        if (next.vector != value_.vector || next.turns != value_.turns)
        {
          value_ = next;
          RCLCPP_INFO(
            node_.get_logger(), "offset now [%.3f %.3f %.3f] m, %s; the rules start again",
            value_.vector.x(), value_.vector.y(), value_.vector.z(), text(value_));
          apply(value_);
        }
      });
  }

  static const char * text(const Offset & offset)
  {
    return offset.turns ? "turning with the hand (Follow FULL)" : "not turning (Follow HOLD)";
  }

private:
  /// The value with \p parameters applied; other parameters are ignored.
  Offset changed(const std::vector<rclcpp::Parameter> & parameters) const
  {
    Offset out = value_;
    for (const auto & p : parameters)
    {
      if (p.get_name() == "offset")
      {
        const std::vector<double> v = p.as_double_array();
        if (v.size() != 3 || !Eigen::Vector3d(v[0], v[1], v[2]).allFinite())
        {
          throw std::invalid_argument("offset needs 3 finite values");
        }
        out.vector = {v[0], v[1], v[2]};
      }
      else if (p.get_name() == "offset_turns")
      {
        out.turns = p.as_bool();
      }
    }
    return out;
  }

  rclcpp::Node & node_;
  Offset value_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr check_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr applied_;
};

}  // namespace fer_handover
