// hand_faults: test tool that turns a clean hand frame into a faulty tracker frame.
//
// Reads TF <reference_frame> -> <input_frame> (the simulated hand) and republishes every new
// sample as TF <reference_frame> -> <output_frame> with the same stamp, after core/fault_model:
// white noise, dropouts (no samples for dropout_duration), single outliers. No latency.
// ~/fault (std_msgs/Float64MultiArray [t, published, outlier]) records what was done to each
// sample, as ground truth for the analysis.

#include <chrono>
#include <memory>
#include <string>

#include "fer_handover/core/fault_model.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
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

FaultSettings read_settings(rclcpp::Node & node)
{
  FaultSettings s;
  s.position_noise = node.declare_parameter("position_noise", 0.001);
  s.orientation_noise = node.declare_parameter("orientation_noise", 0.0087);
  s.dropout_rate = node.declare_parameter("dropout_rate", 0.0);
  s.dropout_duration = node.declare_parameter("dropout_duration", 0.3);
  s.outlier_rate = node.declare_parameter("outlier_rate", 0.0);
  s.outlier_size = node.declare_parameter("outlier_size", 0.10);
  s.outlier_angle = node.declare_parameter("outlier_angle", 0.5);
  s.seed = static_cast<unsigned>(node.declare_parameter("seed", 0));
  s.validate();
  return s;
}

}  // namespace

class HandFaults : public rclcpp::Node
{
public:
  HandFaults()
  : rclcpp::Node("hand_faults"),
    reference_(declare_parameter("reference_frame", std::string("base"))),
    input_(declare_parameter("input_frame", std::string("hand"))),
    output_(declare_parameter("output_frame", std::string("hand_noisy"))),
    settings_(read_settings(*this)),
    faults_(settings_),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    broadcaster_(*this)
  {
    const double rate = declare_parameter("rate", 200.0);
    if (!(rate > 0.0))
    {
      throw std::invalid_argument("hand_faults: rate must be > 0");
    }
    fault_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/fault", 50);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { step(); });
    RCLCPP_INFO(
      get_logger(),
      "hand_faults: %s -> %s; noise %.4g m / %.4g rad, dropouts %.3g/s x %.2f s, outliers "
      "%.3g/s (%.3g m, %.3g rad), seed %u",
      input_.c_str(), output_.c_str(), settings_.position_noise, settings_.orientation_noise,
      settings_.dropout_rate, settings_.dropout_duration, settings_.outlier_rate,
      settings_.outlier_size, settings_.outlier_angle, settings_.seed);
  }

private:
  void step()
  {
    geometry_msgs::msg::TransformStamped in;
    try
    {
      in = tf_buffer_.lookupTransform(reference_, input_, tf2::TimePointZero);
    }
    catch (const tf2::TransformException &)
    {
      return;
    }
    const double t = rclcpp::Time(in.header.stamp).seconds();
    if (t == 0.0 || (have_last_ && !(t > last_stamp_)))
    {
      return;
    }
    have_last_ = true;
    last_stamp_ = t;
    const auto & tr = in.transform.translation;
    const auto & ro = in.transform.rotation;
    const auto s = faults_.apply(
      t, Eigen::Vector3d(tr.x, tr.y, tr.z), Eigen::Quaterniond(ro.w, ro.x, ro.y, ro.z));
    std_msgs::msg::Float64MultiArray fault;
    fault.data = {t, s.publish ? 1.0 : 0.0, s.outlier ? 1.0 : 0.0};
    fault_pub_->publish(fault);
    if (!s.publish)
    {
      return;
    }
    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = in.header.stamp;
    out.header.frame_id = reference_;
    out.child_frame_id = output_;
    out.transform.translation.x = s.position.x();
    out.transform.translation.y = s.position.y();
    out.transform.translation.z = s.position.z();
    out.transform.rotation.x = s.orientation.x();
    out.transform.rotation.y = s.orientation.y();
    out.transform.rotation.z = s.orientation.z();
    out.transform.rotation.w = s.orientation.w();
    broadcaster_.sendTransform(out);
  }

  std::string reference_, input_, output_;
  FaultSettings settings_;
  FaultInjector faults_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr fault_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool have_last_{false};
  double last_stamp_{0.0};
};

}  // namespace fer_handover

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fer_handover::HandFaults>());
  rclcpp::shutdown();
  return 0;
}
