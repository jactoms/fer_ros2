// hand_faults: test tool that turns clean hand measurements into a faulty tracker's.
//
// Reads <input_topic> (geometry_msgs/PoseWithCovarianceStamped, the simulated hand) and
// republishes every new sample on <output_topic> with the same stamp and frame, after
// core/fault_model: white noise, dropouts (no samples for dropout_duration), single outliers. No
// latency. The output covariance is the noise's (position_noise², orientation_noise²).
// ~/fault (std_msgs/Float64MultiArray [t, published, outlier]) records what was done to each
// sample, as ground truth for the analysis.

#include <memory>
#include <string>

#include "fer_handover/core/fault_model.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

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
    input_(declare_parameter("input_topic", std::string("/hand/pose"))),
    output_(declare_parameter("output_topic", std::string("/hand_noisy/pose"))),
    settings_(read_settings(*this)),
    faults_(settings_)
  {
    fault_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/fault", 50);
    output_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(output_, 50);
    input_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      input_, 50,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) { step(*msg); });
    RCLCPP_INFO(
      get_logger(),
      "hand_faults: %s -> %s; noise %.4g m / %.4g rad, dropouts %.3g/s x %.2f s, outliers "
      "%.3g/s (%.3g m, %.3g rad), seed %u",
      input_.c_str(), output_.c_str(), settings_.position_noise, settings_.orientation_noise,
      settings_.dropout_rate, settings_.dropout_duration, settings_.outlier_rate,
      settings_.outlier_size, settings_.outlier_angle, settings_.seed);
  }

private:
  void step(const geometry_msgs::msg::PoseWithCovarianceStamped & in)
  {
    const double t = rclcpp::Time(in.header.stamp).seconds();
    if (t == 0.0 || (have_last_ && !(t > last_stamp_)))
    {
      return;
    }
    have_last_ = true;
    last_stamp_ = t;
    const auto & p = in.pose.pose.position;
    const auto & o = in.pose.pose.orientation;
    const auto s =
      faults_.apply(t, Eigen::Vector3d(p.x, p.y, p.z), Eigen::Quaterniond(o.w, o.x, o.y, o.z));
    std_msgs::msg::Float64MultiArray fault;
    fault.data = {t, s.publish ? 1.0 : 0.0, s.outlier ? 1.0 : 0.0};
    fault_pub_->publish(fault);
    if (!s.publish)
    {
      return;
    }
    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header = in.header;
    out.pose.pose.position.x = s.position.x();
    out.pose.pose.position.y = s.position.y();
    out.pose.pose.position.z = s.position.z();
    out.pose.pose.orientation.x = s.orientation.x();
    out.pose.pose.orientation.y = s.orientation.y();
    out.pose.pose.orientation.z = s.orientation.z();
    out.pose.pose.orientation.w = s.orientation.w();
    const double vp = settings_.position_noise * settings_.position_noise;
    const double vq = settings_.orientation_noise * settings_.orientation_noise;
    for (int i = 0; i < 3; ++i)
    {
      out.pose.covariance[static_cast<std::size_t>(i * 7)] = vp;
      out.pose.covariance[static_cast<std::size_t>((i + 3) * 7)] = vq;
    }
    output_pub_->publish(out);
  }

  std::string input_, output_;
  FaultSettings settings_;
  FaultInjector faults_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr fault_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr output_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr input_sub_;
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
