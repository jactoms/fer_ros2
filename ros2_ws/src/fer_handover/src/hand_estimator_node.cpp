// hand_estimator: Kalman filter on the tracked hand pose.
//
// Reads the hand measurements on <input_topic> (geometry_msgs/PoseWithCovarianceStamped, from a
// tracker bridge or the simulated hand; a measurement in another frame than <reference_frame> is
// transformed with TF), filters position and orientation (core/kalman) and publishes, stamped
// with the measurement's own stamp:
//   ~/odometry   nav_msgs/Odometry  the estimate in one message: pose + covariance in
//                <reference_frame>; velocity + angular velocity + covariance in the hand's frame
//                (child_frame_id <output_frame>, the Odometry convention)
//   TF <reference_frame> -> <output_frame>      filtered pose (for RViz)
//   TF <reference_frame> -> <predicted_frame>   pose predicted `horizon` s ahead (lag compensation)
//   ~/predicted  geometry_msgs/PoseWithCovarianceStamped     predicted pose + covariance
//   ~/innovation std_msgs/Float64MultiArray  [t, nis_pos, nis_rot, accepted_pos, accepted_rot,
//                                             restarted_pos, restarted_rot]  (consistency)
//   ~/motion     std_msgs/Float64MultiArray  [t, still_probability]  (position.model imm only)
// position.model: cv (constant velocity, default) or imm (constant velocity + still, PositionImm:
// the velocity settles to 0 at rest and the still probability says when the hand stopped).
// Nothing is published while no new measurement arrives, so a consumer's own staleness check
// (Follow's target_timeout) sees a dropout exactly as on the raw frame. A rejected measurement
// (outlier) publishes the filter's prediction for that stamp instead.

#include <array>
#include <memory>
#include <stdexcept>
#include <string>

#include "fer_handover/core/kalman.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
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

geometry_msgs::msg::Pose to_pose(const Eigen::Vector3d & p, const Eigen::Quaterniond & q)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

/// 6 x 6 row-major covariance [position, rotation] from two 3 x 3 blocks (no cross terms).
std::array<double, 36> covariance(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  std::array<double, 36> c{};
  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      c[static_cast<std::size_t>(i * 6 + j)] = a(i, j);
      c[static_cast<std::size_t>((i + 3) * 6 + j + 3)] = b(i, j);
    }
  }
  return c;
}

/// \p c (6 x 6, two 3 x 3 blocks) expressed in a frame turned by \p r: R^T C R per block.
std::array<double, 36> rotated(const std::array<double, 36> & c, const Eigen::Matrix3d & r)
{
  Eigen::Matrix3d a, b;
  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      a(i, j) = c[static_cast<std::size_t>(i * 6 + j)];
      b(i, j) = c[static_cast<std::size_t>((i + 3) * 6 + j + 3)];
    }
  }
  return covariance(r.transpose() * a * r, r.transpose() * b * r);
}

}  // namespace

class HandEstimator : public rclcpp::Node
{
public:
  HandEstimator()
  : rclcpp::Node("hand_estimator"),
    reference_(declare_parameter("reference_frame", std::string("base"))),
    input_(declare_parameter("input_topic", std::string("/hand/pose"))),
    output_(declare_parameter("output_frame", std::string("hand_filtered"))),
    predicted_(declare_parameter("predicted_frame", std::string("hand_predicted"))),
    horizon_(declare_parameter("horizon", 0.14)),
    position_(settings("position", 0.3, 0.001)),
    imm_(imm_settings()),
    orientation_(settings("orientation", 0.3, 0.0087)),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    broadcaster_(*this)
  {
    if (!(horizon_ >= 0.0))
    {
      throw std::invalid_argument("hand_estimator: horizon must be >= 0");
    }
    odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odometry", 10);
    predicted_pub_ =
      create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("~/predicted", 10);
    innovation_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/innovation", 50);
    motion_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/motion", 50);
    input_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      input_, 50,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) { step(*msg); });
    RCLCPP_INFO(
      get_logger(),
      "hand_estimator: %s -> ~/odometry, TF %s, %s (horizon %.3f s) in %s; position %s q %.3g "
      "r %.4g m, "
      "orientation q %.3g r %.4g rad; gate %.2f",
      input_.c_str(), output_.c_str(), predicted_.c_str(), horizon_, reference_.c_str(),
      use_imm_ ? "IMM (constant velocity + still)" : "constant velocity",
      position_settings_.process_noise, position_settings_.measurement_noise,
      orientation_settings_.process_noise, orientation_settings_.measurement_noise,
      position_settings_.gate);
  }

private:
  KalmanSettings settings(const std::string & prefix, double q, double r)
  {
    KalmanSettings s;
    s.process_noise = declare_parameter(prefix + ".process_noise", q);
    s.measurement_noise = declare_parameter(prefix + ".measurement_noise", r);
    s.initial_velocity = declare_parameter(prefix + ".initial_velocity", 1.0);
    s.gate = declare_parameter(prefix + ".gate", 16.27);
    s.max_rejections = static_cast<int>(declare_parameter(prefix + ".max_rejections", 3));
    s.validate();
    (prefix == "position" ? position_settings_ : orientation_settings_) = s;
    return s;
  }

  ImmSettings imm_settings()
  {
    const std::string model = declare_parameter("position.model", std::string("cv"));
    if (model != "cv" && model != "imm")
    {
      throw std::invalid_argument("hand_estimator: position.model must be cv or imm");
    }
    use_imm_ = model == "imm";
    ImmSettings s;
    s.moving = position_settings_;
    s.still_position_noise = declare_parameter("position.still_position_noise", 1e-4);
    s.still_velocity_noise = declare_parameter("position.still_velocity_noise", 0.01);
    s.switch_rate = declare_parameter("position.switch_rate", 2.0);
    s.validate();
    return s;
  }

  void step(const geometry_msgs::msg::PoseWithCovarianceStamped & in)
  {
    const double t = rclcpp::Time(in.header.stamp).seconds();
    if (t == 0.0 || (have_last_ && !(t > last_stamp_)))
    {
      return;  // no stamp, or not a new sample
    }
    // The measurement in the reference frame (a tracker may report in its camera frame).
    const auto & mp = in.pose.pose.position;
    const auto & mo = in.pose.pose.orientation;
    Eigen::Vector3d z(mp.x, mp.y, mp.z);
    Eigen::Quaterniond zq = Eigen::Quaterniond(mo.w, mo.x, mo.y, mo.z).normalized();
    if (!in.header.frame_id.empty() && in.header.frame_id != reference_)
    {
      geometry_msgs::msg::TransformStamped f;
      try
      {
        f = tf_buffer_.lookupTransform(reference_, in.header.frame_id, tf2::TimePointZero);
      }
      catch (const tf2::TransformException & e)
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "hand_estimator: measurement frame: %s", e.what());
        return;
      }
      const auto & ft = f.transform.translation;
      const auto & fr = f.transform.rotation;
      const Eigen::Quaterniond fq(fr.w, fr.x, fr.y, fr.z);
      z = fq * z + Eigen::Vector3d(ft.x, ft.y, ft.z);
      zq = (fq * zq).normalized();
    }
    have_last_ = true;
    last_stamp_ = t;
    const Innovation ip = use_imm_ ? imm_.update(t, z) : position_.update(t, z);
    const Innovation iq = orientation_.update(t, zq);

    // Estimate at this stamp: the filters' state after an accepted measurement, their
    // prediction to this stamp after a rejected one.
    const double lag_p = t - (use_imm_ ? imm_.time() : position_.time());
    const auto pos_predict = [this](double h)
    { return use_imm_ ? imm_.predict(h) : position_.predict(h); };
    const auto pos_cov = [this](double h)
    { return use_imm_ ? imm_.predict_covariance(h) : position_.predict_covariance(h); };
    const double lag_q = t - orientation_.time();
    const Eigen::Vector3d p = pos_predict(lag_p);
    const Eigen::Quaterniond q = orientation_.predict(lag_q);
    const Eigen::Vector3d pp = pos_predict(lag_p + horizon_);
    const Eigen::Quaterniond qp = orientation_.predict(lag_q + horizon_);

    std::array<geometry_msgs::msg::TransformStamped, 2> out;
    out[0].header.stamp = in.header.stamp;
    out[0].header.frame_id = reference_;
    out[0].child_frame_id = output_;
    out[1] = out[0];
    out[1].child_frame_id = predicted_;
    const auto fill = [](
                        geometry_msgs::msg::TransformStamped & m, const Eigen::Vector3d & pos,
                        const Eigen::Quaterniond & rot)
    {
      m.transform.translation.x = pos.x();
      m.transform.translation.y = pos.y();
      m.transform.translation.z = pos.z();
      m.transform.rotation.x = rot.x();
      m.transform.rotation.y = rot.y();
      m.transform.rotation.z = rot.z();
      m.transform.rotation.w = rot.w();
    };
    fill(out[0], p, q);
    fill(out[1], pp, qp);
    broadcaster_.sendTransform({out[0], out[1]});

    // One message: pose in the reference frame, twist in the hand's frame (Odometry convention:
    // the twist is expressed in child_frame_id), both with their covariances, one stamp.
    nav_msgs::msg::Odometry odometry;
    odometry.header = out[0].header;
    odometry.child_frame_id = output_;
    odometry.pose.pose = to_pose(p, q);
    odometry.pose.covariance = covariance(pos_cov(lag_p), orientation_.predict_covariance(lag_q));
    const Eigen::Matrix3d r = q.toRotationMatrix();
    const Eigen::Vector3d v = r.transpose() * (use_imm_ ? imm_.velocity() : position_.velocity());
    const Eigen::Vector3d w = r.transpose() * orientation_.angular_velocity();
    odometry.twist.twist.linear.x = v.x();
    odometry.twist.twist.linear.y = v.y();
    odometry.twist.twist.linear.z = v.z();
    odometry.twist.twist.angular.x = w.x();
    odometry.twist.twist.angular.y = w.y();
    odometry.twist.twist.angular.z = w.z();
    odometry.twist.covariance = rotated(
      covariance(
        (use_imm_ ? imm_.covariance() : position_.covariance()).block<3, 3>(3, 3),
        orientation_.covariance().block<3, 3>(3, 3)),
      r);
    odometry_pub_->publish(odometry);

    geometry_msgs::msg::PoseWithCovarianceStamped predicted;
    predicted.header = out[0].header;
    predicted.header.frame_id = reference_;
    predicted.pose.pose = to_pose(pp, qp);
    predicted.pose.covariance =
      covariance(pos_cov(lag_p + horizon_), orientation_.predict_covariance(lag_q + horizon_));
    predicted_pub_->publish(predicted);

    std_msgs::msg::Float64MultiArray inn;
    inn.data = {
      t,
      ip.nis,
      iq.nis,
      ip.accepted ? 1.0 : 0.0,
      iq.accepted ? 1.0 : 0.0,
      ip.restarted ? 1.0 : 0.0,
      iq.restarted ? 1.0 : 0.0};
    innovation_pub_->publish(inn);

    if (use_imm_)
    {
      std_msgs::msg::Float64MultiArray motion;
      motion.data = {t, imm_.still_probability()};
      motion_pub_->publish(motion);
    }
  }

  std::string reference_, input_, output_, predicted_;
  double horizon_;
  KalmanSettings position_settings_, orientation_settings_;
  bool use_imm_{false};
  PositionKalman position_;
  PositionImm imm_;
  OrientationKalman orientation_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr predicted_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr innovation_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motion_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr input_sub_;
  bool have_last_{false};
  double last_stamp_{0.0};
};

}  // namespace fer_handover

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fer_handover::HandEstimator>());
  rclcpp::shutdown();
  return 0;
}
