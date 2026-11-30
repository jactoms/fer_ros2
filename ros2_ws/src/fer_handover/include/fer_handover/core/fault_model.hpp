#ifndef FER_HANDOVER__CORE__FAULT_MODEL_HPP_
#define FER_HANDOVER__CORE__FAULT_MODEL_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <random>

namespace fer_handover
{

/// \brief Tracker faults added to a clean hand pose (test tool, seeded and reproducible).
///
/// No latency on purpose (latency is out of scope for now: no delay injection in the tests).
struct FaultSettings
{
  double position_noise{0.0};     ///< m, standard deviation per axis (white)
  double orientation_noise{0.0};  ///< rad, standard deviation per axis of a small rotation
  double dropout_rate{0.0};       ///< 1/s, dropouts start at this mean rate (Poisson)
  double dropout_duration{0.3};   ///< s, every dropout lasts this long (no samples)
  double outlier_rate{0.0};       ///< 1/s, single wrong samples at this mean rate
  double outlier_size{0.10};      ///< m, an outlier is off by this much in a random direction
  double outlier_angle{0.5};      ///< rad, and turned by this much about a random axis
  unsigned seed{0};

  /// \throw std::invalid_argument for a negative or non-finite value.
  void validate() const;
};

/// \brief Applies FaultSettings to a stream of samples.
class FaultInjector
{
public:
  struct Sample
  {
    bool publish{true};   ///< false during a dropout
    bool outlier{false};  ///< this sample is an outlier
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  };

  /// \throw std::invalid_argument for invalid \p settings.
  explicit FaultInjector(const FaultSettings & settings);

  /// \brief The faulty version of the clean sample (\p p, \p q) taken at time \p t (s). Call
  /// once per sample, in time order.
  Sample apply(double t, const Eigen::Vector3d & p, const Eigen::Quaterniond & q);

  /// \brief Counters since the start.
  int samples() const { return samples_; }
  int dropped() const { return dropped_; }
  int outliers() const { return outliers_; }

private:
  Eigen::Vector3d random_direction();

  FaultSettings s_;
  std::mt19937 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::uniform_real_distribution<double> uniform_{0.0, 1.0};
  bool has_last_{false};
  double last_t_{0.0};
  double dropout_until_{-1.0};
  int samples_{0};
  int dropped_{0};
  int outliers_{0};
};

}  // namespace fer_handover

#endif  // FER_HANDOVER__CORE__FAULT_MODEL_HPP_
