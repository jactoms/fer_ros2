#ifndef FER_HANDOVER__CORE__KALMAN_HPP_
#define FER_HANDOVER__CORE__KALMAN_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace fer_handover
{

/// \brief Settings of one constant-velocity Kalman filter (position or orientation).
///
/// Process model: constant velocity driven by white acceleration noise of spectral density
/// `process_noise` (q: m²/s³ for position, rad²/s³ for orientation). Measurement: the position
/// (orientation) with independent noise of standard deviation `measurement_noise` (m, rad) per
/// axis.
struct KalmanSettings
{
  double process_noise{0.3};        ///< q (0.3: tuned on the hand scenario library)
  double measurement_noise{0.002};  ///< r, standard deviation per axis
  double initial_velocity{1.0};     ///< standard deviation of the unknown velocity at start
  /// Outlier gate on the normalised innovation squared (chi-square, 3 DoF): a measurement with a
  /// larger value is rejected. 0 = no gate. 16.27 = 99.9 %.
  double gate{16.27};
  /// After this many rejected measurements in a row the filter restarts on the new measurement:
  /// the target really moved (a jump), it was not an outlier. 0 = never restart.
  int max_rejections{3};

  /// \throw std::invalid_argument for a negative or non-finite value.
  void validate() const;
};

/// \brief What happened with the last measurement.
struct Innovation
{
  bool accepted{false};   ///< used for the update
  bool restarted{false};  ///< the filter restarted on it (after max_rejections)
  double nis{0.0};        ///< normalised innovation squared (expected 3 on average)
  Eigen::Vector3d residual{Eigen::Vector3d::Zero()};  ///< measurement minus prediction
};

/// \brief Constant-velocity Kalman filter on a 3-D position: state [p, v], covariance 6 x 6.
///
/// Times are the measurements' own stamps (s), so the filter does not depend on when it is
/// called. A measurement not newer than the last one is ignored.
class PositionKalman
{
public:
  /// \throw std::invalid_argument for invalid \p settings.
  explicit PositionKalman(const KalmanSettings & settings);

  /// \brief Add the measurement \p z taken at time \p t. The first one initialises the filter.
  /// \return what happened; not accepted and nis 0 for a measurement that is not newer.
  Innovation update(double t, const Eigen::Vector3d & z);

  /// \brief True once a measurement arrived.
  bool initialised() const { return initialised_; }
  /// \brief Time of the last accepted measurement (s).
  double time() const { return t_; }

  const Eigen::Vector3d & position() const { return p_; }
  const Eigen::Vector3d & velocity() const { return v_; }
  /// \brief Full covariance [p, v].
  const Eigen::Matrix<double, 6, 6> & covariance() const { return P_; }

  /// \brief Position predicted \p horizon seconds after the last measurement (p + v * horizon).
  Eigen::Vector3d predict(double horizon) const;
  /// \brief Covariance of predict(\p horizon), 3 x 3.
  Eigen::Matrix3d predict_covariance(double horizon) const;

  /// \brief Forget everything; the next measurement initialises again.
  void reset();

private:
  void propagate(double dt);

  KalmanSettings s_;
  bool initialised_{false};
  int rejections_{0};
  double t_{0.0};
  Eigen::Vector3d p_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v_{Eigen::Vector3d::Zero()};
  Eigen::Matrix<double, 6, 6> P_{Eigen::Matrix<double, 6, 6>::Identity()};
};

/// \brief Settings of PositionImm: the moving model is PositionKalman's constant-velocity model
/// (`moving`, including the gate and restart rule); the still model holds the hand in place.
struct ImmSettings
{
  KalmanSettings moving;  ///< constant velocity: process noise, measurement noise, gate, restart
  /// Still model: position random walk of spectral density q (m²/s); 1e-4 lets a presenting hand
  /// drift by about 1 cm per s^0.5 without leaving the model.
  double still_position_noise{1e-4};
  /// Still model: standard deviation of the velocity it allows per step (m/s).
  double still_velocity_noise{0.01};
  /// Rate of switching between the models (1/s): p_switch = 1 - exp(-rate * dt) per step.
  double switch_rate{2.0};

  /// \throw std::invalid_argument for a negative or non-finite value.
  void validate() const;
};

/// \brief Interacting multiple model filter on a 3-D position with two models: constant velocity
/// (the hand moves) and still (the hand rests: velocity 0, small position random walk).
///
/// Standard IMM cycle per measurement (Blom & Bar-Shalom 1988): mix the model states with the
/// Markov switching probabilities, predict and update each model, weight the models by the
/// likelihood of the measurement, combine. The combined velocity is the moving model's weighted by
/// its probability, so the estimate settles to 0 at rest instead of carrying the constant-velocity
/// filter's noise, and still_probability() says how sure the filter is that the hand has stopped.
/// The outlier gate rejects a measurement only if every model finds it an outlier; after
/// `moving.max_rejections` rejections in a row the filter restarts, as PositionKalman does.
class PositionImm
{
public:
  /// \throw std::invalid_argument for invalid \p settings.
  explicit PositionImm(const ImmSettings & settings);

  /// \brief Add the measurement \p z taken at time \p t (see PositionKalman::update); nis is the
  /// smaller of the two models' values.
  Innovation update(double t, const Eigen::Vector3d & z);

  bool initialised() const { return initialised_; }
  double time() const { return t_; }

  /// \brief Combined estimate.
  const Eigen::Vector3d & position() const { return p_; }
  const Eigen::Vector3d & velocity() const { return v_; }
  const Eigen::Matrix<double, 6, 6> & covariance() const { return P_; }
  /// \brief Probability of the still model, in [0, 1].
  double still_probability() const { return mu_[1]; }

  /// \brief Position predicted \p horizon s after the last measurement (combined: p + v * horizon).
  Eigen::Vector3d predict(double horizon) const;
  /// \brief Covariance of predict(\p horizon), 3 x 3 (the combined covariance propagated with the
  /// constant-velocity model).
  Eigen::Matrix3d predict_covariance(double horizon) const;

  void reset();

private:
  void combine();

  ImmSettings s_;
  bool initialised_{false};
  int rejections_{0};
  double t_{0.0};
  Eigen::Matrix<double, 6, 1> x_[2];
  Eigen::Matrix<double, 6, 6> Px_[2];
  double mu_[2]{0.5, 0.5};
  Eigen::Vector3d p_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v_{Eigen::Vector3d::Zero()};
  Eigen::Matrix<double, 6, 6> P_{Eigen::Matrix<double, 6, 6>::Identity()};
};

/// \brief Constant angular velocity filter on an orientation (multiplicative / error-state).
///
/// Nominal state: orientation q and angular velocity w (base frame). The error state
/// [dtheta, dw] (rotation vector in the base frame, rad; rad/s) has the same structure and
/// covariance model as PositionKalman, so both filters use the same settings type. Prediction
/// q <- exp(w dt) q; residual of a measurement z: log(z q^-1) (the rotation from the predicted
/// orientation to z, angle <= pi, so a quaternion's sign does not matter).
class OrientationKalman
{
public:
  /// \throw std::invalid_argument for invalid \p settings.
  explicit OrientationKalman(const KalmanSettings & settings);

  /// \brief Add the measured orientation \p z taken at time \p t (see PositionKalman::update).
  Innovation update(double t, const Eigen::Quaterniond & z);

  bool initialised() const { return initialised_; }
  double time() const { return t_; }

  const Eigen::Quaterniond & orientation() const { return q_; }
  /// \brief Angular velocity in the base frame (rad/s).
  const Eigen::Vector3d & angular_velocity() const { return w_; }
  const Eigen::Matrix<double, 6, 6> & covariance() const { return P_; }

  /// \brief Orientation predicted \p horizon seconds after the last measurement.
  Eigen::Quaterniond predict(double horizon) const;
  /// \brief Covariance of the rotation vector of predict(\p horizon), 3 x 3.
  Eigen::Matrix3d predict_covariance(double horizon) const;

  void reset();

private:
  void propagate(double dt);

  KalmanSettings s_;
  bool initialised_{false};
  int rejections_{0};
  double t_{0.0};
  Eigen::Quaterniond q_{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d w_{Eigen::Vector3d::Zero()};
  Eigen::Matrix<double, 6, 6> P_{Eigen::Matrix<double, 6, 6>::Identity()};
};

/// \brief Rotation vector (axis * angle, angle in [0, pi]) of a unit quaternion.
Eigen::Vector3d rotation_vector(const Eigen::Quaterniond & q);

/// \brief Unit quaternion of a rotation vector.
Eigen::Quaterniond from_rotation_vector(const Eigen::Vector3d & v);

}  // namespace fer_handover

#endif  // FER_HANDOVER__CORE__KALMAN_HPP_
