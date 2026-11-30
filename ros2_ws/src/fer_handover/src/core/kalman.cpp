#include "fer_handover/core/kalman.hpp"

#include <cmath>
#include <stdexcept>

namespace fer_handover
{

namespace
{

using Matrix6 = Eigen::Matrix<double, 6, 6>;

/// Transition of the constant-velocity model over \p dt.
Matrix6 transition(double dt)
{
  Matrix6 F = Matrix6::Identity();
  F.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
  return F;
}

/// Process noise of white acceleration of spectral density \p q over \p dt.
Matrix6 process_noise(double q, double dt)
{
  Matrix6 Q = Matrix6::Zero();
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  Q.block<3, 3>(0, 0) = q * dt * dt * dt / 3.0 * I;
  Q.block<3, 3>(0, 3) = q * dt * dt / 2.0 * I;
  Q.block<3, 3>(3, 0) = q * dt * dt / 2.0 * I;
  Q.block<3, 3>(3, 3) = q * dt * I;
  return Q;
}

Matrix6 initial_covariance(const KalmanSettings & s)
{
  Matrix6 P = Matrix6::Zero();
  P.block<3, 3>(0, 0) = s.measurement_noise * s.measurement_noise * Eigen::Matrix3d::Identity();
  P.block<3, 3>(3, 3) = s.initial_velocity * s.initial_velocity * Eigen::Matrix3d::Identity();
  return P;
}

/// One measurement update of the error state for the residual \p y (H = [I 0]). Returns the
/// error-state correction and updates \p P (Joseph form, stays symmetric positive definite);
/// with the gate, fills \p out and leaves \p P alone if rejected.
bool correct(
  const KalmanSettings & s, Matrix6 & P, const Eigen::Vector3d & y, Innovation & out,
  Eigen::Matrix<double, 6, 1> & dx)
{
  const Eigen::Matrix3d R = s.measurement_noise * s.measurement_noise * Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d S = P.block<3, 3>(0, 0) + R;
  const Eigen::LDLT<Eigen::Matrix3d> ldlt(S);
  out.residual = y;
  out.nis = y.dot(ldlt.solve(y));
  if (s.gate > 0.0 && out.nis > s.gate)
  {
    return false;
  }
  const Eigen::Matrix<double, 6, 3> PHt = P.block<6, 3>(0, 0);
  const Eigen::Matrix<double, 6, 3> K = ldlt.solve(PHt.transpose()).transpose();
  dx = K * y;
  Matrix6 IKH = Matrix6::Identity();
  IKH.block<6, 3>(0, 0) -= K;
  P = IKH * P * IKH.transpose() + K * R * K.transpose();
  P = 0.5 * (P + P.transpose());
  return true;
}

}  // namespace

void KalmanSettings::validate() const
{
  const auto ok = [](double v) { return std::isfinite(v) && v >= 0.0; };
  if (!ok(process_noise) || !ok(measurement_noise) || !ok(initial_velocity) || !ok(gate))
  {
    throw std::invalid_argument("Kalman settings must be finite and >= 0");
  }
  if (!(measurement_noise > 0.0) || !(process_noise > 0.0))
  {
    throw std::invalid_argument("Kalman process_noise and measurement_noise must be > 0");
  }
  if (max_rejections < 0)
  {
    throw std::invalid_argument("Kalman max_rejections must be >= 0");
  }
}

Eigen::Vector3d rotation_vector(const Eigen::Quaterniond & q_in)
{
  Eigen::Quaterniond q = q_in.normalized();
  if (q.w() < 0.0)
  {
    q.coeffs() = -q.coeffs();
  }
  const Eigen::Vector3d v = q.vec();
  const double s = v.norm();
  if (s < 1e-12)
  {
    return 2.0 * v;
  }
  return v * (2.0 * std::atan2(s, q.w()) / s);
}

Eigen::Quaterniond from_rotation_vector(const Eigen::Vector3d & v)
{
  const double angle = v.norm();
  if (angle < 1e-12)
  {
    return Eigen::Quaterniond(1.0, 0.5 * v.x(), 0.5 * v.y(), 0.5 * v.z()).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, v / angle));
}

// ------------------------------------------------------------------------------ PositionKalman

PositionKalman::PositionKalman(const KalmanSettings & settings) : s_(settings)
{
  s_.validate();
  reset();
}

void PositionKalman::reset()
{
  initialised_ = false;
  rejections_ = 0;
  t_ = 0.0;
  p_.setZero();
  v_.setZero();
  P_ = initial_covariance(s_);
}

void PositionKalman::propagate(double dt)
{
  p_ += dt * v_;
  const Matrix6 F = transition(dt);
  P_ = F * P_ * F.transpose() + process_noise(s_.process_noise, dt);
}

Innovation PositionKalman::update(double t, const Eigen::Vector3d & z)
{
  Innovation out;
  if (!initialised_)
  {
    reset();
    p_ = z;
    t_ = t;
    initialised_ = true;
    out.accepted = true;
    return out;
  }
  if (!(t > t_))
  {
    return out;
  }
  // Propagate a copy: a rejected measurement must not move the filter's time.
  const Eigen::Vector3d p0 = p_;
  const Matrix6 P0 = P_;
  propagate(t - t_);
  Eigen::Matrix<double, 6, 1> dx;
  if (!correct(s_, P_, z - p_, out, dx))
  {
    p_ = p0;
    P_ = P0;
    if (s_.max_rejections > 0 && ++rejections_ >= s_.max_rejections)
    {
      reset();  // the target really moved: start again from here
      p_ = z;
      t_ = t;
      initialised_ = true;
      out.restarted = true;
      out.accepted = true;
    }
    return out;
  }
  rejections_ = 0;
  p_ += dx.head<3>();
  v_ += dx.tail<3>();
  t_ = t;
  out.accepted = true;
  return out;
}

Eigen::Vector3d PositionKalman::predict(double horizon) const { return p_ + horizon * v_; }

Eigen::Matrix3d PositionKalman::predict_covariance(double horizon) const
{
  const Matrix6 F = transition(horizon);
  const Matrix6 P = F * P_ * F.transpose() + process_noise(s_.process_noise, horizon);
  return P.block<3, 3>(0, 0);
}

// --------------------------------------------------------------------------- OrientationKalman

OrientationKalman::OrientationKalman(const KalmanSettings & settings) : s_(settings)
{
  s_.validate();
  reset();
}

void OrientationKalman::reset()
{
  initialised_ = false;
  rejections_ = 0;
  t_ = 0.0;
  q_.setIdentity();
  w_.setZero();
  P_ = initial_covariance(s_);
}

void OrientationKalman::propagate(double dt)
{
  q_ = (from_rotation_vector(dt * w_) * q_).normalized();
  const Matrix6 F = transition(dt);
  P_ = F * P_ * F.transpose() + process_noise(s_.process_noise, dt);
}

Innovation OrientationKalman::update(double t, const Eigen::Quaterniond & z_in)
{
  Innovation out;
  const Eigen::Quaterniond z = z_in.normalized();
  if (!initialised_)
  {
    reset();
    q_ = z;
    t_ = t;
    initialised_ = true;
    out.accepted = true;
    return out;
  }
  if (!(t > t_))
  {
    return out;
  }
  const Eigen::Quaterniond q0 = q_;
  const Matrix6 P0 = P_;
  propagate(t - t_);
  Eigen::Matrix<double, 6, 1> dx;
  if (!correct(s_, P_, rotation_vector(z * q_.conjugate()), out, dx))
  {
    q_ = q0;
    P_ = P0;
    if (s_.max_rejections > 0 && ++rejections_ >= s_.max_rejections)
    {
      reset();
      q_ = z;
      t_ = t;
      initialised_ = true;
      out.restarted = true;
      out.accepted = true;
    }
    return out;
  }
  rejections_ = 0;
  q_ = (from_rotation_vector(dx.head<3>()) * q_).normalized();
  w_ += dx.tail<3>();
  t_ = t;
  out.accepted = true;
  return out;
}

Eigen::Quaterniond OrientationKalman::predict(double horizon) const
{
  return (from_rotation_vector(horizon * w_) * q_).normalized();
}

Eigen::Matrix3d OrientationKalman::predict_covariance(double horizon) const
{
  const Matrix6 F = transition(horizon);
  const Matrix6 P = F * P_ * F.transpose() + process_noise(s_.process_noise, horizon);
  return P.block<3, 3>(0, 0);
}

}  // namespace fer_handover
