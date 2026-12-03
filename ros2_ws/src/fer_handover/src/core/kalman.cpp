#include "fer_handover/core/kalman.hpp"

#include <algorithm>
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

// ---------------------------------------------------------------------------------- PositionImm

void ImmSettings::validate() const
{
  moving.validate();
  const auto ok = [](double v) { return std::isfinite(v) && v >= 0.0; };
  if (!ok(still_position_noise) || !ok(still_velocity_noise) || !ok(switch_rate))
  {
    throw std::invalid_argument("IMM settings must be finite and >= 0");
  }
}

PositionImm::PositionImm(const ImmSettings & settings) : s_(settings)
{
  s_.validate();
  reset();
}

void PositionImm::reset()
{
  initialised_ = false;
  rejections_ = 0;
  t_ = 0.0;
  for (int j = 0; j < 2; ++j)
  {
    x_[j].setZero();
    Px_[j] = initial_covariance(s_.moving);
  }
  mu_[0] = mu_[1] = 0.5;
  combine();
}

void PositionImm::combine()
{
  const Eigen::Matrix<double, 6, 1> x = mu_[0] * x_[0] + mu_[1] * x_[1];
  Matrix6 P = Matrix6::Zero();
  for (int j = 0; j < 2; ++j)
  {
    const Eigen::Matrix<double, 6, 1> d = x_[j] - x;
    P += mu_[j] * (Px_[j] + d * d.transpose());
  }
  p_ = x.head<3>();
  v_ = x.tail<3>();
  P_ = 0.5 * (P + P.transpose());
}

Innovation PositionImm::update(double t, const Eigen::Vector3d & z)
{
  Innovation out;
  const double vs = s_.still_velocity_noise;
  const auto start = [&]()
  {
    reset();
    for (int j = 0; j < 2; ++j)
    {
      x_[j].head<3>() = z;
    }
    Px_[1].block<3, 3>(3, 3) = vs * vs * Eigen::Matrix3d::Identity();
    t_ = t;
    initialised_ = true;
    combine();
  };
  if (!initialised_)
  {
    start();
    out.accepted = true;
    return out;
  }
  if (!(t > t_))
  {
    return out;
  }
  const double dt = t - t_;

  // Mixing with the Markov switching probabilities.
  const double ps = 1.0 - std::exp(-s_.switch_rate * dt);
  const double Pi[2][2] = {{1.0 - ps, ps}, {ps, 1.0 - ps}};
  double c[2];
  Eigen::Matrix<double, 6, 1> x0[2];
  Matrix6 P0[2];
  for (int j = 0; j < 2; ++j)
  {
    c[j] = std::max(Pi[0][j] * mu_[0] + Pi[1][j] * mu_[1], 1e-12);
    x0[j].setZero();
    for (int i = 0; i < 2; ++i)
    {
      x0[j] += Pi[i][j] * mu_[i] / c[j] * x_[i];
    }
    P0[j].setZero();
    for (int i = 0; i < 2; ++i)
    {
      const Eigen::Matrix<double, 6, 1> d = x_[i] - x0[j];
      P0[j] += Pi[i][j] * mu_[i] / c[j] * (Px_[i] + d * d.transpose());
    }
  }

  // Model-conditioned prediction: 0 constant velocity, 1 still (velocity 0, position random walk).
  Eigen::Matrix<double, 6, 1> xp[2];
  Matrix6 Pp[2];
  const Matrix6 F = transition(dt);
  xp[0] = F * x0[0];
  Pp[0] = F * P0[0] * F.transpose() + process_noise(s_.moving.process_noise, dt);
  Matrix6 Fs = Matrix6::Identity();
  Fs.block<3, 3>(3, 3).setZero();
  xp[1] = Fs * x0[1];
  Pp[1] = Fs * P0[1] * Fs.transpose();
  Pp[1].block<3, 3>(0, 0) += s_.still_position_noise * dt * Eigen::Matrix3d::Identity();
  Pp[1].block<3, 3>(3, 3) += vs * vs * Eigen::Matrix3d::Identity();

  // Innovations; the gate rejects only what every model finds an outlier.
  const double r = s_.moving.measurement_noise;
  const Eigen::Matrix3d R = r * r * Eigen::Matrix3d::Identity();
  Eigen::Matrix3d S[2];
  Eigen::Vector3d y[2];
  double nis[2];
  for (int j = 0; j < 2; ++j)
  {
    S[j] = Pp[j].block<3, 3>(0, 0) + R;
    y[j] = z - xp[j].head<3>();
    nis[j] = y[j].dot(S[j].ldlt().solve(y[j]));
  }
  const int likely = c[0] >= c[1] ? 0 : 1;
  out.nis = std::min(nis[0], nis[1]);
  out.residual = y[likely];
  if (s_.moving.gate > 0.0 && out.nis > s_.moving.gate)
  {
    if (s_.moving.max_rejections > 0 && ++rejections_ >= s_.moving.max_rejections)
    {
      start();  // the target really moved: start again from here
      out.restarted = true;
      out.accepted = true;
    }
    return out;
  }
  rejections_ = 0;

  // Model-conditioned update and likelihoods.
  double logl[2];
  for (int j = 0; j < 2; ++j)
  {
    const Eigen::LDLT<Eigen::Matrix3d> ldlt(S[j]);
    const Eigen::Matrix<double, 6, 3> PHt = Pp[j].block<6, 3>(0, 0);
    const Eigen::Matrix<double, 6, 3> K = ldlt.solve(PHt.transpose()).transpose();
    x_[j] = xp[j] + K * y[j];
    Matrix6 IKH = Matrix6::Identity();
    IKH.block<6, 3>(0, 0) -= K;
    Px_[j] = IKH * Pp[j] * IKH.transpose() + K * R * K.transpose();
    Px_[j] = 0.5 * (Px_[j] + Px_[j].transpose());
    logl[j] = -0.5 * nis[j] - 0.5 * std::log(std::max(S[j].determinant(), 1e-300));
  }
  const double m = std::max(logl[0], logl[1]);
  const double w0 = c[0] * std::exp(logl[0] - m);
  const double w1 = c[1] * std::exp(logl[1] - m);
  // A small floor keeps either model able to win back quickly.
  constexpr double FLOOR = 1e-4;
  mu_[0] = std::clamp(w0 / (w0 + w1), FLOOR, 1.0 - FLOOR);
  mu_[1] = 1.0 - mu_[0];
  t_ = t;
  combine();
  out.accepted = true;
  return out;
}

Eigen::Vector3d PositionImm::predict(double horizon) const { return p_ + horizon * v_; }

Eigen::Matrix3d PositionImm::predict_covariance(double horizon) const
{
  const Matrix6 F = transition(horizon);
  const Matrix6 P = F * P_ * F.transpose() + process_noise(s_.moving.process_noise, horizon);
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
