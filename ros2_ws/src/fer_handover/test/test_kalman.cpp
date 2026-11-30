#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include "fer_handover/core/kalman.hpp"

namespace fer_handover
{

namespace
{

constexpr double DT = 0.01;  // 100 Hz, as the hand simulation and a typical tracker

KalmanSettings settings(double q = 0.3, double r = 0.002)
{
  KalmanSettings s;
  s.process_noise = q;
  s.measurement_noise = r;
  return s;
}

/// Minimum-jerk position along x from 0 to \p d in \p T (s), and its speed.
double minjerk(double t, double d, double T, double * v = nullptr)
{
  const double u = std::min(std::max(t / T, 0.0), 1.0);
  if (v)
  {
    *v = d / T * 30.0 * u * u * (1.0 - u) * (1.0 - u);
  }
  return d * u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
}

double angle_between(const Eigen::Quaterniond & a, const Eigen::Quaterniond & b)
{
  return rotation_vector(a * b.conjugate()).norm();
}

}  // namespace

TEST(RotationVector, RoundTripAndSignInvariance)
{
  const Eigen::Vector3d v(0.3, -0.7, 1.1);
  const Eigen::Quaterniond q = from_rotation_vector(v);
  EXPECT_TRUE(rotation_vector(q).isApprox(v, 1e-12));
  Eigen::Quaterniond neg = q;
  neg.coeffs() = -neg.coeffs();  // the same rotation
  EXPECT_TRUE(rotation_vector(neg).isApprox(v, 1e-12));
  EXPECT_TRUE(rotation_vector(from_rotation_vector(Eigen::Vector3d(1e-14, 0, 0)))
                .isApprox(Eigen::Vector3d(1e-14, 0, 0), 1e-6));
}

TEST(PositionKalman, FirstMeasurementInitialises)
{
  PositionKalman f(settings());
  EXPECT_FALSE(f.initialised());
  const auto in = f.update(1.0, Eigen::Vector3d(0.4, 0.1, 0.3));
  EXPECT_TRUE(in.accepted);
  EXPECT_TRUE(f.initialised());
  EXPECT_TRUE(f.position().isApprox(Eigen::Vector3d(0.4, 0.1, 0.3)));
  EXPECT_NEAR(f.velocity().norm(), 0.0, 1e-12);
}

TEST(PositionKalman, FindsAConstantVelocityThroughNoise)
{
  // 2 s at 100 Hz, moving at (0.2, -0.1, 0.05) m/s, 2 mm noise per axis.
  PositionKalman f(settings(0.3, 0.002));
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 0.002);
  const Eigen::Vector3d v(0.2, -0.1, 0.05), p0(0.4, 0.0, 0.3);
  for (int k = 0; k <= 200; ++k)
  {
    const double t = k * DT;
    f.update(t, p0 + v * t + Eigen::Vector3d(noise(rng), noise(rng), noise(rng)));
  }
  // Within 3 standard deviations of the filter's own uncertainty (the model assumes white
  // acceleration, so on this exactly constant velocity it is pessimistic, never optimistic).
  const double sd_v = std::sqrt(f.covariance().block<3, 3>(3, 3).trace());
  const double sd_p = std::sqrt(f.covariance().block<3, 3>(0, 0).trace());
  EXPECT_LT((f.velocity() - v).norm(), 3.0 * sd_v);
  EXPECT_LT((f.position() - (p0 + v * 2.0)).norm(), 3.0 * sd_p);
  EXPECT_LT((f.velocity() - v).norm(), 0.05);  // m/s, absolute
}

TEST(PositionKalman, VelocityBeatsTodaysFiniteDifferenceOnAReach)
{
  // A 0.4 m minimum-jerk reach in 0.9 s with 1 mm noise (q 0.3, tuned on the scenario library). Today's estimate (Follow): finite
  // difference of consecutive samples through a 0.05 s first-order low-pass.
  PositionKalman f(settings(0.3, 0.001));
  std::mt19937 rng(2);
  std::normal_distribution<double> noise(0.0, 0.001);
  double fd = 0.0, last = 0.0, se_kf = 0.0, se_fd = 0.0;
  int n = 0;
  for (int k = 0; k <= 150; ++k)
  {
    const double t = k * DT;
    double v_true = 0.0;
    const double x = minjerk(t, 0.4, 0.9, &v_true) + noise(rng);
    f.update(t, Eigen::Vector3d(x, 0.0, 0.0));
    if (k > 0)
    {
      fd += DT / (0.05 + DT) * ((x - last) / DT - fd);
    }
    last = x;
    if (k >= 5)
    {
      se_kf += std::pow(f.velocity().x() - v_true, 2);
      se_fd += std::pow(fd - v_true, 2);
      ++n;
    }
  }
  const double rmse_kf = std::sqrt(se_kf / n), rmse_fd = std::sqrt(se_fd / n);
  EXPECT_LT(rmse_kf, rmse_fd) << "Kalman " << rmse_kf << " m/s, finite difference " << rmse_fd;
}

TEST(PositionKalman, InnovationsAreConsistentWithTheModel)
{
  // Data drawn from the filter's own model (white acceleration q, noise r): the normalised
  // innovation squared averages the measurement dimension, 3 (chi-square mean).
  const double q = 5.0, r = 0.002;
  KalmanSettings s = settings(q, r);
  s.gate = 0.0;
  double sum = 0.0;
  int n = 0;
  std::mt19937 rng(3);
  std::normal_distribution<double> unit(0.0, 1.0);
  for (int run = 0; run < 20; ++run)
  {
    PositionKalman f(s);
    Eigen::Vector3d p(0.4, 0.0, 0.3), v = Eigen::Vector3d::Zero();
    for (int k = 0; k <= 300; ++k)
    {
      // exact discretisation of the white-acceleration model over DT
      const Eigen::Vector3d a(unit(rng), unit(rng), unit(rng));
      const Eigen::Vector3d b(unit(rng), unit(rng), unit(rng));
      const double sv = std::sqrt(q * DT), c = std::sqrt(3.0) / 2.0;
      const Eigen::Vector3d dv = sv * a;
      const Eigen::Vector3d dp = v * DT + DT * sv * (0.5 * a + c / 3.0 * b);
      p += dp;
      v += dv;
      const auto in = f.update(k * DT, p + r * Eigen::Vector3d(unit(rng), unit(rng), unit(rng)));
      if (k >= 20)
      {
        sum += in.nis;
        ++n;
      }
    }
  }
  EXPECT_NEAR(sum / n, 3.0, 0.4);
}

TEST(PositionKalman, OutlierIsRejectedAndDoesNotMoveTheEstimate)
{
  PositionKalman f(settings(30.0, 0.002));
  for (int k = 0; k <= 100; ++k)
  {
    f.update(k * DT, Eigen::Vector3d(0.4, 0.0, 0.3));
  }
  const auto in = f.update(1.01, Eigen::Vector3d(0.5, 0.0, 0.3));  // 10 cm off for one sample
  EXPECT_FALSE(in.accepted);
  EXPECT_GT(in.nis, 16.27);
  EXPECT_LT((f.position() - Eigen::Vector3d(0.4, 0.0, 0.3)).norm(), 1e-6);
  const auto next = f.update(1.02, Eigen::Vector3d(0.4, 0.0, 0.3));
  EXPECT_TRUE(next.accepted);  // the stream continues normally
  EXPECT_LT((f.position() - Eigen::Vector3d(0.4, 0.0, 0.3)).norm(), 0.001);
}

TEST(PositionKalman, RealJumpIsTakenAfterMaxRejections)
{
  KalmanSettings s = settings(30.0, 0.002);
  s.max_rejections = 3;
  PositionKalman f(s);
  for (int k = 0; k <= 100; ++k)
  {
    f.update(k * DT, Eigen::Vector3d(0.4, 0.0, 0.3));
  }
  // The target jumps 10 cm and stays: rejected twice, taken on the third sample.
  const Eigen::Vector3d moved(0.5, 0.0, 0.3);
  EXPECT_FALSE(f.update(1.01, moved).accepted);
  EXPECT_FALSE(f.update(1.02, moved).accepted);
  const auto third = f.update(1.03, moved);
  EXPECT_TRUE(third.accepted);
  EXPECT_TRUE(third.restarted);
  EXPECT_TRUE(f.position().isApprox(moved, 1e-12));
}

TEST(PositionKalman, IgnoresSamplesThatAreNotNewer)
{
  PositionKalman f(settings());
  f.update(1.0, Eigen::Vector3d(0.4, 0.0, 0.3));
  f.update(1.01, Eigen::Vector3d(0.401, 0.0, 0.3));
  const Eigen::Vector3d before = f.position();
  EXPECT_FALSE(f.update(1.01, Eigen::Vector3d(9, 9, 9)).accepted);
  EXPECT_FALSE(f.update(0.5, Eigen::Vector3d(9, 9, 9)).accepted);
  EXPECT_TRUE(f.position().isApprox(before));
}

TEST(PositionKalman, PredictionExtrapolatesAndGrowsMoreUncertain)
{
  PositionKalman f(settings(30.0, 0.001));
  for (int k = 0; k <= 200; ++k)
  {
    f.update(k * DT, Eigen::Vector3d(0.1 * k * DT, 0.0, 0.3));  // 0.1 m/s in x
  }
  EXPECT_NEAR(f.predict(0.14).x() - f.position().x(), 0.014, 0.001);
  const double s0 = f.predict_covariance(0.0).trace();
  const double s1 = f.predict_covariance(0.14).trace();
  const double s2 = f.predict_covariance(0.5).trace();
  EXPECT_LT(s0, s1);
  EXPECT_LT(s1, s2);
}

TEST(OrientationKalman, FindsAConstantTurnRateAboutAnyAxisFromAnyStart)
{
  OrientationKalman f(settings(0.3, 0.005));
  const Eigen::Vector3d axis = Eigen::Vector3d(1, 1, 0.5).normalized();
  const Eigen::Quaterniond start(Eigen::AngleAxisd(2.0, Eigen::Vector3d::UnitZ()));
  std::mt19937 rng(4);
  std::normal_distribution<double> noise(0.0, 0.005);
  for (int k = 0; k <= 200; ++k)
  {
    const double t = k * DT;
    const Eigen::Quaterniond truth = from_rotation_vector(1.2 * t * axis) * start;
    Eigen::Quaterniond z =
      from_rotation_vector(Eigen::Vector3d(noise(rng), noise(rng), noise(rng))) * truth;
    if (k % 2)
    {
      z.coeffs() = -z.coeffs();  // sign flips, as from a tracker
    }
    f.update(t, z);
  }
  const double sd_w = std::sqrt(f.covariance().block<3, 3>(3, 3).trace());
  const double sd_q = std::sqrt(f.covariance().block<3, 3>(0, 0).trace());
  EXPECT_LT((f.angular_velocity() - 1.2 * axis).norm(), 3.0 * sd_w);
  EXPECT_LT(angle_between(f.orientation(), from_rotation_vector(2.4 * axis) * start), 3.0 * sd_q);
  EXPECT_LT((f.angular_velocity() - 1.2 * axis).norm(), 0.1);               // rad/s, absolute
  EXPECT_NEAR(angle_between(f.predict(0.1), f.orientation()), 0.12, 0.01);  // 1.2 rad/s for 0.1 s
}

TEST(OrientationKalman, OutlierRotationIsRejected)
{
  OrientationKalman f(settings(30.0, 0.005));
  const Eigen::Quaterniond still(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()));
  for (int k = 0; k <= 100; ++k)
  {
    f.update(k * DT, still);
  }
  const Eigen::Quaterniond wrong = from_rotation_vector(Eigen::Vector3d(0, 0.5, 0)) * still;
  EXPECT_FALSE(f.update(1.01, wrong).accepted);
  EXPECT_LT(angle_between(f.orientation(), still), 1e-6);
}

TEST(KalmanSettings, RejectsInvalidValues)
{
  KalmanSettings s;
  s.measurement_noise = 0.0;
  EXPECT_THROW(PositionKalman{s}, std::invalid_argument);
  s = KalmanSettings{};
  s.process_noise = std::nan("");
  EXPECT_THROW(OrientationKalman{s}, std::invalid_argument);
  s = KalmanSettings{};
  s.max_rejections = -1;
  EXPECT_THROW(s.validate(), std::invalid_argument);
}

}  // namespace fer_handover
