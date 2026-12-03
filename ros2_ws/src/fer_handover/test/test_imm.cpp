// PositionImm (anticipation v2): constant-velocity + still models; a still hand has a quiet
// velocity and a high still probability, a moving hand the opposite, and the switch is fast.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include "fer_handover/core/kalman.hpp"

namespace fer_handover
{
namespace
{

constexpr double DT = 0.005;  // 200 Hz

ImmSettings settings()
{
  ImmSettings s;
  s.moving.process_noise = 0.3;
  s.moving.measurement_noise = 0.001;
  return s;
}

/// Minimum-jerk position profile on [0, 1] (clamped), for the test reaches.
double minimum_jerk(double tau)
{
  const double x = std::clamp(tau, 0.0, 1.0);
  return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
}

double median(std::vector<double> v)
{
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

TEST(ImmSettings, RejectsValuesOutOfRange)
{
  ImmSettings s = settings();
  s.switch_rate = -1.0;
  EXPECT_THROW(PositionImm{s}, std::invalid_argument);
  s = settings();
  s.still_position_noise = std::nan("");
  EXPECT_THROW(PositionImm{s}, std::invalid_argument);
  s = settings();
  s.moving.measurement_noise = 0.0;
  EXPECT_THROW(PositionImm{s}, std::invalid_argument);
}

TEST(PositionImm, StillHandHasQuietVelocityAndHighStillProbability)
{
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 0.001);
  PositionImm imm(settings());
  PositionKalman cv(settings().moving);
  std::vector<double> v_imm, v_cv;
  const Eigen::Vector3d p(0.45, 0.0, 0.31);
  for (int k = 0; k < 600; ++k)
  {
    const Eigen::Vector3d z = p + Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    imm.update(k * DT, z);
    cv.update(k * DT, z);
    if (k > 200)
    {
      v_imm.push_back(imm.velocity().norm());
      v_cv.push_back(cv.velocity().norm());
    }
  }
  EXPECT_GT(imm.still_probability(), 0.9);
  EXPECT_LT(median(v_imm), 0.5 * median(v_cv)) << "IMM " << median(v_imm) << " CV " << median(v_cv);
  EXPECT_LT((imm.position() - p).norm(), 0.002);
}

TEST(PositionImm, MovingHandIsTrackedAsMoving)
{
  std::mt19937 rng(2);
  std::normal_distribution<double> noise(0.0, 0.001);
  PositionImm imm(settings());
  const Eigen::Vector3d v(-0.5, 0.1, 0.0);
  for (int k = 0; k < 200; ++k)
  {
    const double t = k * DT;
    imm.update(
      t,
      Eigen::Vector3d(0.8, 0.0, 0.3) + v * t + Eigen::Vector3d(noise(rng), noise(rng), noise(rng)));
  }
  EXPECT_LT(imm.still_probability(), 0.1);
  EXPECT_LT((imm.velocity() - v).norm(), 0.1);  // CV filter's moving error ~0.08 m/s (30 Nov)
}

TEST(PositionImm, SwitchesQuicklyAtTheStartAndEndOfAReach)
{
  // Still 1 s, a 0.4 m minimum-jerk reach in 1 s, still again.
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.001);
  PositionImm imm(settings());
  const Eigen::Vector3d a(0.8, 0.0, 0.15), b(0.45, 0.0, 0.31);
  double moving_at = -1.0, still_at = -1.0;
  for (int k = 0; k < 800; ++k)
  {
    const double t = k * DT;
    const Eigen::Vector3d p = a + (b - a) * minimum_jerk(t - 1.0);
    imm.update(t, p + Eigen::Vector3d(noise(rng), noise(rng), noise(rng)));
    if (moving_at < 0.0 && t > 1.0 && imm.still_probability() < 0.5)
    {
      moving_at = t;
    }
    if (still_at < 0.0 && t > 2.0 && imm.still_probability() > 0.5)
    {
      still_at = t;
    }
  }
  // The reach's speed passes 0.1 m/s about 0.15 s after its start (minimum jerk, 0.4 m in 1 s).
  ASSERT_GT(moving_at, 0.0);
  EXPECT_LT(moving_at - 1.0, 0.3);
  ASSERT_GT(still_at, 0.0);
  EXPECT_LT(still_at - 2.0, 0.3);
}

TEST(PositionImm, ProbabilitiesStayValidAndCovarianceSymmetricPositive)
{
  std::mt19937 rng(4);
  std::uniform_real_distribution<double> u(-0.2, 0.2);
  PositionImm imm(settings());
  for (int k = 0; k < 400; ++k)
  {
    const double t = k * DT;
    imm.update(t, Eigen::Vector3d(0.5 + 0.2 * std::sin(3.0 * t), u(rng) * 0.01, 0.3));
    ASSERT_GE(imm.still_probability(), 0.0);
    ASSERT_LE(imm.still_probability(), 1.0);
  }
  const auto & P = imm.covariance();
  EXPECT_LT((P - P.transpose()).norm(), 1e-12);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(P);
  EXPECT_GT(eig.eigenvalues().minCoeff(), 0.0);
}

TEST(PositionImm, GateRejectsAnOutlierAndRestartsOnAJump)
{
  PositionImm imm(settings());
  const Eigen::Vector3d p(0.45, 0.0, 0.31);
  for (int k = 0; k < 100; ++k)
  {
    imm.update(k * DT, p);
  }
  const Innovation out = imm.update(100 * DT, p + Eigen::Vector3d(0.1, 0.0, 0.0));
  EXPECT_FALSE(out.accepted);
  EXPECT_LT((imm.position() - p).norm(), 1e-3);
  imm.update(101 * DT, p);
  Innovation last;
  for (int k = 0; k < 3; ++k)
  {
    last = imm.update((102 + k) * DT, p + Eigen::Vector3d(0.1, 0.0, 0.0));
  }
  EXPECT_TRUE(last.restarted);
  EXPECT_LT((imm.position() - p - Eigen::Vector3d(0.1, 0.0, 0.0)).norm(), 1e-9);
}

TEST(PositionImm, IgnoresMeasurementsThatAreNotNewer)
{
  PositionImm imm(settings());
  imm.update(1.0, Eigen::Vector3d(0.4, 0.0, 0.3));
  const Innovation out = imm.update(1.0, Eigen::Vector3d(0.5, 0.0, 0.3));
  EXPECT_FALSE(out.accepted);
  EXPECT_DOUBLE_EQ(imm.position().x(), 0.4);
}

}  // namespace
}  // namespace fer_handover
