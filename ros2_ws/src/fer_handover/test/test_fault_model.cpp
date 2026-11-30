#include <gtest/gtest.h>

#include <stdexcept>

#include "fer_handover/core/fault_model.hpp"
#include "fer_handover/core/kalman.hpp"

namespace fer_handover
{

TEST(FaultInjector, NoFaultsPassesTheSampleThrough)
{
  FaultInjector f(FaultSettings{});
  const Eigen::Vector3d p(0.4, 0.1, 0.3);
  const Eigen::Quaterniond q(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()));
  for (int k = 0; k < 100; ++k)
  {
    const auto s = f.apply(k * 0.01, p, q);
    ASSERT_TRUE(s.publish);
    ASSERT_FALSE(s.outlier);
    ASSERT_TRUE(s.position.isApprox(p, 1e-12));
    ASSERT_LT(rotation_vector(s.orientation * q.conjugate()).norm(), 1e-9);
  }
}

TEST(FaultInjector, RatesMatchTheSettings)
{
  // 200 s at 100 Hz: dropouts start at 0.2/s and last 0.3 s, so ~6 % of the samples are dropped
  // (0.2 * 0.3 / (1 + 0.2 * 0.3)); outliers at 0.5/s, ~100 of them.
  FaultSettings s;
  s.position_noise = 0.001;
  s.dropout_rate = 0.2;
  s.dropout_duration = 0.3;
  s.outlier_rate = 0.5;
  s.seed = 11;
  FaultInjector f(s);
  double noise2 = 0.0;
  int clean = 0;
  for (int k = 0; k < 20000; ++k)
  {
    const auto out = f.apply(k * 0.01, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity());
    if (out.publish && !out.outlier)
    {
      noise2 += out.position.squaredNorm() / 3.0;
      ++clean;
    }
  }
  EXPECT_NEAR(static_cast<double>(f.dropped()) / f.samples(), 0.057, 0.02);
  EXPECT_NEAR(f.outliers(), 100, 30);
  EXPECT_NEAR(std::sqrt(noise2 / clean), 0.001, 0.0001);
}

TEST(FaultInjector, SameSeedSameFaults)
{
  FaultSettings s;
  s.position_noise = 0.002;
  s.dropout_rate = 0.5;
  s.outlier_rate = 1.0;
  s.seed = 3;
  FaultInjector a(s), b(s);
  for (int k = 0; k < 2000; ++k)
  {
    const auto x = a.apply(k * 0.01, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity());
    const auto y = b.apply(k * 0.01, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity());
    ASSERT_EQ(x.publish, y.publish);
    ASSERT_EQ(x.outlier, y.outlier);
    ASSERT_TRUE(x.position.isApprox(y.position) || x.position.norm() == 0.0);
  }
}

TEST(FaultSettings, RejectsNegativeValues)
{
  FaultSettings s;
  s.outlier_rate = -1.0;
  EXPECT_THROW(FaultInjector{s}, std::invalid_argument);
}

}  // namespace fer_handover
