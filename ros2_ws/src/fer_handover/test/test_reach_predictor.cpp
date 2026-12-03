// ReachPredictor (anticipation v2): the end of a reach from a minimum-jerk fit, only past the
// peak speed and with a confidence ramp.

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <random>
#include <stdexcept>

#include "fer_handover/core/reach_predictor.hpp"

namespace fer_handover
{
namespace
{

constexpr double DT = 0.005;

/// Minimum-jerk speed profile factor dm/dtau.
double minimum_jerk_rate(double tau)
{
  if (tau <= 0.0 || tau >= 1.0)
  {
    return 0.0;
  }
  return 30.0 * tau * tau * (1.0 - tau) * (1.0 - tau);
}

struct Sample
{
  double t;
  Eigen::Vector3d p, v;
};

/// A minimum-jerk reach from \p a to \p b of duration \p T starting at \p t0, sampled at 200 Hz.
std::function<Sample(double)> reach(
  const Eigen::Vector3d & a, const Eigen::Vector3d & b, double t0, double T)
{
  return [=](double t)
  {
    const double tau = (t - t0) / T;
    return Sample{t, a + (b - a) * minimum_jerk(tau), (b - a) * minimum_jerk_rate(tau) / T};
  };
}

TEST(ReachSettings, RejectsValuesOutOfRange)
{
  ReachSettings s;
  s.stop_speed = 0.2;  // above onset_speed
  EXPECT_THROW(ReachPredictor{s}, std::invalid_argument);
  s = ReachSettings();
  s.full_progress = 0.5;  // below min_progress
  EXPECT_THROW(ReachPredictor{s}, std::invalid_argument);
  s = ReachSettings();
  s.max_duration = 0.2;
  EXPECT_THROW(ReachPredictor{s}, std::invalid_argument);
}

TEST(MinimumJerk, IsTheClassicProfile)
{
  EXPECT_DOUBLE_EQ(minimum_jerk(0.0), 0.0);
  EXPECT_DOUBLE_EQ(minimum_jerk(1.0), 1.0);
  EXPECT_DOUBLE_EQ(minimum_jerk(0.5), 0.5);
  EXPECT_DOUBLE_EQ(minimum_jerk(-1.0), 0.0);
  EXPECT_DOUBLE_EQ(minimum_jerk(2.0), 1.0);
}

TEST(ReachPredictor, PredictsTheEndOfACleanReachOnlyPastItsPeak)
{
  for (const double T : {0.6, 1.0, 1.4})
  {
    ReachPredictor rp{ReachSettings()};
    const Eigen::Vector3d a(0.80, 0.05, 0.15), b(0.45, -0.02, 0.31);
    const auto hand = reach(a, b, 0.5, T);
    double err_at_70 = -1.0, conf_at_85 = -1.0;
    for (int k = 0; k * DT < 0.5 + T + 0.5; ++k)
    {
      const Sample s = hand(k * DT);
      const ReachPrediction out = rp.update(s.t, s.p);
      const double tau = (s.t - 0.5) / T;
      if (tau < 0.5)
      {
        EXPECT_FALSE(out.valid) << "T " << T << " tau " << tau;
      }
      if (err_at_70 < 0.0 && tau >= 0.7)
      {
        ASSERT_TRUE(out.valid) << "T " << T;
        err_at_70 = (out.endpoint - b).norm();
      }
      if (conf_at_85 < 0.0 && tau >= 0.85)
      {
        conf_at_85 = out.confidence;
      }
    }
    EXPECT_LT(err_at_70, 0.01) << "T " << T;
    EXPECT_GT(conf_at_85, 0.99) << "T " << T;
  }
}

TEST(ReachPredictor, StaysCloseWithTrackerNoise)
{
  std::mt19937 rng(5);
  std::normal_distribution<double> pn(0.0, 0.001), vn(0.0, 0.05);
  ReachPredictor rp{ReachSettings()};
  const Eigen::Vector3d a(0.80, 0.0, 0.15), b(0.45, 0.10, 0.31);
  const auto hand = reach(a, b, 0.3, 1.0);
  double err = -1.0;
  for (int k = 0; k * DT < 2.0; ++k)
  {
    Sample s = hand(k * DT);
    s.p += Eigen::Vector3d(pn(rng), pn(rng), pn(rng));
    s.v += Eigen::Vector3d(vn(rng), vn(rng), vn(rng));
    const ReachPrediction out = rp.update(s.t, s.p);
    if (err < 0.0 && s.t >= 0.3 + 0.75 && out.valid)
    {
      err = (out.endpoint - b).norm();
    }
  }
  ASSERT_GE(err, 0.0);
  EXPECT_LT(err, 0.02);
}

TEST(ReachPredictor, AReachChangedInFlightConvergesOnTheNewEnd)
{
  // Target change: a second unit 0.15 m sideways starts at 0.8 s (superposition, Henis & Flash).
  // Until the change shows in the data the prediction points at the old end (nothing can know
  // better); once the second unit is past its peak it points at the new end.
  ReachPredictor rp{ReachSettings()};
  const Eigen::Vector3d a(0.80, 0.0, 0.15), b(0.45, 0.0, 0.31), shift(0.0, 0.15, 0.0);
  const auto first = reach(a, b, 0.3, 1.0);
  const auto second = reach(Eigen::Vector3d::Zero(), shift, 0.8, 0.7);
  const Eigen::Vector3d final_point = b + shift;
  int late = 0;
  for (int k = 0; k * DT < 2.5; ++k)
  {
    const Sample s1 = first(k * DT), s2 = second(k * DT);
    const ReachPrediction out = rp.update(s1.t, s1.p + s2.p);
    if (out.valid && s1.t > 1.4)
    {
      ++late;
      EXPECT_LT((out.endpoint - final_point).norm(), 0.03) << "t " << s1.t;
    }
  }
  EXPECT_GT(late, 0);
}

TEST(ReachPredictor, EndsTheReachWhenTheHandStops)
{
  ReachPredictor rp{ReachSettings()};
  const auto hand =
    reach(Eigen::Vector3d(0.8, 0.0, 0.15), Eigen::Vector3d(0.45, 0.0, 0.31), 0.2, 0.8);
  bool was_active = false;
  ReachPrediction out;
  for (int k = 0; k * DT < 2.0; ++k)
  {
    const Sample s = hand(k * DT);
    out = rp.update(s.t, s.p);
    was_active = was_active || rp.active();
  }
  EXPECT_TRUE(was_active);
  EXPECT_FALSE(rp.active());
  EXPECT_FALSE(out.valid);
}

}  // namespace
}  // namespace fer_handover
