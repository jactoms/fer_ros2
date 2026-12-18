// SettledDetector: success = gripper near the hand's goal point and the hand still, for `hold`.

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "fer_handover/core/settled_detector.hpp"

namespace fer_handover
{
namespace
{

constexpr double DT = 0.005;

SettledSettings settings()
{
  SettledSettings s;
  s.offset = {0.0, 0.0, 0.1};
  return s;
}

TEST(SettledSettings, RejectsValuesOutOfRange)
{
  SettledSettings s = settings();
  s.hold = 0.0;
  EXPECT_THROW(SettledDetector{s}, std::invalid_argument);
  s = settings();
  s.max_distance = -0.01;
  EXPECT_THROW(SettledDetector{s}, std::invalid_argument);
}

TEST(SettledDetector, SettlesAfterTheHoldTimeOnce)
{
  SettledDetector d(settings());
  const Eigen::Vector3d hand(0.45, 0.0, 0.31), gripper = hand + Eigen::Vector3d(0.0, 0.003, 0.1);
  int rising = 0;
  double first = -1.0;
  for (int k = 0; k * DT < 1.0; ++k)
  {
    const Settled s = d.update(k * DT, hand, Eigen::Quaterniond::Identity(), gripper);
    rising += s.rising ? 1 : 0;
    if (s.settled && first < 0.0)
    {
      first = k * DT;
    }
  }
  EXPECT_EQ(rising, 1);
  EXPECT_NEAR(first, 0.30, 0.011);  // the stillness window and the hold both need 0.3 s
}

TEST(SettledDetector, AGripperTooFarNeverSettles)
{
  SettledDetector d(settings());
  const Eigen::Vector3d hand(0.45, 0.0, 0.31), gripper = hand + Eigen::Vector3d(0.0, 0.015, 0.1);
  bool any = false;
  for (int k = 0; k * DT < 1.0; ++k)
  {
    any = any || d.update(k * DT, hand, Eigen::Quaterniond::Identity(), gripper).settled;
  }
  EXPECT_FALSE(any);
}

TEST(SettledDetector, AMovingHandDoesNotSettleEvenWithTheGripperOnIt)
{
  // Gripper exactly on the goal point, hand moving at 0.1 m/s (30 mm per 0.3 s > 15 mm).
  SettledDetector d(settings());
  bool any = false;
  for (int k = 0; k * DT < 2.0; ++k)
  {
    const Eigen::Vector3d hand(0.45, -0.1 + 0.1 * k * DT, 0.31);
    any = any ||
          d.update(k * DT, hand, Eigen::Quaterniond::Identity(), hand + Eigen::Vector3d(0, 0, 0.1))
            .settled;
  }
  EXPECT_FALSE(any);
}

TEST(SettledDetector, ASlowlyDriftingHandStillSettles)
{
  // Presenting drift 2 cm/s (displaced and drifting hand): 6 mm per 0.3 s.
  SettledDetector d(settings());
  bool any = false;
  for (int k = 0; k * DT < 2.0; ++k)
  {
    const Eigen::Vector3d hand(0.45, 0.02 * k * DT, 0.31);
    any =
      any ||
      d.update(k * DT, hand, Eigen::Quaterniond::Identity(), hand + Eigen::Vector3d(0, 0.004, 0.1))
        .settled;
  }
  EXPECT_TRUE(any);
}

TEST(SettledDetector, ABreakRestartsTheHold)
{
  SettledDetector d(settings());
  const Eigen::Vector3d hand(0.45, 0.0, 0.31), on = hand + Eigen::Vector3d(0, 0, 0.1),
                                               off = hand + Eigen::Vector3d(0, 0.05, 0.1);
  double first = -1.0;
  for (int k = 0; k * DT < 1.5; ++k)
  {
    const double t = k * DT;
    const bool away = t > 0.2 && t < 0.25;  // 50 ms off the goal
    const Settled s = d.update(t, hand, Eigen::Quaterniond::Identity(), away ? off : on);
    if (s.settled && first < 0.0)
    {
      first = t;
    }
  }
  EXPECT_NEAR(first, 0.25 + 0.30, 0.011);
}

TEST(SettledDetector, TheOffsetTurnsWithTheHand)
{
  // Hand turned 90 deg about x: the 10 cm offset now points along -y.
  SettledDetector d(settings());
  const Eigen::Vector3d hand(0.45, 0.0, 0.31);
  const Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()));
  bool any = false;
  for (int k = 0; k * DT < 1.0; ++k)
  {
    any = any || d.update(k * DT, hand, q, hand + Eigen::Vector3d(0, -0.1, 0)).settled;
  }
  EXPECT_TRUE(any);
}

TEST(SettledDetector, TheOffsetDoesNotTurnForHold)
{
  // The same turned hand with Follow's HOLD: the gripper stays 10 cm above it.
  SettledSettings s = settings();
  s.offset_turns = false;
  SettledDetector hold(s), full(settings());
  const Eigen::Vector3d hand(0.45, 0.0, 0.31), above = hand + Eigen::Vector3d(0, 0, 0.1);
  const Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()));
  bool settled = false, wrong = false;
  for (int k = 0; k * DT < 1.0; ++k)
  {
    settled = settled || hold.update(k * DT, hand, q, above).settled;
    wrong = wrong || full.update(k * DT, hand, q, above).settled;
  }
  EXPECT_TRUE(settled);
  EXPECT_FALSE(wrong);
}

TEST(SettledDetector, SetOffsetStartsAgainWithTheNewOffset)
{
  SettledDetector d(settings());
  const Eigen::Vector3d hand(0.45, 0.0, 0.31), on = hand + Eigen::Vector3d(0, 0, 0.08);
  const auto settles = [&](double t0)
  {
    bool any = false;
    for (int k = 0; k * DT < 1.0; ++k)
    {
      any = any || d.update(t0 + k * DT, hand, Eigen::Quaterniond::Identity(), on).settled;
    }
    return any;
  };
  EXPECT_FALSE(settles(0.0));  // 2 cm below the 10 cm offset
  EXPECT_THROW(d.set_offset({0.0, 0.0, NAN}, true), std::invalid_argument);
  d.set_offset({0.0, 0.0, 0.08}, true);
  EXPECT_FALSE(d.update(2.0, hand, Eigen::Quaterniond::Identity(), on).settled);  // a full hold
  EXPECT_TRUE(settles(2.01));
}

TEST(SettledDetector, ResetStartsAgain)
{
  SettledDetector d(settings());
  const Eigen::Vector3d hand(0.45, 0.0, 0.31), on = hand + Eigen::Vector3d(0, 0, 0.1);
  for (int k = 0; k * DT < 1.0; ++k)
  {
    d.update(k * DT, hand, Eigen::Quaterniond::Identity(), on);
  }
  d.reset();
  EXPECT_FALSE(d.update(5.0, hand, Eigen::Quaterniond::Identity(), on).settled);
}

Settled event(bool rising, double distance)
{
  Settled s;
  s.rising = rising;
  s.settled = rising;
  s.distance = distance;
  return s;
}

TEST(ReleaseLatch, RejectsANegativeDistance)
{
  EXPECT_THROW(ReleaseLatch{-0.01}, std::invalid_argument);
  EXPECT_NO_THROW(ReleaseLatch{0.0});
}

TEST(ReleaseLatch, ReleasesOncePerHandover)
{
  // A hand that wobbles out of the 10 mm and settles again within the same handover: one release.
  ReleaseLatch latch(0.10);
  EXPECT_TRUE(latch.update(event(true, 0.005)));
  EXPECT_FALSE(latch.armed());
  EXPECT_FALSE(latch.update(event(false, 0.04)));
  EXPECT_FALSE(latch.update(event(true, 0.006)));
}

TEST(ReleaseLatch, RearmsWhenGripperAndHandPartForTheNextHandover)
{
  ReleaseLatch latch(0.10);
  EXPECT_TRUE(latch.update(event(true, 0.005)));
  EXPECT_FALSE(latch.update(event(false, 0.09)));  // not yet apart
  EXPECT_FALSE(latch.armed());
  EXPECT_FALSE(latch.update(event(false, 0.30)));  // the person left / the arm went home
  EXPECT_TRUE(latch.armed());
  EXPECT_TRUE(latch.update(event(true, 0.004)));  // next handover: released again, no reset
}

TEST(ReleaseLatch, ZeroDistanceStaysLatchedUntilReset)
{
  ReleaseLatch latch(0.0);
  EXPECT_TRUE(latch.update(event(true, 0.005)));
  EXPECT_FALSE(latch.update(event(false, 1.0)));
  EXPECT_FALSE(latch.update(event(true, 0.005)));
  latch.reset();
  EXPECT_TRUE(latch.update(event(true, 0.005)));
}

TEST(ReleaseLatch, WorksWithTheDetectorOverTwoHandovers)
{
  // Detector + latch over two handovers in a row without a reset: two releases.
  SettledDetector d(settings());
  ReleaseLatch latch(0.10);
  const Eigen::Vector3d hand(0.45, 0.0, 0.31), on = hand + Eigen::Vector3d(0, 0, 0.1);
  const Eigen::Vector3d home(0.31, 0.0, 0.49);
  int releases = 0;
  double t = 0.0;
  for (int phase = 0; phase < 4; ++phase)
  {
    const Eigen::Vector3d & gripper = phase % 2 == 0 ? on : home;  // at the hand, home, at the hand
    for (int k = 0; k * DT < 1.0; ++k, t += DT)
    {
      releases += latch.update(d.update(t, hand, Eigen::Quaterniond::Identity(), gripper)) ? 1 : 0;
    }
  }
  EXPECT_EQ(releases, 2);
}

}  // namespace
}  // namespace fer_handover
