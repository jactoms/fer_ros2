// TargetProvider (anticipation v1): distance blend with hysteresis, stop on retreat or leaving
// the workspace, resume when the hand is back.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "fer_handover/core/target_provider.hpp"

namespace fer_handover
{
namespace
{

constexpr double DT = 0.005;  // 200 Hz, the estimator's rate

/// Position along a minimum-jerk move at normalised time \p tau in [0, 1].
double minimum_jerk(double tau)
{
  const double t = std::clamp(tau, 0.0, 1.0);
  return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
}

/// Hand at \p p moving with \p v at time \p t.
HandState hand_at(double t, const Eigen::Vector3d & p, const Eigen::Vector3d & v = {0, 0, 0})
{
  HandState h;
  h.t = t;
  h.position = p;
  h.velocity = v;
  return h;
}

/// Run \p provider from t0 for \p duration on a hand moving with constant \p v from \p p0, the
/// gripper fixed at \p gripper. Returns the last target; \p each sees every one.
Target run(
  TargetProvider & provider, double t0, double duration, const Eigen::Vector3d & p0,
  const Eigen::Vector3d & v, const Eigen::Vector3d & gripper,
  const std::function<void(double, const Target &)> & each = {})
{
  Target out;
  const int n = static_cast<int>(std::round(duration / DT));
  for (int k = 0; k <= n; ++k)
  {
    const double t = t0 + k * DT;
    out = provider.update(hand_at(t, p0 + v * (t - t0), v), gripper, Eigen::Vector3d::Zero());
    if (each)
    {
      each(t, out);
    }
  }
  return out;
}

TEST(TargetSettings, RejectsValuesOutOfRange)
{
  const auto bad = [](const std::function<void(TargetSettings &)> & change)
  {
    TargetSettings s;
    change(s);
    return s;
  };
  EXPECT_NO_THROW(TargetSettings{}.validate());
  EXPECT_THROW(bad([](auto & s) { s.near = 0.3; }).validate(), std::invalid_argument);
  EXPECT_THROW(bad([](auto & s) { s.blend_rate = 0.0; }).validate(), std::invalid_argument);
  EXPECT_THROW(bad([](auto & s) { s.resume_distance = -0.01; }).validate(), std::invalid_argument);
  EXPECT_THROW(bad([](auto & s) { s.workspace_min.x() = 0.7; }).validate(), std::invalid_argument);
  EXPECT_THROW(bad([](auto & s) { s.horizon = -0.1; }).validate(), std::invalid_argument);
  EXPECT_THROW(
    bad([](auto & s) { s.exit_stop_distance = -0.01; }).validate(), std::invalid_argument);
  EXPECT_THROW(TargetProvider(bad([](auto & s) { s.resume_rate = 0.0; })), std::invalid_argument);
}

TEST(TargetProvider, FarAwayItAimsAtThePredictedHand)
{
  // Hand 40 cm from the gripper, moving sideways (along the base y axis at x = 0.45, y = 0: no
  // radial motion) at 0.3 m/s: lead 0.3 * 0.14 = 4.2 cm.
  TargetProvider provider{TargetSettings{}};
  const Target t = provider.update(
    hand_at(0.0, {0.45, 0.0, 0.35}, {0.0, 0.3, 0.0}), {0.45, 0.0, 0.75}, Eigen::Vector3d::Zero());
  EXPECT_EQ(t.mode, TargetMode::TRACKING);
  EXPECT_NEAR(t.distance, 0.40, 1e-9);
  EXPECT_DOUBLE_EQ(t.weight, 1.0);
  EXPECT_NEAR(t.radial_speed, 0.0, 1e-9);
  EXPECT_TRUE(t.position.isApprox(Eigen::Vector3d(0.45, 0.042, 0.35), 1e-9));
}

TEST(TargetProvider, TheLeadIsCapped)
{
  // 1.5 m/s * 0.14 s = 21 cm of lead, capped at 10 cm.
  TargetProvider provider{TargetSettings{}};
  const Target t = provider.update(
    hand_at(0.0, {0.45, 0.0, 0.35}, {0.0, 1.5, 0.0}), {0.45, 0.0, 0.75}, Eigen::Vector3d::Zero());
  EXPECT_NEAR((t.position - Eigen::Vector3d(0.45, 0.0, 0.35)).norm(), 0.10, 1e-9);
}

TEST(TargetProvider, BetweenNearAndFarItBlendsLinearly)
{
  // 22.5 cm: halfway between 15 and 30 cm -> weight 0.5, half the lead.
  TargetProvider provider{TargetSettings{}};
  const Target t = provider.update(
    hand_at(0.0, {0.45, 0.0, 0.35}, {0.0, 0.2, 0.0}), {0.45, 0.0, 0.575}, Eigen::Vector3d::Zero());
  EXPECT_NEAR(t.weight, 0.5, 1e-9);
  EXPECT_NEAR(t.position.y(), 0.5 * 0.2 * 0.14, 1e-9);
}

TEST(TargetProvider, NearItAimsAtTheHandUntilTheHandIsFarAgain)
{
  TargetProvider provider{TargetSettings{}};
  const Eigen::Vector3d hand{0.45, 0.0, 0.35};
  const Eigen::Vector3d sideways{0.0, 0.2, 0.0};
  // Gripper 10 cm away: below near -> the hand itself.
  Target t = run(provider, 0.0, 0.2, hand, sideways, hand + Eigen::Vector3d(0, 0, 0.10));
  EXPECT_DOUBLE_EQ(t.weight, 0.0);
  // 22.5 cm: would be 0.5 on the way in, but the near latch holds 0 (hysteresis).
  t = run(provider, 0.3, 0.5, hand, sideways, hand + Eigen::Vector3d(0, 0, 0.225));
  EXPECT_DOUBLE_EQ(t.weight, 0.0);
  EXPECT_NEAR((t.position - (hand + sideways * 0.5)).norm(), 0.0, 1e-9);
  // 40 cm: the latch opens; the weight rises at 2/s, not at once (the target does not jump):
  // 21 samples of 5 ms after the last one at 0.8 s -> 0.21.
  t = run(provider, 0.805, 0.1, hand, Eigen::Vector3d::Zero(), hand + Eigen::Vector3d(0, 0, 0.40));
  EXPECT_NEAR(t.weight, 0.21, 1e-9);
}

TEST(TargetProvider, TheWeightChangesAtMostAtTheBlendRate)
{
  TargetProvider provider{TargetSettings{}};
  const Eigen::Vector3d hand{0.45, 0.0, 0.35};
  run(provider, 0.0, 0.1, hand, {0, 0.3, 0}, hand + Eigen::Vector3d(0, 0, 0.10));  // weight 0
  double last_weight = 0.0;
  double max_step = 0.0;
  run(
    provider, 0.105, 1.0, hand, {0, 0.3, 0}, hand + Eigen::Vector3d(0, 0, 0.40),
    [&](double, const Target & t)
    {
      max_step = std::max(max_step, std::abs(t.weight - last_weight));
      last_weight = t.weight;
    });
  EXPECT_LE(max_step, 2.0 * DT + 1e-9);
  EXPECT_DOUBLE_EQ(last_weight, 1.0);
}

TEST(TargetProvider, ReachingTowardsTheRobotNeverStops)
{
  // A fast reach towards the base axis (radial speed -0.8 m/s): no retreat, no leaving.
  TargetProvider provider{TargetSettings{}};
  run(
    provider, 0.0, 0.5, {0.80, 0.0, 0.35}, {-0.8, 0.0, 0.0}, {0.40, 0.0, 0.60},
    [](double, const Target & t) { EXPECT_EQ(t.mode, TargetMode::TRACKING); });
}

TEST(TargetProvider, AShortPullBackDoesNotStop)
{
  // Away from the base at 0.3 m/s for 0.08 s, less than retreat_hold (0.1 s): keeps tracking.
  TargetProvider provider{TargetSettings{}};
  const Target t = run(provider, 0.0, 0.08, {0.40, 0.0, 0.35}, {0.3, 0, 0}, {0.40, 0.0, 0.50});
  EXPECT_EQ(t.mode, TargetMode::TRACKING);
}

TEST(TargetProvider, AHandPullingAwayIsReportedFromTheFirstSampleOn)
{
  // Before retreat_hold has passed: still TRACKING, but no velocity may be fed forward. It ends
  // with the pull-back.
  TargetProvider provider{TargetSettings{}};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.50};
  run(
    provider, 0.0, 0.08, {0.40, 0.0, 0.35}, {0.3, 0, 0}, gripper,
    [](double, const Target & t)
    {
      EXPECT_EQ(t.mode, TargetMode::TRACKING);
      EXPECT_TRUE(t.pulling_away);
    });
  EXPECT_FALSE(run(provider, 0.085, 0.0, {0.424, 0.0, 0.35}, {0, 0, 0}, gripper).pulling_away);
}

TEST(TargetProvider, AReachADriftAndAHandOutsideAreNotPullingAway)
{
  const auto pulls = [](const Eigen::Vector3d & p, const Eigen::Vector3d & v)
  {
    TargetProvider provider{TargetSettings{}};
    return run(provider, 0.0, 0.0, p, v, {0.40, 0.0, 0.50}).pulling_away;
  };
  EXPECT_FALSE(pulls({0.55, 0.0, 0.35}, {-0.8, 0.0, 0.0}));  // reach
  EXPECT_FALSE(pulls({0.40, 0.0, 0.35}, {0.03, 0.0, 0.0}));  // drift while presenting
  EXPECT_FALSE(pulls({0.80, 0.0, 0.35}, {0.5, 0.0, 0.0}));   // outside: Follow holds
}

TEST(TargetProvider, RetreatFreezesTheTargetWhereTheGripperStops)
{
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};  // gripper 10 cm above the hand, as the Follow goal
  TargetProvider provider{s};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.48};
  const Eigen::Vector3d gripper_velocity{0.2, 0.0, 0.0};
  std::optional<double> stopped_at;
  Target t;
  for (int k = 0; k <= 100; ++k)  // hand pulls back at 0.3 m/s for 0.5 s
  {
    const double time = k * DT;
    t = provider.update(
      hand_at(
        time, Eigen::Vector3d(0.40, 0.0, 0.35) + Eigen::Vector3d(0.3, 0, 0) * time,
        {0.3, 0.0, 0.0}),
      gripper, gripper_velocity);
    if (t.mode == TargetMode::STOPPED && !stopped_at)
    {
      stopped_at = time;
    }
  }
  ASSERT_TRUE(stopped_at.has_value());
  EXPECT_NEAR(*stopped_at, 0.10, DT + 1e-9);  // after retreat_hold
  EXPECT_EQ(t.mode, TargetMode::STOPPED);
  EXPECT_EQ(t.reason, StopReason::RETREAT);
  EXPECT_NEAR(t.radial_speed, 0.3, 1e-9);
  // Goal point (target + offset) = gripper + its velocity * freeze_lead (0.1 s): 2 cm ahead.
  const Eigen::Vector3d goal = t.position + t.orientation * s.offset;
  EXPECT_TRUE(goal.isApprox(Eigen::Vector3d(0.42, 0.0, 0.48), 1e-9));
}

/// The goal point frozen when a hand, 10 cm below its goal point, pulls back from the robot.
Eigen::Vector3d frozen_goal(TargetSettings s, const Eigen::Vector3d & gripper)
{
  s.offset = {0.0, 0.0, 0.10};
  TargetProvider provider{s};
  const Target t = run(provider, 0.0, 0.2, {0.40, 0.0, 0.30}, {0.3, 0.0, 0.0}, gripper);
  EXPECT_EQ(t.mode, TargetMode::STOPPED);
  return t.position + s.offset;
}

TEST(TargetProvider, AGripperAtTheEdgeFreezesTheTargetInsideTheWorkspace)
{
  // Outside the box Follow ignores the frozen goal and goes on to the retreating hand's last one.
  const TargetSettings s;
  const auto expect_goal = [&s](const Eigen::Vector3d & gripper, const Eigen::Vector3d & goal)
  {
    EXPECT_TRUE(frozen_goal(s, gripper).isApprox(goal, 1e-9))
      << gripper.transpose() << " -> " << frozen_goal(s, gripper).transpose();
  };
  expect_goal({0.28, 0.0, 0.505}, {0.28, 0.0, 0.495});     // above the top (W1 on the robot)
  expect_goal({0.28, 0.0, 0.50}, {0.28, 0.0, 0.495});      // on the wall: rounding must not decide
  expect_goal({0.24, 0.31, 0.52}, {0.255, 0.295, 0.495});  // a corner
  expect_goal({0.307, 0.0, 0.487}, {0.307, 0.0, 0.487});   // home: inside, stays
}

TEST(TargetProvider, AGripperBeyondTheReachLimitFreezesTheTargetWithinIt)
{
  TargetSettings s;
  s.workspace_reach_radius = 0.55;
  const Eigen::Vector3d gripper{0.45, 0.25, 0.45};  // in the box, 61 cm from the reach centre
  const Eigen::Vector3d goal = frozen_goal(s, gripper);
  EXPECT_LE((goal - s.workspace_reach_center).norm(), s.workspace_reach_radius - 0.004);
  EXPECT_TRUE((goal.array() >= s.workspace_min.array()).all());
  EXPECT_TRUE((goal.array() <= s.workspace_max.array()).all());
  EXPECT_LT((goal - gripper).norm(), 0.08);
}

/// A hand turned by 0.6 rad about x that pulls back at 0.3 m/s, the gripper where Follow's HOLD
/// keeps it (10 cm above the hand at the start): the target once stopped.
Target pull_back_turned(TargetProvider & provider, const Eigen::Vector3d & gripper)
{
  Target t;
  for (int k = 0; k <= 40; ++k)
  {
    const double time = k * DT;
    HandState h = hand_at(
      time, Eigen::Vector3d(0.40, 0.0, 0.35) + Eigen::Vector3d(0.3, 0, 0) * time, {0.3, 0.0, 0.0});
    h.orientation = Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitX());
    t = provider.update(h, gripper, Eigen::Vector3d::Zero());
  }
  return t;
}

TEST(TargetProvider, AnOffsetThatDoesNotTurnFreezesTheTargetAtTheGripperForHold)
{
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};
  s.offset_turns = false;  // Follow HOLD: its goal is target + offset, whatever the hand's turn
  TargetProvider provider{s};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.45};
  const Target t = pull_back_turned(provider, gripper);
  ASSERT_EQ(t.mode, TargetMode::STOPPED);
  EXPECT_TRUE((t.position + s.offset).isApprox(gripper, 1e-9));
  // The distance is Follow's too: the hand has moved 0.3 m/s x 0.2 s away.
  EXPECT_NEAR(t.distance, 0.06, 1e-9);

  // Turning the offset (FULL) would put HOLD's goal 2 x 0.1 m x sin(0.3) = 5.9 cm beside it.
  s.offset_turns = true;
  TargetProvider turning{s};
  const Target wrong = pull_back_turned(turning, gripper);
  ASSERT_EQ(wrong.mode, TargetMode::STOPPED);
  EXPECT_NEAR((wrong.position + s.offset - gripper).norm(), 0.0591, 1e-4);
}

TEST(TargetProvider, SetOffsetStartsAgainWithTheNewOffset)
{
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};
  TargetProvider provider{s};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.45};
  ASSERT_EQ(pull_back_turned(provider, gripper).mode, TargetMode::STOPPED);
  EXPECT_THROW(provider.set_offset({0.0, 0.0, NAN}, false), std::invalid_argument);
  EXPECT_TRUE(provider.settings().offset == s.offset);
  provider.set_offset({0.0, 0.0, 0.08}, false);
  const Target t =
    provider.update(hand_at(1.0, {0.40, 0.0, 0.35}), gripper, Eigen::Vector3d::Zero());
  EXPECT_EQ(t.mode, TargetMode::TRACKING);
  EXPECT_NEAR(t.distance, 0.02, 1e-9);
}

TEST(TargetProvider, PredictedToLeaveTheWorkspaceStops)
{
  // Goal near the box's +y face (y 0.25, face at 0.30), moving +y at 0.2 m/s. Radial speed
  // 0.2 * sin(atan2(0.25, 0.45)) = 0.097 m/s: below retreat_speed, above leave_speed. In 0.3 s
  // it would be at y 0.31 > 0.30: LEAVING after retreat_hold.
  TargetProvider provider{TargetSettings{}};
  const Target t = run(provider, 0.0, 0.12, {0.45, 0.25, 0.35}, {0, 0.2, 0}, {0.45, 0.25, 0.45});
  EXPECT_EQ(t.mode, TargetMode::STOPPED);
  EXPECT_EQ(t.reason, StopReason::LEAVING);
}

TEST(TargetProvider, ResumesAndGlidesBackWhenTheHandIsBack)
{
  TargetProvider provider{TargetSettings{}};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.50};
  Target t = run(provider, 0.0, 0.2, {0.40, 0.0, 0.40}, {0.3, 0, 0}, gripper);  // retreat
  ASSERT_EQ(t.mode, TargetMode::STOPPED);
  const Eigen::Vector3d frozen = t.position;
  const Eigen::Vector3d back{0.46, 0.0, 0.40};  // the hand stays still inside the box
  double resumed_at = -1.0, tracking_at = -1.0, max_step = 0.0;
  Eigen::Vector3d last = frozen;
  run(
    provider, 0.205, 1.5, back, Eigen::Vector3d::Zero(), gripper,
    [&](double time, const Target & each)
    {
      if (each.mode == TargetMode::RESUMING && resumed_at < 0.0)
      {
        resumed_at = time;
      }
      if (each.mode == TargetMode::TRACKING && tracking_at < 0.0)
      {
        tracking_at = time;
      }
      max_step = std::max(max_step, (each.position - last).norm());
      last = each.position;
    });
  // The streak can begin while the hand slows down (here at 0.175 s, the last time it got more
  // than resume_distance further away), so resume_hold (0.3 s) passes at about 0.475 s.
  EXPECT_NEAR(resumed_at, 0.475, 2 * DT);
  EXPECT_NEAR(tracking_at - resumed_at, 0.5, 2 * DT);  // glide at 2/s
  EXPECT_TRUE(last.isApprox(back, 1e-9));
  // No jump: per 5 ms at most 2/s * 5 ms of the frozen-to-live distance.
  EXPECT_LE(max_step, 2.0 * DT * (back - frozen).norm() + 1e-9);
}

TEST(TargetProvider, ANoisyStillHandResumes)
{
  // After a retreat the hand holds still with 1 mm position noise and +-0.1 m/s of velocity noise
  // (the estimator's at rest is +-0.05): positions decide, so it resumes after resume_hold.
  TargetProvider provider{TargetSettings{}};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.50};
  ASSERT_EQ(
    run(provider, 0.0, 0.2, {0.40, 0.0, 0.40}, {0.3, 0, 0}, gripper).mode, TargetMode::STOPPED);
  double resumed_at = -1.0;
  for (int k = 0; k < 200 && resumed_at < 0.0; ++k)
  {
    const double t = 0.205 + k * DT;
    const double n = std::sin(37.0 * k);  // deterministic noise in [-1, 1]
    HandState h = hand_at(
      t, Eigen::Vector3d(0.46 + 0.001 * n, 0.001 * std::cos(11.0 * k), 0.40), {0.1 * n, 0.0, 0.0});
    if (provider.update(h, gripper, Eigen::Vector3d::Zero()).mode == TargetMode::RESUMING)
    {
      resumed_at = t;
    }
  }
  EXPECT_GT(resumed_at, 0.0);
  EXPECT_LT(resumed_at, 0.205 + 0.3 + 0.05);
}

TEST(TargetProvider, AHandDriftingAwayDoesNotResume)
{
  // 5 cm/s away from the base (below retreat_speed): 1.5 cm per resume_hold > resume_distance.
  TargetProvider provider{TargetSettings{}};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.50};
  ASSERT_EQ(
    run(provider, 0.0, 0.2, {0.35, 0.0, 0.40}, {0.3, 0, 0}, gripper).mode, TargetMode::STOPPED);
  run(
    provider, 0.205, 1.5, {0.41, 0.0, 0.40}, {0.05, 0, 0}, gripper,
    [](double, const Target & each) { EXPECT_EQ(each.mode, TargetMode::STOPPED); });
}

TEST(TargetProvider, LeavingTheWorkspaceReleasesTheStop)
{
  // Retreat inside the box -> STOPPED. The hand goes on out of the box (x 0.70 > 0.60 + 0.02):
  // released, the live hand again (Follow holds the arm itself while the goal is outside).
  TargetProvider provider{TargetSettings{}};
  Target t = run(provider, 0.0, 0.2, {0.50, 0.0, 0.40}, {0.4, 0, 0}, {0.45, 0.0, 0.45});
  ASSERT_EQ(t.mode, TargetMode::STOPPED);
  t = run(provider, 0.205, 0.5, {0.70, 0.0, 0.40}, Eigen::Vector3d::Zero(), {0.45, 0.0, 0.45});
  EXPECT_EQ(t.mode, TargetMode::TRACKING);
  EXPECT_EQ(t.reason, StopReason::NONE);
  EXPECT_TRUE(t.position.isApprox(Eigen::Vector3d(0.70, 0.0, 0.40), 1e-9));
  // It comes back in towards the robot: followed at once, no resume delay.
  run(
    provider, 0.71, 0.5, {0.70, 0.0, 0.40}, {-0.4, 0, 0}, {0.45, 0.0, 0.45},
    [](double, const Target & each) { EXPECT_EQ(each.mode, TargetMode::TRACKING); });
}

TEST(TargetProvider, JustOutsideTheBoxStaysStopped)
{
  // 1 cm outside (within release_margin): still stopped, no flicker at the face.
  TargetProvider provider{TargetSettings{}};
  ASSERT_EQ(
    run(provider, 0.0, 0.2, {0.50, 0.0, 0.40}, {0.4, 0, 0}, {0.45, 0.0, 0.45}).mode,
    TargetMode::STOPPED);
  EXPECT_EQ(
    run(provider, 0.205, 0.5, {0.61, 0.0, 0.40}, Eigen::Vector3d::Zero(), {0.45, 0.0, 0.45}).mode,
    TargetMode::STOPPED);
}

TEST(TargetProvider, OutsideTheWorkspaceNothingStops)
{
  // The goal is outside the box (x 0.65 .. 0.80) and moves away fast: Follow holds anyway, so the
  // provider keeps tracking.
  TargetProvider provider{TargetSettings{}};
  run(
    provider, 0.0, 0.3, {0.65, 0.0, 0.40}, {0.5, 0, 0}, {0.45, 0.0, 0.45},
    [](double, const Target & each) { EXPECT_EQ(each.mode, TargetMode::TRACKING); });
}

TEST(TargetProvider, TheOrientationIsNeverPredicted)
{
  // Far away (weight 1) and turning at 1 rad/s: the target carries the hand's own orientation.
  TargetProvider provider{TargetSettings{}};
  HandState h = hand_at(0.0, {0.45, 0.0, 0.35});
  h.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
  h.angular_velocity = {0.0, 0.0, 1.0};
  const Target t = provider.update(h, {0.45, 0.0, 0.75}, Eigen::Vector3d::Zero());
  EXPECT_DOUBLE_EQ(t.weight, 1.0);
  EXPECT_NEAR(t.orientation.angularDistance(h.orientation), 0.0, 1e-9);
}

TEST(TargetProvider, SkippedTimeCountsInNoRule)
{
  // Away from the base at 0.3 m/s for 0.05 s, half of retreat_hold; then 2 s skipped (no usable
  // gripper pose). The next sample continues the streak at 0.055 s: still tracking. Without the
  // skip the 2 s gap would count as retreating and stop at once.
  TargetProvider provider{TargetSettings{}};
  TargetProvider unskipped{TargetSettings{}};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.50};
  for (auto * p : {&provider, &unskipped})
  {
    ASSERT_EQ(
      run(*p, 0.0, 0.05, {0.40, 0.0, 0.35}, {0.3, 0, 0}, gripper).mode, TargetMode::TRACKING);
  }
  provider.skip(2.0);
  const HandState later = hand_at(2.005, {0.415, 0.0, 0.35}, {0.3, 0.0, 0.0});
  EXPECT_EQ(provider.update(later, gripper, Eigen::Vector3d::Zero()).mode, TargetMode::TRACKING);
  EXPECT_EQ(unskipped.update(later, gripper, Eigen::Vector3d::Zero()).mode, TargetMode::STOPPED);
}

TEST(TargetProvider, ResetStartsAfresh)
{
  TargetProvider provider{TargetSettings{}};
  ASSERT_EQ(
    run(provider, 0.0, 0.2, {0.40, 0.0, 0.40}, {0.3, 0, 0}, {0.40, 0.0, 0.50}).mode,
    TargetMode::STOPPED);
  provider.reset();
  const Target t =
    provider.update(hand_at(5.0, {0.45, 0.0, 0.35}), {0.45, 0.0, 0.75}, Eigen::Vector3d::Zero());
  EXPECT_EQ(t.mode, TargetMode::TRACKING);
  EXPECT_DOUBLE_EQ(t.weight, 1.0);
}

// ---------------------------------------------------------------------------- anticipation v2

/// Far away (weight 1), hand at \p p with \p v; gripper 1 m above.
/// Hand at rest at \p p0 (goal point = gripper: aims at the hand) for 0.2 s, then pulling away with
/// \p v. Returns every target after the pull began; \p begin gets the target just before it.
std::vector<Target> pull_away(
  TargetProvider & provider, const Eigen::Vector3d & p0, const Eigen::Vector3d & v, double duration,
  Target * begin = nullptr)
{
  const Eigen::Vector3d gripper = p0 + provider.settings().offset;
  const Target before = run(provider, 0.0, 0.2, p0, Eigen::Vector3d::Zero(), gripper);
  if (begin)
  {
    *begin = before;
  }
  std::vector<Target> out;
  run(
    provider, 0.2 + DT, duration, p0 + v * DT, v, gripper,
    [&out](double, const Target & t) { out.push_back(t); });
  return out;
}

TEST(TargetProvider, HoldWhilePullingAwayKeepsTheTargetWhereThePullBegan)
{
  // hold_while_pulling_away: from the first sample of a retreat the target stays where it was,
  // instead of following the hand for retreat_hold; Follow then builds up no command towards the
  // leaving hand. The stop itself is unchanged.
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};
  s.hold_while_pulling_away = true;
  TargetProvider provider{s};
  Target begin;
  const Eigen::Vector3d p0{0.40, 0.0, 0.33};
  const auto targets = pull_away(provider, p0, {0.3, 0.0, 0.0}, 0.15, &begin);
  ASSERT_GE(targets.size(), 20u);
  bool stopped = false;
  for (const Target & t : targets)
  {
    if (t.mode == TargetMode::STOPPED)
    {
      stopped = true;
      continue;
    }
    EXPECT_TRUE(t.pulling_away);
    // At most one sample of the hand's motion (0.3 m/s x 5 ms) from where the pull began.
    EXPECT_LT((t.position - begin.position).norm(), 0.002) << t.position.transpose();
  }
  EXPECT_TRUE(stopped);
  EXPECT_EQ(targets.back().reason, StopReason::RETREAT);
}

TEST(TargetProvider, WithoutHoldTheTargetFollowsTheHandUntilTheStop)
{
  // The default: the position follows the leaving hand for retreat_hold (about 3 cm at 0.3 m/s).
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};
  TargetProvider provider{s};
  Target begin;
  const auto targets = pull_away(provider, {0.40, 0.0, 0.33}, {0.3, 0.0, 0.0}, 0.09, &begin);
  EXPECT_EQ(targets.back().mode, TargetMode::TRACKING);
  EXPECT_GT((targets.back().position - begin.position).norm(), 0.02);
}

TEST(TargetProvider, AShortPullBackWithHoldFollowsTheHandAgain)
{
  // A pull-back shorter than retreat_hold is no stop: the hold ends with it, the target is the
  // hand's again.
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};
  s.hold_while_pulling_away = true;
  TargetProvider provider{s};
  const Eigen::Vector3d p0{0.40, 0.0, 0.33};
  pull_away(provider, p0, {0.3, 0.0, 0.0}, 0.08);
  const Eigen::Vector3d hand = p0 + Eigen::Vector3d(0.3, 0.0, 0.0) * (0.08 + DT);
  const Target t = run(provider, 0.2 + 0.09, 0.02, hand, Eigen::Vector3d::Zero(), p0 + s.offset);
  EXPECT_EQ(t.mode, TargetMode::TRACKING);
  EXPECT_FALSE(t.pulling_away);
  EXPECT_LT((t.position - hand).norm(), 1e-6);
}

TEST(TargetProvider, AHandLeavingWithinTheHoldLeavesTheHeldPointAsTheLastInside)
{
  // C2: a hand near the box edge that leaves it before retreat_hold has passed. Outside the box
  // Follow holds the last goal inside: with the hold, the point where the pull began, near the
  // arm; without it, the leaving hand's goal at the edge.
  const auto last_inside = [](bool hold)
  {
    TargetSettings s;
    s.offset = {0.0, 0.0, 0.10};
    s.hold_while_pulling_away = hold;
    TargetProvider provider{s};
    const Eigen::Vector3d p0{0.57, 0.0, 0.33};  // goal point 3 cm inside the far wall (x 0.60)
    Target begin;
    const auto targets = pull_away(provider, p0, {1.5, 0.0, 0.0}, 0.1, &begin);
    Eigen::Vector3d last = begin.position + s.offset;
    for (const Target & t : targets)
    {
      const Eigen::Vector3d goal = t.position + s.offset;
      if (goal.x() <= s.workspace_max.x())
      {
        last = goal;
      }
    }
    return std::make_pair(last, Eigen::Vector3d(begin.position + s.offset));
  };
  const auto [held, start] = last_inside(true);
  EXPECT_LT((held - start).norm(), 0.008) << held.transpose();
  const auto [followed, start2] = last_inside(false);
  EXPECT_GT((followed - start2).norm(), 0.02) << followed.transpose();
}

/// Goal point Follow holds at the end of \p hands (its last goal inside the box), with the
/// gripper fixed at \p gripper; \p stops counts the samples with reason LEFT.
Eigen::Vector3d follow_holds(
  TargetProvider & provider, const std::vector<HandState> & hands, const Eigen::Vector3d & gripper,
  int * stops = nullptr)
{
  const TargetSettings & s = provider.settings();
  Eigen::Vector3d last = gripper;
  for (const HandState & h : hands)
  {
    const Target t = provider.update(h, gripper, Eigen::Vector3d::Zero());
    const Eigen::Vector3d goal = t.position + s.offset;
    if (
      (goal.array() >= s.workspace_min.array()).all() &&
      (goal.array() <= s.workspace_max.array()).all())
    {
      last = goal;
    }
    if (stops && t.reason == StopReason::LEFT)
    {
      ++*stops;
    }
  }
  return last;
}

TargetSettings exit_settings(double distance)
{
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};
  s.offset_turns = false;
  s.hold_while_pulling_away = true;
  s.exit_stop_distance = distance;
  return s;
}

/// A hand that reaches to (0.55, 0, 0.35), then no data for 0.2 s, then 20 cm outside the box.
std::vector<HandState> jump_after_a_gap()
{
  std::vector<HandState> hands;
  for (int k = 0; k <= 40; ++k)
  {
    hands.push_back(hand_at(k * DT, {0.55 + 0.1 * (0.2 - k * DT), 0.0, 0.35}, {-0.1, 0.0, 0.0}));
  }
  for (int k = 0; k <= 60; ++k)
  {
    hands.push_back(hand_at(0.4 + k * DT, {0.80, 0.0, 0.35}));
  }
  return hands;
}

TEST(TargetProvider, AJumpOutOfTheWorkspaceStopsAtTheGripper)
{
  // C2: after a gap in the hand's data the estimate is outside at once, no stop rule has fired.
  // Follow holds the last goal inside: the hand's from before the gap, 25 cm from the arm.
  const Eigen::Vector3d gripper{0.31, 0.0, 0.45};
  TargetProvider off{exit_settings(0.0)};
  EXPECT_GT((follow_holds(off, jump_after_a_gap(), gripper) - gripper).norm(), 0.20);
  TargetProvider on{exit_settings(0.05)};
  int stops = 0;
  EXPECT_LT((follow_holds(on, jump_after_a_gap(), gripper, &stops) - gripper).norm(), 1e-6);
  EXPECT_GE(stops * DT, 0.10 - DT);  // long enough for Follow to see it
  EXPECT_LE(stops * DT, 0.10 + 2 * DT);
}

TEST(TargetProvider, AFastExitStopsAtTheGripper)
{
  // C2: at 2 m/s the hand is outside before retreat_hold has passed; the gripper is still far.
  const Eigen::Vector3d gripper{0.31, 0.0, 0.45};
  std::vector<HandState> hands;
  for (int k = 0; k <= 60; ++k)
  {
    const double t = k * DT;
    hands.push_back(
      hand_at(t, {0.50 + 2.0 * std::max(0.0, t - 0.1), 0.0, 0.35}, {t > 0.1 ? 2.0 : 0.0, 0, 0}));
  }
  TargetProvider off{exit_settings(0.0)};
  EXPECT_GT((follow_holds(off, hands, gripper) - gripper).norm(), 0.15);
  TargetProvider on{exit_settings(0.05)};
  EXPECT_LT((follow_holds(on, hands, gripper) - gripper).norm(), 1e-6);
}

TEST(TargetProvider, AnExitNearTheGripperIsLeftToFollow)
{
  // The arm is at the hand: the last goal inside is as good as the frozen one, nothing changes.
  TargetProvider provider{exit_settings(0.05)};
  int stops = 0;
  follow_holds(provider, jump_after_a_gap(), {0.55, 0.0, 0.45}, &stops);
  EXPECT_EQ(stops, 0);
}

TEST(TargetProvider, AReachFromOutsideIsNoExit)
{
  // The normal start: outside, then in, with a goal that flickers by 5 mm across the wall.
  TargetProvider provider{exit_settings(0.05)};
  int stops = 0;
  std::vector<HandState> hands;
  for (int k = 0; k <= 200; ++k)
  {
    const double x = 0.70 - 0.15 * k * DT + (k % 2 ? 0.005 : 0.0);
    hands.push_back(hand_at(k * DT, {x, 0.0, 0.35}, {-0.15, 0.0, 0.0}));
  }
  follow_holds(provider, hands, {0.31, 0.0, 0.45}, &stops);
  EXPECT_EQ(stops, 0);
}

TEST(TargetProvider, AHandBackAfterAnExitStopIsFollowedAgain)
{
  TargetProvider provider{exit_settings(0.05)};
  const Eigen::Vector3d gripper{0.31, 0.0, 0.45};
  follow_holds(provider, jump_after_a_gap(), gripper);
  const Eigen::Vector3d hand{0.45, 0.0, 0.35};
  const Target t = run(provider, 0.71, 0.05, hand, Eigen::Vector3d::Zero(), gripper);
  EXPECT_EQ(t.mode, TargetMode::TRACKING);
  EXPECT_LT((t.position - hand).norm(), 1e-6);
  // A second exit stops again.
  int stops = 0;
  std::vector<HandState> hands;
  for (int k = 0; k <= 40; ++k)
  {
    hands.push_back(hand_at(0.80 + k * DT, {0.80, 0.0, 0.35}));
  }
  EXPECT_LT((follow_holds(provider, hands, gripper, &stops) - gripper).norm(), 1e-6);
  EXPECT_GT(stops, 0);
}

Target far_step(TargetProvider & provider, const HandState & hand)
{
  return provider.update(
    hand, hand.position + Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero());
}

TEST(TargetSettings, RejectsV2ValuesOutOfRange)
{
  TargetSettings s;
  s.reach_speed = 0.0;
  EXPECT_THROW(TargetProvider{s}, std::invalid_argument);
  s = TargetSettings();
  s.gate_speed_low = 0.3;
  s.gate_speed_high = 0.2;
  EXPECT_THROW(TargetProvider{s}, std::invalid_argument);
  s = TargetSettings();
  s.target_max_speed = -1.0;
  EXPECT_THROW(TargetProvider{s}, std::invalid_argument);
}

TEST(TargetProviderV2, DefaultsKeepTheV1Lead)
{
  TargetProvider provider{TargetSettings{}};
  const Target t = far_step(provider, hand_at(0.0, {0.45, 0.0, 0.35}, {-0.5, 0.0, 0.0}));
  EXPECT_NEAR(t.position.x(), 0.45 - 0.5 * 0.14, 1e-12);
  EXPECT_DOUBLE_EQ(t.horizon, 0.14);
  EXPECT_DOUBLE_EQ(t.gate, 1.0);
}

TEST(TargetProviderV2, TheLookAheadIsTheTimeToReachCapped)
{
  TargetSettings s;
  s.reach_horizon = true;
  s.max_lead = 1.0;
  s.delay = 0.1;
  s.reach_speed = 0.5;
  s.horizon_max = 0.6;
  TargetProvider provider{s};
  // Hand still: tau = delay + distance / reach_speed.
  Target t =
    provider.update(hand_at(0.0, {0.45, 0.0, 0.35}), {0.45, 0.0, 0.55}, Eigen::Vector3d::Zero());
  EXPECT_NEAR(t.horizon, 0.1 + 0.2 / 0.5, 1e-9);
  // Far away: capped.
  provider.reset();
  t = far_step(provider, hand_at(0.0, {0.45, 0.0, 0.35}, {-0.3, 0.0, 0.0}));
  EXPECT_DOUBLE_EQ(t.horizon, 0.6);
  EXPECT_NEAR(t.position.x(), 0.45 - 0.3 * 0.6, 1e-9);
}

TEST(TargetProviderV2, TheSpeedGateRemovesTheLeadOfAHandAtRest)
{
  TargetSettings s;
  s.gate_speed_low = 0.05;
  s.gate_speed_high = 0.20;
  TargetProvider provider{s};
  Target t = far_step(provider, hand_at(0.0, {0.45, 0.0, 0.35}, {0.04, 0.0, 0.0}));
  EXPECT_DOUBLE_EQ(t.gate, 0.0);
  EXPECT_DOUBLE_EQ(t.position.x(), 0.45);
  provider.reset();
  t = far_step(provider, hand_at(0.0, {0.45, 0.0, 0.35}, {0.5, 0.0, 0.0}));
  EXPECT_DOUBLE_EQ(t.gate, 1.0);
  EXPECT_NEAR(t.position.x(), 0.45 + 0.07, 1e-12);
}

TEST(TargetProviderV2, AnUncertainVelocityShrinksTheLead)
{
  TargetSettings s;
  s.gate_uncertainty = 1.0;
  TargetProvider provider{s};
  HandState h = hand_at(0.0, {0.45, 0.0, 0.35}, {-0.1, 0.0, 0.0});
  h.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();  // sigma 0.1 m/s per axis
  const Target uncertain = far_step(provider, h);
  provider.reset();
  h.velocity_covariance = 1e-6 * Eigen::Matrix3d::Identity();
  const Target certain = far_step(provider, h);
  EXPECT_LT(uncertain.gate, 0.3);
  EXPECT_GT(certain.gate, 0.99);
  EXPECT_GT(uncertain.position.x(), certain.position.x());  // less lead towards -x
}

TEST(TargetProviderV2, TheStandoffShortensTheLead)
{
  TargetSettings s;
  s.standoff = 0.03;
  TargetProvider provider{s};
  const Target t = far_step(provider, hand_at(0.0, {0.45, 0.0, 0.35}, {-0.5, 0.0, 0.0}));
  EXPECT_NEAR(t.position.x(), 0.45 - (0.07 - 0.03), 1e-12);
}

TEST(TargetProviderV2, SmoothingBoundsAJumpButNotTheHandsMotion)
{
  TargetSettings s;
  s.target_max_speed = 0.5;
  s.target_max_acceleration = 2.0;
  TargetProvider provider{s};
  // The hand moves at 0.4 m/s: the target follows it exactly (lead v x horizon), no lag.
  Target t;
  Eigen::Vector3d p(0.55, 0.0, 0.35);
  const Eigen::Vector3d v(-0.4, 0.0, 0.0);
  for (int k = 0; k < 100; ++k)
  {
    p += v * DT;
    t = far_step(provider, hand_at(k * DT, p, v));
  }
  EXPECT_NEAR(t.position.x(), p.x() + v.x() * 0.14, 1e-6);
  // The estimate jumps 10 cm (velocity 0): the target moves at <= 0.5 m/s and 2 m/s^2.
  provider.reset();
  Eigen::Vector3d last = far_step(provider, hand_at(0.0, {0.45, 0.0, 0.35})).position;
  double last_speed = 0.0, max_speed = 0.0, max_acc = 0.0;
  for (int k = 1; k < 200; ++k)
  {
    const Eigen::Vector3d now = far_step(provider, hand_at(k * DT, {0.35, 0.0, 0.35})).position;
    const double speed = (now - last).norm() / DT;
    max_speed = std::max(max_speed, speed);
    max_acc = std::max(max_acc, std::abs(speed - last_speed) / DT);
    last = now;
    last_speed = speed;
  }
  EXPECT_LE(max_speed, 0.5 + 1e-9);
  // The last sub-millimetre step can exceed the limit by up to a x dt (the offset rarely ends
  // exactly on the discrete braking curve).
  EXPECT_LE(max_acc, 2.0 * 1.15);
  EXPECT_NEAR(last.x(), 0.35, 1e-3);  // arrived within 1 s
}

// ------------------------------------------------------------------------ retreat references

/// A sequence of minimum-jerk moves (to, duration) and holds (duration, to = current) of the hand;
/// returns every mode the provider was in, with its reason.
struct Move
{
  Eigen::Vector3d to;
  double duration;
};
std::vector<std::pair<TargetMode, StopReason>> play(
  TargetProvider & provider, Eigen::Vector3d p, const std::vector<Move> & moves,
  const Eigen::Vector3d & gripper, double * stop_t = nullptr)
{
  std::vector<std::pair<TargetMode, StopReason>> modes;
  double t = 0.0;
  for (const Move & m : moves)
  {
    const Eigen::Vector3d a = p;
    for (double u = 0.0; u < m.duration - 1e-9; u += DT, t += DT)
    {
      const double tau = u / m.duration;
      const double rate = 30 * tau * tau * (1 - tau) * (1 - tau);
      const Eigen::Vector3d pos = a + (m.to - a) * minimum_jerk(tau);
      const Target out = provider.update(
        hand_at(t, pos, (m.to - a) * rate / m.duration), gripper, Eigen::Vector3d::Zero());
      if (modes.empty() || modes.back().first != out.mode)
      {
        modes.emplace_back(out.mode, out.reason);
        if (stop_t && out.mode == TargetMode::STOPPED && *stop_t < 0.0)
        {
          *stop_t = t;
        }
      }
    }
    p = m.to;
  }
  return modes;
}

bool stopped(const std::vector<std::pair<TargetMode, StopReason>> & modes, StopReason why)
{
  for (const auto & [m, r] : modes)
  {
    if (m == TargetMode::STOPPED && (why == StopReason::NONE || r == why))
    {
      return true;
    }
  }
  return false;
}

TargetSettings with(RetreatReference r)
{
  TargetSettings s;
  s.retreat_reference = r;
  return s;
}

const Eigen::Vector3d BODY(0.80, 0.0, 0.15), LEFT(0.45, -0.25, 0.31), RIGHT(0.45, 0.25, 0.31),
  MID(0.45, 0.0, 0.31), GRIP(0.45, 0.0, 0.36);

TEST(RetreatReference, TheBaseRuleStopsACrossingPastTheCentre)
{
  // v1's rule: crossing in front of the robot moves away from the base axis in its second half
  // (retreat, or leaving when it ends near the box wall).
  for (const auto & [from, to] : {std::pair{LEFT, RIGHT}, std::pair{RIGHT, LEFT}})
  {
    TargetProvider provider{with(RetreatReference::BASE)};
    EXPECT_TRUE(stopped(
      play(provider, BODY, {{from, 1.0}, {from, 1.0}, {to, 1.0}, {to, 1.0}}, GRIP),
      StopReason::NONE));
  }
}

TEST(RetreatReference, PersonDoesNotStopACrossing)
{
  for (const RetreatReference r : {RetreatReference::PERSON})
  {
    for (const auto & [from, to] : {std::pair{LEFT, RIGHT}, std::pair{RIGHT, LEFT}})
    {
      TargetProvider provider{with(r)};
      const auto modes =
        play(provider, BODY, {{from, 1.0}, {from, 1.0}, {to, 1.0}, {to, 1.0}}, GRIP);
      EXPECT_FALSE(stopped(modes, StopReason::NONE)) << "reference " << static_cast<int>(r);
    }
  }
}

TEST(RetreatReference, PersonDoesNotTakeACrossingForPullingAway)
{
  TargetSettings s;
  const auto pulls = [&s]
  {
    TargetProvider provider{s};
    return run(provider, 0.0, 0.0, {0.45, 0.15, 0.35}, {0.0, 0.6, 0.0}, {0.45, 0.15, 0.45})
      .pulling_away;
  };
  EXPECT_TRUE(pulls());  // base: past the centre the distance to the base axis grows
  s.retreat_reference = RetreatReference::PERSON;
  EXPECT_FALSE(pulls());
}

TEST(RetreatReference, EveryRuleStopsARealWithdraw)
{
  for (const RetreatReference r : {RetreatReference::BASE, RetreatReference::PERSON})
  {
    TargetProvider provider{with(r)};
    double stop_t = -1.0;
    const auto modes = play(provider, BODY, {{MID, 1.0}, {MID, 1.0}, {BODY, 0.8}}, GRIP, &stop_t);
    EXPECT_TRUE(stopped(modes, StopReason::NONE)) << "reference " << static_cast<int>(r);
    EXPECT_LT(stop_t, 2.0 + 0.35) << "reference " << static_cast<int>(r);  // early in the withdraw
  }
}

TEST(RetreatReference, AWithdrawAfterACrossingStillStops)
{
  for (const RetreatReference r : {RetreatReference::PERSON})
  {
    TargetProvider provider{with(r)};
    const auto modes = play(
      provider, BODY, {{LEFT, 1.0}, {LEFT, 0.5}, {RIGHT, 1.0}, {RIGHT, 1.0}, {BODY, 0.8}}, GRIP);
    ASSERT_FALSE(modes.empty());
    EXPECT_TRUE(stopped(modes, StopReason::NONE)) << "reference " << static_cast<int>(r);
  }
}

TEST(RetreatReference, APullBackStopsAndTheReturnResumes)
{
  for (const RetreatReference r : {RetreatReference::PERSON})
  {
    TargetProvider provider{with(r)};
    const Eigen::Vector3d back(0.58, 0.0, 0.31);
    const auto modes = play(
      provider, BODY, {{MID, 1.0}, {MID, 1.0}, {back, 0.6}, {back, 1.0}, {MID, 0.8}, {MID, 1.5}},
      GRIP);
    EXPECT_TRUE(stopped(modes, StopReason::RETREAT)) << "reference " << static_cast<int>(r);
    EXPECT_EQ(modes.back().first, TargetMode::TRACKING) << "reference " << static_cast<int>(r);
  }
}

TEST(RetreatReference, AHandPassingOutOfTheBoxSidewaysIsNotARetreat)
{
  // Crosses and keeps going out of the box at y = 0.30: no stop by the provider (Follow holds the
  // arm at the wall); a hand leaving towards the person is stopped (next test).
  for (const RetreatReference r : {RetreatReference::PERSON})
  {
    TargetProvider provider{with(r)};
    const auto modes = play(
      provider, BODY, {{LEFT, 1.0}, {LEFT, 0.5}, {Eigen::Vector3d(0.45, 0.45, 0.31), 1.0}}, GRIP);
    EXPECT_FALSE(stopped(modes, StopReason::NONE)) << "reference " << static_cast<int>(r);
  }
}

TEST(RetreatReference, AHandLeavingTowardsThePersonIsLeaving)
{
  // Presenting near the far wall, then a slow move out of the box towards the person (below the
  // retreat speed): the leaving rule stops it.
  for (const RetreatReference r : {RetreatReference::PERSON})
  {
    TargetProvider provider{with(r)};
    const Eigen::Vector3d edge(0.56, 0.0, 0.31), out(0.70, 0.0, 0.31);
    const auto modes = play(provider, BODY, {{edge, 1.0}, {edge, 1.0}, {out, 2.0}}, GRIP);
    EXPECT_TRUE(stopped(modes, StopReason::LEAVING)) << "reference " << static_cast<int>(r);
  }
}

TEST(TargetSettings, PersonDirectionNeedsAHorizontalComponent)
{
  TargetSettings s;
  s.person_direction = {0.0, 0.0, 1.0};
  EXPECT_THROW(TargetProvider{s}, std::invalid_argument);
}

}  // namespace
TEST(MeasurementFresh, AnEstimateIsFreshOnlyWhileARecentMeasurementExists)
{
  // No measurement yet: never fresh.
  EXPECT_FALSE(measurement_fresh(10.0, std::nullopt, 0.1));
  // The own filter stamps each estimate with its measurement: age 0.
  EXPECT_TRUE(measurement_fresh(10.0, 10.0, 0.1));
  // Within the timeout (one or a few missed samples).
  EXPECT_TRUE(measurement_fresh(10.1, 10.0, 0.1));
  // A filter that keeps predicting after the tracker stopped: fresh estimate, old measurement.
  EXPECT_FALSE(measurement_fresh(10.15, 10.0, 0.1));
  EXPECT_FALSE(measurement_fresh(12.0, 10.0, 0.1));
  // A measurement newer than the estimate (it arrived first) is fresh.
  EXPECT_TRUE(measurement_fresh(10.0, 10.02, 0.1));
}

}  // namespace fer_handover
