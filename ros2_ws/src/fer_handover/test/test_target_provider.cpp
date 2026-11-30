// TargetProvider (anticipation v1): distance blend with hysteresis, stop on retreat or leaving
// the workspace, resume when the hand is back.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>

#include "fer_handover/core/kalman.hpp"
#include "fer_handover/core/target_provider.hpp"

namespace fer_handover
{
namespace
{

constexpr double DT = 0.005;  // 200 Hz, the estimator's rate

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

TEST(TargetProvider, RetreatFreezesTheTargetWhereTheGripperStops)
{
  TargetSettings s;
  s.offset = {0.0, 0.0, 0.10};  // gripper 10 cm above the hand, as the Follow goal
  TargetProvider provider{s};
  const Eigen::Vector3d gripper{0.40, 0.0, 0.50};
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
  EXPECT_TRUE(goal.isApprox(Eigen::Vector3d(0.42, 0.0, 0.50), 1e-9));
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
  h.orientation = from_rotation_vector({0.0, 0.0, 0.3});
  h.angular_velocity = {0.0, 0.0, 1.0};
  const Target t = provider.update(h, {0.45, 0.0, 0.75}, Eigen::Vector3d::Zero());
  EXPECT_DOUBLE_EQ(t.weight, 1.0);
  EXPECT_NEAR(rotation_vector(t.orientation).z(), 0.3, 1e-9);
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

}  // namespace
}  // namespace fer_handover
