#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <stdexcept>

#include "fer_moveit/core/follow_law.hpp"

namespace fer_moveit
{

namespace
{

Eigen::Isometry3d at(double x, double y, double z)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

}  // namespace

TEST(FollowLaw, NoMotionAtAStillGoal)
{
  const auto twist = follow_twist(at(0.4, 0, 0.5), at(0.4, 0, 0.5), Eigen::Vector3d::Zero(), {});
  EXPECT_NEAR(twist.norm(), 0.0, 1e-12);
}

TEST(FollowLaw, VelocityIsGainTimesError)
{
  // 10 cm behind, gain 2/s: 0.2 m/s towards the goal.
  const auto twist = follow_twist(at(0.4, 0, 0.5), at(0.5, 0, 0.5), Eigen::Vector3d::Zero(), {});
  EXPECT_NEAR(twist(0), 0.2, 1e-12);
  EXPECT_NEAR(twist(1), 0.0, 1e-12);
  EXPECT_NEAR(twist(2), 0.0, 1e-12);
}

TEST(FollowLaw, NoSpeedCapByDefault)
{
  // 30 cm in x and 40 cm in y, gain 2/s: 1 m/s, not capped (the joint limits act downstream).
  const FollowGains gains;
  EXPECT_EQ(gains.max_speed, 0.0);
  EXPECT_EQ(gains.max_rotation_speed, 0.0);
  const auto twist = follow_twist(at(0, 0, 0), at(0.3, 0.4, 0), Eigen::Vector3d::Zero(), gains);
  EXPECT_NEAR(twist.head<3>().norm(), 1.0, 1e-12);
  Eigen::Isometry3d turned = at(0, 0, 0);
  turned.rotate(Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitX()));
  EXPECT_NEAR(
    follow_twist(at(0, 0, 0), turned, Eigen::Vector3d::Zero(), gains).tail<3>().norm(), 2.0, 1e-12);
}

TEST(FollowLaw, SpeedIsCappedKeepingTheDirection)
{
  // 30 cm in x and 40 cm in y: 1 m/s uncapped, 0.25 m/s capped, direction (0.6, 0.8).
  FollowGains gains;
  gains.max_speed = 0.25;
  const auto twist = follow_twist(at(0, 0, 0), at(0.3, 0.4, 0), Eigen::Vector3d::Zero(), gains);
  EXPECT_NEAR(twist.head<3>().norm(), 0.25, 1e-12);
  EXPECT_NEAR(twist(0), 0.15, 1e-12);
  EXPECT_NEAR(twist(1), 0.20, 1e-12);
}

TEST(FollowLaw, FeedforwardKeepsUpWithAMovingGoal)
{
  // On the goal, the goal moves at 0.1 m/s in y: the TCP moves with it, no lag.
  const auto twist = follow_twist(at(0.4, 0, 0.5), at(0.4, 0, 0.5), Eigen::Vector3d(0, 0.1, 0), {});
  EXPECT_NEAR(twist(1), 0.1, 1e-12);
  EXPECT_NEAR(twist(0), 0.0, 1e-12);
}

TEST(FollowLaw, RotatesTowardsTheGoalOrientation)
{
  Eigen::Isometry3d goal = at(0.4, 0, 0.5);
  goal.rotate(Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ()));
  const auto twist = follow_twist(at(0.4, 0, 0.5), goal, Eigen::Vector3d::Zero(), {});
  EXPECT_NEAR(twist(5), 0.2, 1e-12);  // 0.1 rad about z, gain 2/s
  EXPECT_NEAR(twist.head<3>().norm(), 0.0, 1e-12);
}

TEST(FollowLaw, AngularSpeedIsCapped)
{
  Eigen::Isometry3d goal = at(0, 0, 0);
  goal.rotate(Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitX()));
  FollowGains gains;
  gains.max_rotation_speed = 0.5;
  const auto twist = follow_twist(at(0, 0, 0), goal, Eigen::Vector3d::Zero(), gains);
  EXPECT_NEAR(twist.tail<3>().norm(), 0.5, 1e-12);
  EXPECT_GT(twist(3), 0.0);
}

TEST(ApproachSpeed, OffIsGainTimesDistance)
{
  const FollowGains gains;  // approach_acceleration 0
  for (const double d : {0.0, 0.01, 0.3, 2.0})
  {
    EXPECT_NEAR(approach_speed(d, gains), 2.0 * d, 1e-12);
  }
}

TEST(ApproachSpeed, ProportionalNearTheGoalSquareRootFarAway)
{
  FollowGains gains;
  gains.approach_acceleration = 1.0;  // switch at d0 = a / gain² = 0.25 m
  EXPECT_NEAR(approach_speed(0.1, gains), 0.2, 1e-12);
  EXPECT_NEAR(approach_speed(0.25, gains), 0.5, 1e-12);
  EXPECT_NEAR(approach_speed(1.0, gains), std::sqrt(2.0 * (1.0 - 0.125)), 1e-12);
  EXPECT_LT(approach_speed(1.0, gains), 2.0 * 1.0);  // slower than the plain law
}

TEST(ApproachSpeed, ContinuousWithAContinuousSlopeAtTheSwitch)
{
  FollowGains gains;
  gains.approach_acceleration = 1.5;
  const double d0 = 1.5 / 4.0;
  const double h = 1e-7;
  EXPECT_NEAR(approach_speed(d0 - h, gains), approach_speed(d0 + h, gains), 1e-6);
  const double below = (approach_speed(d0, gains) - approach_speed(d0 - h, gains)) / h;
  const double above = (approach_speed(d0 + h, gains) - approach_speed(d0, gains)) / h;
  EXPECT_NEAR(below, 2.0, 1e-4);
  EXPECT_NEAR(above, 2.0, 1e-4);
}

TEST(ApproachSpeed, CanAlwaysBrakeToZeroBeforeTheGoal)
{
  // Stopping distance v² / 2a at the commanded speed never exceeds the distance left.
  FollowGains gains;
  gains.approach_acceleration = 0.8;
  for (double d = 0.0; d < 3.0; d += 0.001)
  {
    const double v = approach_speed(d, gains);
    EXPECT_LE(v * v / (2.0 * 0.8), d + 1e-12) << "d = " << d;
  }
}

TEST(FollowLaw, ApproachSpeedAlongTheErrorPlusFeedforwardThenCapped)
{
  FollowGains gains;
  gains.approach_acceleration = 1.0;
  gains.max_speed = 10.0;
  // 0.6 m off along (3, 4, 0) / 5, goal moving at 0.1 m/s in z.
  const auto twist =
    follow_twist(at(0, 0, 0), at(0.36, 0.48, 0), Eigen::Vector3d(0, 0, 0.1), gains);
  const double s = approach_speed(0.6, gains);
  EXPECT_NEAR(twist(0), 0.6 * s, 1e-12);
  EXPECT_NEAR(twist(1), 0.8 * s, 1e-12);
  EXPECT_NEAR(twist(2), 0.1, 1e-12);
  gains.max_speed = 0.25;
  EXPECT_NEAR(
    follow_twist(at(0, 0, 0), at(0.36, 0.48, 0), Eigen::Vector3d::Zero(), gains).head<3>().norm(),
    0.25, 1e-12);
}

TEST(FollowLaw, ApproachOvershootsLessOnADelayedAccelerationLimitedArm)
{
  // 1-D TCP 0.5 m from a still goal; the arm reaches each commanded speed 0.2 s late and at
  // most 1 m/s². The plain law commands speeds it cannot brake from in time and overshoots
  // (about 26 mm); the brake-aware law at the arm's deceleration a third of that.
  auto overshoot = [](double approach_acceleration)
  {
    FollowGains gains;
    gains.max_speed = 10.0;
    gains.approach_acceleration = approach_acceleration;
    const double dt = 0.001, delay = 0.2, accel = 1.0;
    std::deque<double> in_flight(static_cast<size_t>(delay / dt), 0.0);
    double x = 0.0, v = 0.0, worst = 0.0;
    for (int i = 0; i < 6000; ++i)
    {
      in_flight.push_back(
        follow_twist(at(x, 0, 0), at(0.5, 0, 0), Eigen::Vector3d::Zero(), gains)(0));
      const double command = in_flight.front();
      in_flight.pop_front();
      v += std::clamp(command - v, -accel * dt, accel * dt);
      x += v * dt;
      worst = std::max(worst, x - 0.5);
    }
    return worst;
  };
  const double plain = overshoot(0.0);
  const double brake_aware = overshoot(1.0);
  EXPECT_GT(plain, 0.015);
  EXPECT_LT(brake_aware, 0.5 * plain);
}

TEST(Workspace, ContainsItsInsideAndItsWall)
{
  const auto box = Workspace::from({0.25, -0.3, 0.25}, {0.6, 0.3, 0.5});
  EXPECT_TRUE(box.contains({0.4, 0.1, 0.4}));
  EXPECT_TRUE(box.contains({0.6, -0.3, 0.5}));  // a corner
}

TEST(Workspace, DoesNotContainWhatIsOutsideOnAnyAxis)
{
  const auto box = Workspace::from({0.25, -0.3, 0.25}, {0.6, 0.3, 0.5});
  EXPECT_FALSE(box.contains({0.7, 0.0, 0.4}));
  EXPECT_FALSE(box.contains({0.4, -0.31, 0.4}));
  EXPECT_FALSE(box.contains({0.4, 0.0, 0.51}));
}

TEST(Workspace, AReachLimitCutsTheBoxsFarCorners)
{
  // Wide box with its reach sphere: low and near points are in, the far high corner
  // (unreachable with the gripper down) is out, and radius 0 means the box alone.
  const auto wide =
    Workspace::from({0.30, -0.35, 0.22}, {0.70, 0.35, 0.65}, {0.0, 0.0, 0.123}, 0.77);
  EXPECT_TRUE(wide.contains({0.65, 0.35, 0.25}));
  EXPECT_TRUE(wide.contains({0.40, 0.30, 0.60}));
  EXPECT_FALSE(wide.contains({0.65, 0.35, 0.60}));
  EXPECT_FALSE(wide.contains({0.70, 0.0, 0.50}));
  const auto box = Workspace::from({0.30, -0.35, 0.22}, {0.70, 0.35, 0.65}, {0.0, 0.0, 0.0}, 0.0);
  EXPECT_TRUE(box.contains({0.70, 0.35, 0.65}));
  EXPECT_THROW(Workspace::from({0, 0, 0}, {1, 1, 1}, {0.0, 0.0}, 0.5), std::invalid_argument);
}

TEST(Workspace, RejectsABoxThatIsNotOne)
{
  EXPECT_THROW(Workspace::from({0.0, 0.0}, {1.0, 1.0, 1.0}), std::invalid_argument);
  EXPECT_THROW(Workspace::from({0.0, 0.0, 0.5}, {1.0, 1.0, 0.5}), std::invalid_argument);
}

namespace
{

Eigen::Matrix3d turn(double angle, const Eigen::Vector3d & axis)
{
  return Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
}

/// Angle (rad) between two orientations.
double angle_between(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  return Eigen::AngleAxisd(a * b.transpose()).angle();
}

}  // namespace

TEST(FollowGoal, BothModesGiveTheSamePoseAtGoalStart)
{
  // Hand turned 90° about z at goal start, TCP pointing down: no turn of the TCP at the start in
  // either mode, and the offset is taken in the hand's frame of that moment.
  Eigen::Isometry3d hand = at(0.4, 0.0, 0.3);
  hand.linear() = turn(M_PI / 2.0, Eigen::Vector3d::UnitZ());
  const Eigen::Matrix3d tcp_start = turn(M_PI, Eigen::Vector3d::UnitX());
  const Eigen::Isometry3d offset = at(0.1, 0.0, 0.1);
  for (const auto mode : {OrientationMode::HOLD, OrientationMode::FULL})
  {
    const auto goal = follow_goal(hand, hand.linear(), offset, tcp_start, mode);
    EXPECT_TRUE(goal.translation().isApprox(Eigen::Vector3d(0.4, 0.1, 0.4), 1e-12));
    EXPECT_NEAR(angle_between(goal.linear(), tcp_start), 0.0, 1e-12);
  }
}

TEST(FollowGoal, HoldIgnoresTheTurningForTheOrientationAndTheOffset)
{
  // The hand turns 60° about its forearm (x) after the start: the goal does not move or turn.
  const Eigen::Isometry3d start = at(0.4, 0.0, 0.3);
  Eigen::Isometry3d hand = start;
  hand.linear() = turn(M_PI / 3.0, Eigen::Vector3d::UnitX());
  const Eigen::Matrix3d tcp_start = turn(M_PI, Eigen::Vector3d::UnitX());
  const Eigen::Isometry3d offset = at(0.0, 0.0, 0.1);  // 10 cm above
  const auto goal = follow_goal(hand, start.linear(), offset, tcp_start, OrientationMode::HOLD);
  EXPECT_TRUE(goal.translation().isApprox(Eigen::Vector3d(0.4, 0.0, 0.4), 1e-12));
  EXPECT_NEAR(angle_between(goal.linear(), tcp_start), 0.0, 1e-12);

  // It still follows the position: the hand moves 5 cm in y.
  hand.translation().y() = 0.05;
  EXPECT_TRUE(follow_goal(hand, start.linear(), offset, tcp_start, OrientationMode::HOLD)
                .translation()
                .isApprox(Eigen::Vector3d(0.4, 0.05, 0.4), 1e-12));
}

TEST(FollowGoal, FullTurnsTheTcpAndTheOffsetAsTheHandTurns)
{
  // The hand turns 90° about x after the start: the TCP turns 90° about x as well (in the base
  // frame), and the offset 10 cm "above" the hand now points along -y.
  const Eigen::Isometry3d start = at(0.4, 0.0, 0.3);
  Eigen::Isometry3d hand = start;
  const Eigen::Matrix3d turned = turn(M_PI / 2.0, Eigen::Vector3d::UnitX());
  hand.linear() = turned;
  const Eigen::Matrix3d tcp_start = turn(M_PI, Eigen::Vector3d::UnitX());
  const Eigen::Isometry3d offset = at(0.0, 0.0, 0.1);
  const auto goal = follow_goal(hand, start.linear(), offset, tcp_start, OrientationMode::FULL);
  EXPECT_TRUE(goal.translation().isApprox(Eigen::Vector3d(0.4, -0.1, 0.3), 1e-12));
  EXPECT_NEAR(angle_between(goal.linear(), turned * tcp_start), 0.0, 1e-12);
  EXPECT_NEAR(angle_between(goal.linear(), tcp_start), M_PI / 2.0, 1e-12);
}

TEST(FollowGoal, FullFollowsTheTurnFromAnyStartOrientationOfTheHand)
{
  // Only the hand's turn since the start counts, not its absolute orientation: a hand that
  // starts turned 40° about y and then turns 30° about z turns the TCP 30° about z.
  const Eigen::Matrix3d hand_start = turn(0.7, Eigen::Vector3d::UnitY());
  Eigen::Isometry3d hand = at(0.4, 0.0, 0.3);
  const Eigen::Matrix3d delta = turn(M_PI / 6.0, Eigen::Vector3d::UnitZ());
  hand.linear() = delta * hand_start;
  const Eigen::Matrix3d tcp_start = turn(M_PI, Eigen::Vector3d::UnitX());
  const auto goal =
    follow_goal(hand, hand_start, Eigen::Isometry3d::Identity(), tcp_start, OrientationMode::FULL);
  EXPECT_NEAR(angle_between(goal.linear(), delta * tcp_start), 0.0, 1e-12);
}

TEST(FollowLaw, AngularFeedforwardKeepsUpWithATurningGoal)
{
  // On the goal orientation, turning at 0.5 rad/s about z: the command is the feedforward alone.
  const auto twist = follow_twist(
    at(0.4, 0, 0.5), at(0.4, 0, 0.5), Eigen::Vector3d::Zero(), {}, Eigen::Vector3d(0, 0, 0.5));
  EXPECT_NEAR(twist(5), 0.5, 1e-12);
  EXPECT_NEAR(twist.head<5>().norm(), 0.0, 1e-12);

  // 0.1 rad behind about z: 0.5 + 2/s * 0.1 rad.
  Eigen::Isometry3d goal = at(0.4, 0, 0.5);
  goal.linear() = turn(0.1, Eigen::Vector3d::UnitZ());
  const auto behind =
    follow_twist(at(0.4, 0, 0.5), goal, Eigen::Vector3d::Zero(), {}, Eigen::Vector3d(0, 0, 0.5));
  EXPECT_NEAR(behind(5), 0.7, 1e-12);
}

TEST(StoppableSpeed, ReactionDelayAndBrakingFitTheDistance)
{
  EXPECT_NEAR(stoppable_speed(0.1, 1.0, 0.0), std::sqrt(0.2), 1e-12);  // sqrt(2 a d) without delay
  const double v = stoppable_speed(0.1, 2.0, 0.12);
  EXPECT_NEAR(v * 0.12 + v * v / (2.0 * 2.0), 0.1, 1e-12);  // delay distance + braking distance
  EXPECT_EQ(stoppable_speed(0.0, 2.0, 0.1), 0.0);
  EXPECT_TRUE(std::isinf(stoppable_speed(0.1, 0.0, 0.1)));  // off
}

TEST(FollowLaw, StopSafeCutsTheWholeCommandTowardsTheGoal)
{
  // 2 cm behind a goal that moves on at 0.5 m/s: feed-forward + gain = 0.54 m/s towards it; the
  // TCP could stop within 2 cm only from stoppable_speed(0.02, 2, 0.12) = 0.13 m/s.
  FollowGains gains;
  gains.stop_acceleration = 2.0;
  gains.stop_delay = 0.12;
  const auto twist =
    follow_twist(at(0.4, 0, 0.5), at(0.42, 0, 0.5), Eigen::Vector3d(0.5, 0, 0), gains);
  EXPECT_NEAR(twist(0), stoppable_speed(0.02, 2.0, 0.12), 1e-12);
  // Off by default: the same case commands 0.5 + 2 * 0.02.
  EXPECT_NEAR(
    follow_twist(at(0.4, 0, 0.5), at(0.42, 0, 0.5), Eigen::Vector3d(0.5, 0, 0), {})(0), 0.54,
    1e-12);
}

TEST(FollowLaw, StopSafeLeavesMotionAcrossAndAwayFromTheGoalAlone)
{
  FollowGains gains;
  gains.stop_acceleration = 2.0;
  gains.stop_delay = 0.12;
  // Goal 2 cm ahead in x, moving in y at 0.5 m/s: only the x part (0.04 m/s, below the limit)
  // points at the goal; the y part passes unchanged.
  const auto across =
    follow_twist(at(0.4, 0, 0.5), at(0.42, 0, 0.5), Eigen::Vector3d(0, 0.5, 0), gains);
  EXPECT_NEAR(across(1), 0.5, 1e-12);
  EXPECT_NEAR(across(0), 0.04, 1e-12);
  // Goal behind the TCP moving away (negative along the error): never cut.
  const auto away =
    follow_twist(at(0.4, 0, 0.5), at(0.42, 0, 0.5), Eigen::Vector3d(-0.5, 0, 0), gains);
  EXPECT_NEAR(away(0), -0.46, 1e-12);
}

TEST(FollowLaw, StopSafeRotationCutsTheTurnTowardsTheGoalOrientation)
{
  FollowGains gains;
  gains.stop_rotation_acceleration = 5.0;
  gains.stop_delay = 0.12;
  Eigen::Isometry3d goal = at(0.4, 0, 0.5);
  goal.linear() = turn(0.05, Eigen::Vector3d::UnitZ());  // 0.05 rad ahead, turning at 2 rad/s
  const auto twist =
    follow_twist(at(0.4, 0, 0.5), goal, Eigen::Vector3d::Zero(), gains, Eigen::Vector3d(0, 0, 2));
  EXPECT_NEAR(twist(5), stoppable_speed(0.05, 5.0, 0.12), 1e-12);
}

TEST(FollowLaw, BrakingTellsWhetherStopSafeCutTheCommand)
{
  // Follow's BRAKING status: set exactly when the stop-safe limit lowered the command.
  FollowGains gains;
  gains.stop_acceleration = 2.0;
  gains.stop_rotation_acceleration = 5.0;
  gains.stop_delay = 0.12;
  bool braking = false;
  // 0.54 m/s towards a goal 2 cm ahead: cut (as StopSafeCutsTheWholeCommandTowardsTheGoal).
  follow_twist(
    at(0.4, 0, 0.5), at(0.42, 0, 0.5), Eigen::Vector3d(0.5, 0, 0), gains, Eigen::Vector3d::Zero(),
    &braking);
  EXPECT_TRUE(braking);
  // Across: only 0.04 m/s points at the goal, below the limit: not cut.
  braking = true;
  follow_twist(
    at(0.4, 0, 0.5), at(0.42, 0, 0.5), Eigen::Vector3d(0, 0.5, 0), gains, Eigen::Vector3d::Zero(),
    &braking);
  EXPECT_FALSE(braking);
  // The same fast approach with stop-safe off: nothing to cut.
  braking = true;
  follow_twist(
    at(0.4, 0, 0.5), at(0.42, 0, 0.5), Eigen::Vector3d(0.5, 0, 0), {}, Eigen::Vector3d::Zero(),
    &braking);
  EXPECT_FALSE(braking);
  // Rotation alone (position on the goal): the turn towards the goal orientation is cut.
  Eigen::Isometry3d goal = at(0.4, 0, 0.5);
  goal.linear() = turn(0.05, Eigen::Vector3d::UnitZ());
  braking = false;
  follow_twist(
    at(0.4, 0, 0.5), goal, Eigen::Vector3d::Zero(), gains, Eigen::Vector3d(0, 0, 2), &braking);
  EXPECT_TRUE(braking);
}

TEST(FollowLaw, StopSafeKeepsADelayedAccelerationLimitedArmFromOvershootingAStoppingGoal)
{
  // The L1 case in 1-D: the goal slides 20 cm in 0.7 s (minimum jerk) and stops; the arm follows
  // the command 0.12 s late and accelerates at most 2 m/s² (the loop model calibrated on the
  // simulation). Without stop-safe it overshoots by several cm; with it by under 2 cm.
  const auto run = [](const FollowGains & gains)
  {
    const double dt = 0.01, delay = 0.12, accel = 2.0;
    std::deque<double> pending(static_cast<std::size_t>(delay / dt), 0.0);
    double x = 0.0, v = 0.0, ff = 0.0, last_goal = 0.0, past = 0.0;
    for (int k = 0; k < 400; ++k)
    {
      const double u = std::clamp((k * dt - 1.0) / 0.7, 0.0, 1.0);
      const double goal = 0.2 * u * u * u * (10 - 15 * u + 6 * u * u);
      ff += dt / (0.05 + dt) * ((goal - last_goal) / dt - ff);
      last_goal = goal;
      pending.push_back(
        follow_twist(at(x, 0, 0), at(goal, 0, 0), Eigen::Vector3d(ff, 0, 0), gains)(0));
      const double want = pending.front();
      pending.pop_front();
      v += std::clamp(want - v, -accel * dt, accel * dt);
      x += v * dt;
      past = std::max(past, x - 0.2);
    }
    return past;
  };
  FollowGains off;
  FollowGains on;
  on.stop_acceleration = 2.0;
  on.stop_delay = 0.12;
  const double without = run(off), with = run(on);
  EXPECT_GT(without, 0.04) << without;
  EXPECT_LT(with, 0.02) << with;
}

TEST(FeedforwardWeight, OffByDefaultAndForAStillGoal)
{
  const FollowGains off;
  EXPECT_EQ(
    feedforward_weight({0.4, 0, 0.5}, {0.5, 0, 0.5}, Eigen::Vector3d(-0.5, 0, 0), off), 1.0);
  FollowGains on;
  on.ahead_band = 0.03;
  EXPECT_EQ(feedforward_weight({0.4, 0, 0.5}, {0.5, 0, 0.5}, Eigen::Vector3d::Zero(), on), 1.0);
}

TEST(FeedforwardWeight, FullBehindTheGoalFadedOverTheBandAhead)
{
  FollowGains gains;
  gains.ahead_band = 0.04;
  const Eigen::Vector3d v(0.5, 0, 0);  // the goal moves in +x
  // Behind (the TCP trails the goal) or level: the law as before.
  EXPECT_EQ(feedforward_weight({0.30, 0, 0.5}, {0.40, 0, 0.5}, v, gains), 1.0);
  EXPECT_EQ(feedforward_weight({0.40, 0.1, 0.5}, {0.40, 0, 0.5}, v, gains), 1.0);
  // Ahead by half the band, by the band, by more: linear down to 0.
  EXPECT_NEAR(feedforward_weight({0.42, 0, 0.5}, {0.40, 0, 0.5}, v, gains), 0.5, 1e-12);
  EXPECT_NEAR(feedforward_weight({0.44, 0, 0.5}, {0.40, 0, 0.5}, v, gains), 0.0, 1e-12);
  EXPECT_EQ(feedforward_weight({0.60, 0, 0.5}, {0.40, 0, 0.5}, v, gains), 0.0);
  // Only the lead along the motion counts, not the distance across it.
  EXPECT_NEAR(feedforward_weight({0.42, 0.2, 0.3}, {0.40, 0, 0.5}, v, gains), 0.5, 1e-12);
}

TEST(FeedforwardWeight, FadesInWithTheGoalSpeed)
{
  FollowGains gains;
  gains.ahead_band = 0.03;
  gains.ahead_min_speed = 0.05;
  // Far ahead (rule weight 0): goal speed 0.025 m/s is half the fade-in speed -> 0.5.
  EXPECT_NEAR(
    feedforward_weight({0.6, 0, 0.5}, {0.4, 0, 0.5}, Eigen::Vector3d(0.025, 0, 0), gains), 0.5,
    1e-12);
  EXPECT_NEAR(
    feedforward_weight({0.6, 0, 0.5}, {0.4, 0, 0.5}, Eigen::Vector3d(0.05, 0, 0), gains), 0.0,
    1e-12);
}

TEST(FollowLaw, AheadBandLetsAnOncomingGoalComeInsteadOfRunningAway)
{
  // The goal is 10 cm ahead in +x and comes towards the TCP at 0.5 m/s. Copying its velocity
  // moves the TCP away from it (-0.5 + 2 * 0.1 = -0.3 m/s); with the band only the correction
  // towards it remains (+0.2 m/s).
  FollowGains gains;
  EXPECT_NEAR(
    follow_twist(at(0.4, 0, 0.5), at(0.5, 0, 0.5), Eigen::Vector3d(-0.5, 0, 0), gains)(0), -0.3,
    1e-12);
  gains.ahead_band = 0.03;
  EXPECT_NEAR(
    follow_twist(at(0.4, 0, 0.5), at(0.5, 0, 0.5), Eigen::Vector3d(-0.5, 0, 0), gains)(0), 0.2,
    1e-12);
  // A goal that moves away from the TCP is fed forward as before.
  EXPECT_NEAR(
    follow_twist(at(0.4, 0, 0.5), at(0.5, 0, 0.5), Eigen::Vector3d(0.5, 0, 0), gains)(0), 0.7,
    1e-12);
}

TEST(FollowLaw, AheadBandStopsASidewaysPassFromCarryingTheTcpPast)
{
  // R7 at 0.85 s: the hand target moves in +y at 0.86 m/s and is still 9 cm short of
  // the TCP in y. Without the band the TCP moves +y, further past where the hand stops; with it
  // the y velocity points back towards the goal.
  FollowGains gains;
  const Eigen::Vector3d v(0, 0.86, 0);
  EXPECT_GT(follow_twist(at(0.35, 0.08, 0.47), at(0.45, -0.01, 0.41), v, gains)(1), 0.5);
  gains.ahead_band = 0.03;
  EXPECT_LT(follow_twist(at(0.35, 0.08, 0.47), at(0.45, -0.01, 0.41), v, gains)(1), 0.0);
}

TEST(FollowLaw, AheadBandKeepsADelayedArmFromRunningPastASidewaysReach)
{
  // R7 in 3-D: the goal comes from y = -0.40, outside the box (y >= -0.30), and stops at
  // y = +0.10 (0.5 m, minimum jerk, 1 s), passing in front of a TCP at y = 0. Follow holds the
  // TCP while the goal is outside, so the goal arrives at 0.6 m/s from behind the TCP. The arm
  // follows the command 0.12 s late at up to 6 m/s² per axis; gains as in the simulation
  // profile (approach 1.0, stop-safe 1.5 m/s², 0.12 s). Overshoot = how far the TCP runs past
  // y = 0.10. This model gives 149 mm without the band; the simulation measured 148 mm.
  const auto run = [](const FollowGains & gains)
  {
    const double dt = 0.002, delay = 0.12, accel = 6.0;
    std::deque<Eigen::Vector3d> pending(
      static_cast<std::size_t>(delay / dt), Eigen::Vector3d::Zero());
    Eigen::Vector3d p(0.35, 0.0, 0.5), v = Eigen::Vector3d::Zero(), ff = v;
    Eigen::Vector3d last(0.45, -0.40, 0.41), held = p;
    double past = 0.0;
    for (int k = 0; k < 2000; ++k)
    {
      const double u = std::clamp((k * dt - 0.5) / 1.0, 0.0, 1.0);
      const Eigen::Vector3d goal(0.45, -0.40 + 0.5 * u * u * u * (10 - 15 * u + 6 * u * u), 0.41);
      ff += dt / (0.05 + dt) * ((goal - last) / dt - ff);
      last = goal;
      const bool inside = goal.y() >= -0.30;
      if (inside)
      {
        held = goal;
      }
      pending.push_back(follow_twist(
                          at(p.x(), p.y(), p.z()), at(held.x(), held.y(), held.z()),
                          inside ? ff : Eigen::Vector3d::Zero(), gains)
                          .head<3>());
      const Eigen::Vector3d want = pending.front();
      pending.pop_front();
      for (int i = 0; i < 3; ++i)
      {
        v(i) += std::clamp(want(i) - v(i), -accel * dt, accel * dt);
      }
      p += v * dt;
      past = std::max(past, p.y() - 0.10);
    }
    return past;
  };
  FollowGains off;
  off.approach_acceleration = 1.0;
  off.stop_acceleration = 1.5;
  off.stop_delay = 0.12;
  FollowGains on = off;
  on.ahead_band = 0.03;
  const double without = run(off), with = run(on);
  std::cout << "sideways pass: past " << without * 1000 << " mm without, " << with * 1000
            << " mm with the band\n";
  EXPECT_GT(without, 0.10) << without;
  EXPECT_LT(with, 0.02) << with;
}

TEST(AngularVelocityEstimator, ZeroUntilTwoSamples)
{
  AngularVelocityEstimator estimator(0.0);
  EXPECT_TRUE(estimator.update(0.0, turn(0.3, Eigen::Vector3d::UnitX())));
  EXPECT_NEAR(estimator.velocity().norm(), 0.0, 1e-12);
}

TEST(AngularVelocityEstimator, FindsAConstantTurnRateAboutAnyAxis)
{
  // 1 s at 100 Hz turning at 1.5 rad/s about (1, 1, 0), from a turned start orientation: the
  // angular velocity is in the base frame.
  AngularVelocityEstimator estimator(0.05);
  const Eigen::Vector3d axis = Eigen::Vector3d(1, 1, 0).normalized();
  const Eigen::Matrix3d start = turn(0.8, Eigen::Vector3d::UnitZ());
  for (int i = 0; i <= 100; ++i)
  {
    const double t = 0.01 * i;
    estimator.update(t, turn(1.5 * t, axis) * start);
  }
  EXPECT_TRUE(estimator.velocity().isApprox(1.5 * axis, 1e-6));
}

TEST(AngularVelocityEstimator, IgnoresSamplesThatAreNotNewerAndResets)
{
  AngularVelocityEstimator estimator(0.0);
  estimator.update(1.0, Eigen::Matrix3d::Identity());
  estimator.update(1.1, turn(0.02, Eigen::Vector3d::UnitY()));
  EXPECT_FALSE(estimator.update(1.1, turn(2.0, Eigen::Vector3d::UnitX())));  // same stamp
  EXPECT_FALSE(estimator.update(1.0, turn(2.0, Eigen::Vector3d::UnitX())));  // older
  EXPECT_TRUE(estimator.velocity().isApprox(Eigen::Vector3d(0, 0.2, 0), 1e-9));
  estimator.reset();
  EXPECT_NEAR(estimator.velocity().norm(), 0.0, 1e-12);
  EXPECT_TRUE(estimator.update(0.0, Eigen::Matrix3d::Identity()));  // old stamps fine again
}

TEST(VelocityEstimator, ZeroUntilTwoSamples)
{
  VelocityEstimator estimator(0.0);
  EXPECT_TRUE(estimator.update(0.0, Eigen::Vector3d(1, 2, 3)));
  EXPECT_NEAR(estimator.velocity().norm(), 0.0, 1e-12);
}

TEST(VelocityEstimator, FindsAConstantVelocity)
{
  VelocityEstimator estimator(0.05);
  for (int i = 0; i <= 100; ++i)  // 1 s at 100 Hz, moving at 0.1 m/s in y
  {
    const double t = 0.01 * i;
    estimator.update(t, Eigen::Vector3d(0.5, 0.1 * t, 0.5));
  }
  EXPECT_NEAR(estimator.velocity().y(), 0.1, 1e-6);
  EXPECT_NEAR(estimator.velocity().x(), 0.0, 1e-12);
}

TEST(VelocityEstimator, IgnoresSamplesThatAreNotNewer)
{
  VelocityEstimator estimator(0.0);
  estimator.update(1.0, Eigen::Vector3d(0, 0, 0));
  estimator.update(1.1, Eigen::Vector3d(0.01, 0, 0));
  EXPECT_FALSE(estimator.update(1.1, Eigen::Vector3d(5, 5, 5)));  // same stamp again
  EXPECT_FALSE(estimator.update(1.0, Eigen::Vector3d(5, 5, 5)));  // older
  EXPECT_NEAR(estimator.velocity().x(), 0.1, 1e-9);
}

namespace
{

/// Feed \p detector at 100 Hz from \p from to \p to (s): commanded speed \p command along x,
/// the TCP moving along x at \p speed from \p x0. \return the first time update() was true, or
/// -1.
double run_stall(
  StallDetector & detector, double from, double to, double command, double speed, double x0 = 0.0)
{
  for (int i = static_cast<int>(std::lround(from * 100.0)); i <= std::lround(to * 100.0); ++i)
  {
    const double t = 0.01 * i;
    if (detector.update(
          t, Eigen::Vector3d(command, 0.0, 0.0),
          Eigen::Vector3d(x0 + speed * (t - from), 0.0, 0.5)))
    {
      return t;
    }
  }
  return -1.0;
}

}  // namespace

TEST(StallDetector, TcpThatMovesAsCommandedIsNotStalled)
{
  StallDetector detector({});
  EXPECT_LT(run_stall(detector, 0.0, 5.0, 0.1, 0.1), 0.0);
  EXPECT_NEAR(detector.commanded_speed(), 0.1, 1e-9);
  EXPECT_NEAR(detector.measured_speed(), 0.1, 1e-6);
}

TEST(StallDetector, StillTcpUnderACommandIsStalledAfterWindowAndTimeout)
{
  StallDetector detector({});  // window 0.5 s, timeout 1.5 s
  const double stalled_at = run_stall(detector, 0.0, 5.0, 0.1, 0.0);
  EXPECT_NEAR(stalled_at, 2.0, 0.015);  // judged from 0.5 s on, stalled 1.5 s later
  EXPECT_NEAR(detector.measured_speed(), 0.0, 1e-12);
}

TEST(StallDetector, CrawlBelowTheRatioIsStalledAboveItIsNot)
{
  StallDetector crawl({});
  EXPECT_GT(run_stall(crawl, 0.0, 5.0, 0.1, 0.01), 0.0);  // 10 % of the command
  StallDetector slow({});
  EXPECT_LT(run_stall(slow, 0.0, 5.0, 0.1, 0.03), 0.0);  // 30 %: slow, but it follows
}

TEST(StallDetector, BackAndForthWithAPeriodOfTheWindowIsNotStalled)
{
  // A waving hand at 2 Hz (period = window): the TCP follows it, so it ends every window where
  // it started. The command nets out to zero as well, so nothing is judged.
  StallDetector detector({});
  const double w = 2.0 * M_PI * 2.0, a = 0.02;  // 2 Hz, +-2 cm: up to 0.25 m/s
  for (int i = 0; i <= 500; ++i)
  {
    const double t = 0.01 * i;
    EXPECT_FALSE(detector.update(
      t, Eigen::Vector3d(0.0, a * w * std::cos(w * t), 0.0),
      Eigen::Vector3d(0.4, a * std::sin(w * t), 0.5)))
      << "at t = " << t;
  }
  EXPECT_LT(detector.commanded_speed(), 0.03);
}

TEST(StallDetector, BackAndForthAroundAStuckTcpThatIsCommandedAwayIsStalled)
{
  // The same wave, on top of a steady 0.1 m/s command in x that the TCP never follows.
  StallDetector detector({});
  const double w = 2.0 * M_PI * 2.0, a = 0.02;
  double fired = -1.0;
  for (int i = 0; i <= 500 && fired < 0.0; ++i)
  {
    const double t = 0.01 * i;
    if (detector.update(
          t, Eigen::Vector3d(0.1, a * w * std::cos(w * t), 0.0), Eigen::Vector3d(0.4, 0.0, 0.5)))
    {
      fired = t;
    }
  }
  EXPECT_NEAR(fired, 2.0, 0.015);
}

TEST(StallDetector, MotionAcrossTheCommandIsNoProgress)
{
  // Commanded along x, the TCP slides along y as fast: it does not get where it is sent.
  StallDetector detector({});
  double fired = -1.0;
  for (int i = 0; i <= 500 && fired < 0.0; ++i)
  {
    const double t = 0.01 * i;
    if (detector.update(t, Eigen::Vector3d(0.1, 0.0, 0.0), Eigen::Vector3d(0.4, 0.1 * t, 0.5)))
    {
      fired = t;
    }
  }
  EXPECT_NEAR(fired, 2.0, 0.015);
  EXPECT_NEAR(detector.measured_speed(), 0.0, 1e-9);
}

TEST(StallDetector, CommandsBelowMinSpeedAreNotJudged)
{
  StallDetector detector({});  // min_speed 0.03 m/s
  EXPECT_LT(run_stall(detector, 0.0, 5.0, 0.02, 0.0), 0.0);
}

TEST(StallDetector, ShortStallIsRiddenOutAndTheTimerStartsAgain)
{
  StallDetector detector({});
  EXPECT_LT(run_stall(detector, 0.0, 1.0, 0.1, 0.1), 0.0);        // moving
  EXPECT_LT(run_stall(detector, 1.01, 2.0, 0.1, 0.0, 0.1), 0.0);  // still for 1 s
  EXPECT_LT(run_stall(detector, 2.01, 3.0, 0.1, 0.1, 0.1), 0.0);  // moving again
  // Still again: the 1.5 s count starts anew, once the window shows the stop (~0.4 s).
  const double stalled_at = run_stall(detector, 3.01, 6.0, 0.1, 0.0, 0.2);
  EXPECT_GT(stalled_at, 3.01 + 1.5);
  EXPECT_LT(stalled_at, 3.01 + 0.5 + 1.5 + 0.02);
}

TEST(StallDetector, ResetForgetsTheHistory)
{
  StallDetector detector({});
  run_stall(detector, 0.0, 1.9, 0.1, 0.0);  // almost stalled
  detector.reset();
  EXPECT_LT(run_stall(detector, 2.0, 2.4, 0.1, 0.0), 0.0);  // window not full again yet
  EXPECT_NEAR(detector.commanded_speed(), 0.0, 1e-12);
}

TEST(StallDetector, RejectsInvalidLimits)
{
  StallLimits no_window;
  no_window.window = 0.0;
  EXPECT_THROW(StallDetector{no_window}, std::invalid_argument);
  StallLimits ratio_one;
  ratio_one.min_ratio = 1.0;
  EXPECT_THROW(StallDetector{ratio_one}, std::invalid_argument);
  StallLimits no_timeout;
  no_timeout.timeout = -1.0;
  EXPECT_THROW(StallDetector{no_timeout}, std::invalid_argument);
}

TEST(VelocityEstimator, ResetForgetsTheSamples)
{
  VelocityEstimator estimator(0.0);
  estimator.update(0.0, Eigen::Vector3d(0, 0, 0));
  estimator.update(0.1, Eigen::Vector3d(0.01, 0, 0));
  estimator.reset();
  EXPECT_NEAR(estimator.velocity().norm(), 0.0, 1e-12);
  EXPECT_TRUE(estimator.update(0.0, Eigen::Vector3d(9, 9, 9)));  // old stamps are fine again
  EXPECT_NEAR(estimator.velocity().norm(), 0.0, 1e-12);
}

TEST(VelocityFade, FullUpToHoldThenLinearToZero)
{
  const VelocityFade fade{0.05, 0.10};
  EXPECT_DOUBLE_EQ(fade.weight(-0.01), 1.0);  // a sample stamped after "now": fresh
  EXPECT_DOUBLE_EQ(fade.weight(0.0), 1.0);
  EXPECT_DOUBLE_EQ(fade.weight(0.05), 1.0);
  EXPECT_NEAR(fade.weight(0.075), 0.75, 1e-12);
  EXPECT_NEAR(fade.weight(0.10), 0.5, 1e-12);
  EXPECT_NEAR(fade.weight(0.15), 0.0, 1e-12);  // 0.05 + 0.10 is not exactly 0.15 in binary
  EXPECT_DOUBLE_EQ(fade.weight(0.16), 0.0);
  EXPECT_DOUBLE_EQ(fade.weight(10.0), 0.0);
}

TEST(VelocityFade, ZeroFadeCutsAtHold)
{
  const VelocityFade fade{0.05, 0.0};
  EXPECT_DOUBLE_EQ(fade.weight(0.05), 1.0);
  EXPECT_DOUBLE_EQ(fade.weight(0.0501), 0.0);
  const VelocityFade none{0.0, 0.0};
  EXPECT_DOUBLE_EQ(none.weight(0.0), 1.0);
  EXPECT_DOUBLE_EQ(none.weight(1e-9), 0.0);
}

TEST(VelocityFade, RejectsNegativeValues)
{
  EXPECT_NO_THROW((VelocityFade{0.0, 0.0}.validate()));
  EXPECT_THROW((VelocityFade{-0.01, 0.05}.validate()), std::invalid_argument);
  EXPECT_THROW((VelocityFade{0.05, -0.01}.validate()), std::invalid_argument);
}

namespace
{

// Kinematic loop at 100 Hz: the TCP moves exactly as commanded. The target moves at 0.1 m/s in
// x, sampled every cycle, and stops sending at t = 1 s (last position x = 0.1). The loop runs
// on to t = 1.5 s, where target_timeout 0.5 s would end Follow.
// \return how far the TCP got past the last target position (m).
double overshoot_after_dropout(const VelocityFade & fade)
{
  FollowGains gains;       // 2/s
  gains.max_speed = 0.25;  // as when this case was measured; the hand is slower anyway
  const double dt = 0.01;
  VelocityEstimator estimator(0.05);
  double tcp = 0.0;
  double target = 0.0;
  double seen = 0.0;
  double furthest = 0.0;
  for (int i = 0; i <= 150; ++i)
  {
    const double t = i * dt;
    if (t <= 1.0 + 1e-9)
    {
      target = 0.1 * t;
      estimator.update(t, Eigen::Vector3d(target, 0, 0));
      seen = t;
    }
    const Eigen::Vector3d velocity = fade.weight(t - seen) * estimator.velocity();
    tcp += follow_twist(at(tcp, 0, 0), at(target, 0, 0), velocity, gains)(0) * dt;
    furthest = std::max(furthest, tcp);
  }
  return furthest - target;
}

}  // namespace

TEST(VelocityFade, StaleVelocityNoLongerCarriesTheTcpOn)
{
  // Before the fade: the full velocity until target_timeout (same as a 0.5 s hold, no fade).
  const double before = overshoot_after_dropout(VelocityFade{0.5, 0.0});
  // Default fade: full for 0.05 s, gone after 0.1 s; at 0.1 m/s that is < 1 cm at most.
  const double after = overshoot_after_dropout(VelocityFade{0.05, 0.05});
  EXPECT_GT(before, 0.025);
  EXPECT_LT(after, 0.01);
  EXPECT_GT(after, 0.0);  // the first 0.05 s are still fed forward (a late sample is no dropout)
}

namespace
{

// A fixed 6 x 7 Jacobian of full rank (one-dimensional null space, as on the FER).
Eigen::MatrixXd seven_joint_jacobian()
{
  Eigen::MatrixXd jacobian(6, 7);
  jacobian << 0.0, 0.3, 0.0, -0.2, 0.0, 0.1, 0.0,  //
    0.4, 0.0, 0.4, 0.0, 0.1, 0.0, 0.0,             //
    0.0, -0.4, 0.0, 0.3, 0.0, 0.1, 0.0,            //
    0.0, 0.0, 0.7, 0.0, -0.7, 0.0, 0.3,            //
    0.0, 1.0, 0.0, -1.0, 0.0, 1.0, 0.0,            //
    1.0, 0.0, 0.7, 0.0, 0.7, 0.0, -0.9;
  return jacobian;
}

}  // namespace

TEST(PostureVelocity, ZeroGainIsOff)
{
  const Eigen::VectorXd q = Eigen::VectorXd::Constant(7, 0.3);
  const auto v = posture_velocity(seven_joint_jacobian(), q, Eigen::VectorXd::Zero(7), 0.0, 1.0);
  EXPECT_EQ(v.size(), 7);
  EXPECT_NEAR(v.norm(), 0.0, 1e-12);
}

TEST(PostureVelocity, DoesNotMoveTheTcp)
{
  const auto jacobian = seven_joint_jacobian();
  const Eigen::VectorXd q = (Eigen::VectorXd(7) << 0.2, -0.5, 0.4, -2.0, 0.1, 1.6, 0.5).finished();
  const auto v = posture_velocity(jacobian, q, Eigen::VectorXd::Zero(7), 1.0, 10.0);
  EXPECT_GT(v.norm(), 1e-3);                      // there is a null-space part to correct
  EXPECT_NEAR((jacobian * v).norm(), 0.0, 1e-9);  // and correcting it moves the TCP by nothing
}

TEST(PostureVelocity, TurnsTheArmBackToRest)
{
  // Integrate with a fixed Jacobian: the null-space part of q - rest decays like exp(-gain t);
  // the rest (what the TCP needs) stays.
  const auto jacobian = seven_joint_jacobian();
  const Eigen::MatrixXd null =
    Eigen::MatrixXd::Identity(7, 7) -
    jacobian.completeOrthogonalDecomposition().pseudoInverse() * jacobian;
  const Eigen::VectorXd rest = Eigen::VectorXd::Zero(7);
  Eigen::VectorXd q = null * Eigen::VectorXd::Constant(7, 0.5) + Eigen::VectorXd::Constant(7, 0.1);
  const double before = (null * (q - rest)).norm();
  const Eigen::VectorXd tcp_part = q - null * q;
  for (int i = 0; i < 300; ++i)  // 3 s at 10 ms, gain 1/s
  {
    q += posture_velocity(jacobian, q, rest, 1.0, 10.0) * 0.01;
  }
  EXPECT_LT((null * (q - rest)).norm(), 0.06 * before);  // exp(-3) = 0.05
  EXPECT_NEAR((q - null * q - tcp_part).norm(), 0.0, 1e-9);
}

TEST(PostureVelocity, IsCapped)
{
  const Eigen::VectorXd q = (Eigen::VectorXd(7) << 2.0, -0.5, 2.0, -2.0, 1.0, 1.6, 2.0).finished();
  const auto v = posture_velocity(seven_joint_jacobian(), q, Eigen::VectorXd::Zero(7), 50.0, 0.2);
  EXPECT_NEAR(v.norm(), 0.2, 1e-9);
}

}  // namespace fer_moveit
