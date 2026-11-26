#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include "fer_moveit/core/joint_limit_guard.hpp"
#include "fer_moveit/core/joint_shaper.hpp"

namespace fer_moveit
{

namespace
{

constexpr std::size_t JOINTS = 7;
constexpr double PERIOD = 0.01;
constexpr double MARGIN = 0.12;  // Servo's joint_limit_margins in fer_moveit_motion_server.yaml

/// FER position limits (franka_description robots/fer/joint_limits.yaml), rad.
const std::vector<double> MIN_POSITION = {-2.8973, -1.7628, -2.8973, -3.0718,
                                          -2.8973, -0.0175, -2.8973};
const std::vector<double> MAX_POSITION = {2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973};
const std::vector<double> READY = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785};

/// The `conservative` and `max_sim` profiles of fer_moveit_motion_server.yaml.
ShapingLimits conservative()
{
  ShapingLimits limits;
  limits.max_velocity = {2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61};
  limits.max_acceleration = {3.75, 1.875, 2.5, 3.125, 3.75, 5.0, 5.0};
  limits.max_jerk = {37.5, 18.75, 25.0, 31.25, 37.5, 50.0, 50.0};
  return limits;
}

ShapingLimits max_sim()
{
  ShapingLimits limits;
  limits.max_velocity = {2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61};
  limits.max_acceleration = {15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0};
  limits.max_jerk = {7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0};
  return limits;
}

Eigen::VectorXd vec(const std::vector<double> & v)
{
  return Eigen::Map<const Eigen::VectorXd>(v.data(), static_cast<Eigen::Index>(v.size()));
}

JointLimitGuard fer_guard(const ShapingLimits & limits = conservative())
{
  return JointLimitGuard::from_limits(MIN_POSITION, MAX_POSITION, {MARGIN}, limits, PERIOD);
}

const Eigen::VectorXd ZERO = Eigen::VectorXd::Zero(JOINTS);

/// Guard + shaper for \p cycles with targets from \p target(cycle); returns the largest
/// overrun of any bound (rad; < 0 = never past a bound) and, in \p closest, the smallest room.
template <typename Target>
double run_closed_loop(
  const ShapingLimits & limits, const Eigen::VectorXd & start, int cycles, Target target,
  double * closest = nullptr)
{
  const auto guard = fer_guard(limits);
  JointShaper shaper(limits, JOINTS, PERIOD);
  shaper.reset(start, ZERO);
  double overrun = -1.0;
  for (int k = 0; k < cycles; ++k)
  {
    const auto & s = shaper.state();
    Eigen::VectorXd command = target(k);
    const double factor = guard.scale(s.position, s.velocity, s.acceleration, command).factor;
    shaper.step(factor * command, factor > 0.0);  // as the streamer: a guard stop unsynchronised
    overrun = std::max(
      overrun, std::max(
                 (shaper.state().position - guard.upper()).maxCoeff(),
                 (guard.lower() - shaper.state().position).maxCoeff()));
  }
  if (closest)
  {
    *closest = -overrun;
  }
  return overrun;
}

}  // namespace

TEST(JointLimitGuard, BoundsAreTheLimitsMinusTheMargin)
{
  const auto guard = fer_guard();
  for (std::size_t i = 0; i < JOINTS; ++i)
  {
    const auto j = static_cast<Eigen::Index>(i);
    EXPECT_DOUBLE_EQ(guard.lower()[j], MIN_POSITION[i] + MARGIN);
    EXPECT_DOUBLE_EQ(guard.upper()[j], MAX_POSITION[i] - MARGIN);
  }
  const std::vector<double> margins = {0.1, 0.2, 0.1, 0.2, 0.1, 0.2, 0.1};
  const auto per_joint =
    JointLimitGuard::from_limits(MIN_POSITION, MAX_POSITION, margins, conservative(), PERIOD);
  EXPECT_DOUBLE_EQ(per_joint.upper()[1], MAX_POSITION[1] - 0.2);
}

TEST(JointLimitGuard, StoppingDistanceLiesBetweenIdealBrakingAndBrakingWithAllDelays)
{
  // Ideal braking at d from the first instant gives v^2 / 2d; with one period of delay (in which
  // the acceleration may still rise by j * period) and the jerk ramps in and out it is longer,
  // but by at most v * 2 (period + d / j) plus a few millimetres from the delay's jerk.
  const auto limits = conservative();
  const auto guard = fer_guard(limits);
  for (std::size_t i = 0; i < JOINTS; ++i)
  {
    const auto j = static_cast<Eigen::Index>(i);
    const double d = 0.5 * limits.max_acceleration[i];
    const double jerk = limits.max_jerk[i];
    for (const double v : {0.05, 0.3, 1.0, 2.0})
    {
      const double s = guard.stopping_distance(j, v, 0.0);
      EXPECT_GE(s, v * v / (2.0 * d) - 1e-12) << "joint " << i + 1 << ", v " << v;
      EXPECT_LE(s, v * v / (2.0 * d) + 2.0 * v * (PERIOD + d / jerk) + 0.005);
    }
    // At rest only the acceleration that may still build up in the delay period: tiny.
    EXPECT_LT(guard.stopping_distance(j, 0.0, 0.0), 1e-3);
  }
}

TEST(JointLimitGuard, StillAcceleratingTowardsTheBoundNeedsMoreRoom)
{
  // The case the first version missed: a joint still speeding up keeps going faster while the
  // acceleration is turned round, so it needs more room and is allowed less speed.
  const auto limits = conservative();
  const auto guard = fer_guard(limits);
  const double a = limits.max_acceleration[5];
  EXPECT_GT(guard.stopping_distance(5, 1.0, a), guard.stopping_distance(5, 1.0, 0.0) + 0.01);
  EXPECT_LT(guard.stopping_distance(5, 1.0, -a), guard.stopping_distance(5, 1.0, 0.0));
  const double q = guard.upper()[5] - 0.5;
  EXPECT_LT(guard.allowed_speed(5, 1.0, q, a), guard.allowed_speed(5, 1.0, q, 0.0));
}

TEST(JointLimitGuard, AllowedSpeedStopsExactlyInTheRoom)
{
  const auto guard = fer_guard();
  for (const double room : {0.05, 0.2, 0.5, 1.5})
  {
    const double q = guard.lower()[3] + room;
    const double v = guard.allowed_speed(3, -1.0, q);
    EXPECT_GT(v, 0.0);
    EXPECT_NEAR(guard.stopping_distance(3, v, 0.0), room, 1e-9) << "room " << room;
  }
  // More room, more speed; none at or past the bound.
  EXPECT_LT(
    guard.allowed_speed(3, -1.0, guard.lower()[3] + 0.1),
    guard.allowed_speed(3, -1.0, guard.lower()[3] + 0.2));
  EXPECT_DOUBLE_EQ(guard.allowed_speed(3, -1.0, guard.lower()[3]), 0.0);
  EXPECT_DOUBLE_EQ(guard.allowed_speed(3, -1.0, guard.lower()[3] - 0.01), 0.0);
}

TEST(JointLimitGuard, FarFromTheBoundsTheGuardDoesNothing)
{
  const auto limits = conservative();
  const auto guard = fer_guard(limits);
  const Eigen::VectorXd speed = 0.3 * vec(limits.max_velocity);
  for (const double sign : {1.0, -1.0})
  {
    const auto scaling = guard.scale(vec(READY), ZERO, ZERO, sign * speed);
    EXPECT_DOUBLE_EQ(scaling.factor, 1.0);
    EXPECT_EQ(scaling.joint, -1);
  }
}

TEST(JointLimitGuard, TowardsANearBoundTheWholeTargetIsScaledToTheAllowedSpeed)
{
  const auto guard = fer_guard();
  auto q = vec(READY);
  q[3] = guard.lower()[3] + 0.1;  // joint 4, 0.1 rad above its bound
  Eigen::VectorXd target = ZERO;
  target[0] = 0.8;   // far from its bounds
  target[3] = -1.0;  // towards the near bound
  const auto scaling = guard.scale(q, ZERO, ZERO, target);
  ASSERT_LT(scaling.factor, 1.0);
  EXPECT_EQ(scaling.joint, 3);
  EXPECT_NEAR(scaling.factor * 1.0, guard.allowed_speed(3, -1.0, q[3]), 1e-12);
  const Eigen::VectorXd scaled = scaling.factor * target;
  EXPECT_NEAR(scaled[0] / scaled[3], target[0] / target[3], 1e-12);  // direction kept
}

TEST(JointLimitGuard, AwayFromANearBoundNothingIsScaled)
{
  const auto guard = fer_guard();
  auto q = vec(READY);
  q[3] = guard.lower()[3] + 0.01;
  Eigen::VectorXd target = ZERO;
  target[3] = 1.0;  // away from the lower bound
  EXPECT_DOUBLE_EQ(guard.scale(q, ZERO, ZERO, target).factor, 1.0);
}

TEST(JointLimitGuard, PastABoundNoMotionFurtherOutButBackInIsFree)
{
  const auto guard = fer_guard();
  auto q = vec(READY);
  q[5] = guard.upper()[5] + 0.02;  // joint 6 past its upper bound
  Eigen::VectorXd out = ZERO;
  out[5] = 0.5;
  const auto blocked = guard.scale(q, ZERO, ZERO, out);
  EXPECT_DOUBLE_EQ(blocked.factor, 0.0);
  EXPECT_EQ(blocked.joint, 5);
  EXPECT_DOUBLE_EQ(guard.scale(q, ZERO, ZERO, -out).factor, 1.0);
}

TEST(JointLimitGuard, AlreadyTooFastTowardsABoundMeansBrakeNow)
{
  const auto guard = fer_guard();
  auto q = vec(READY);
  q[1] = guard.upper()[1] - 0.2;  // joint 2, 0.2 rad below its bound, moving up at 1.5 rad/s
  Eigen::VectorXd v = ZERO;
  v[1] = 1.5;
  Eigen::VectorXd target = ZERO;
  target[0] = 0.5;  // even a target on another joint is stopped
  const auto scaling = guard.scale(q, v, ZERO, target);
  EXPECT_DOUBLE_EQ(scaling.factor, 0.0);
  EXPECT_EQ(scaling.joint, 1);
}

TEST(JointLimitGuard, WithTheShaperNoJointBrakesPastItsBoundAtFullSpeed)
{
  // Each joint alone, from the ready pose, commanded at full speed towards each bound for 10 s:
  // never past the bound, and it ends within 0.1 rad of it (not absurdly early).
  for (const auto & limits : {conservative(), max_sim()})
  {
    for (std::size_t i = 0; i < JOINTS; ++i)
    {
      for (const double sign : {1.0, -1.0})
      {
        const auto j = static_cast<Eigen::Index>(i);
        const auto guard = fer_guard(limits);
        JointShaper shaper(limits, JOINTS, PERIOD);
        shaper.reset(vec(READY), ZERO);
        double overrun = -1.0;
        for (int k = 0; k < 1000; ++k)
        {
          Eigen::VectorXd target = ZERO;
          target[j] = sign * limits.max_velocity[i];
          const auto & s = shaper.state();
          const double factor = guard.scale(s.position, s.velocity, s.acceleration, target).factor;
          shaper.step(factor * target, factor > 0.0);
          const double q = shaper.state().position[j];
          overrun = std::max(overrun, sign > 0.0 ? q - guard.upper()[j] : guard.lower()[j] - q);
        }
        // Holds to the shaper's numerical precision: at most 0.1 mrad (seen: <= 0.07 mrad), against
        // the 120 mrad margin between the bound and the real limit.
        EXPECT_LE(overrun, 1e-4) << "joint " << i + 1 << (sign > 0.0 ? " up" : " down");
        EXPECT_GT(overrun, -0.1) << "joint " << i + 1 << " stops too early";
      }
    }
  }
}

TEST(JointLimitGuard, WithTheShaperRandomJumpyTargetsNeverPassABound)
{
  // Random full-range targets that change every 0.2 s (often reversing at full speed) and push
  // the joints against the bounds: in 10 000 cycles (100 s) no joint is ever past a bound.
  for (const auto & limits : {conservative(), max_sim()})
  {
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    Eigen::VectorXd target = ZERO;
    double closest = 0.0;
    const double overrun = run_closed_loop(
      limits, vec(READY), 10000,
      [&](int k)
      {
        if (k % 20 == 0)
        {
          for (std::size_t i = 0; i < JOINTS; ++i)
          {
            target[static_cast<Eigen::Index>(i)] = unit(rng) * limits.max_velocity[i];
          }
        }
        return target;
      },
      &closest);
    EXPECT_LE(overrun, 0.0);
    EXPECT_LT(closest, 0.1);  // the random targets really did push the joints near the bounds
  }
}

TEST(JointLimitGuard, InvalidInputIsRejected)
{
  const auto limits = conservative();
  const auto v = Eigen::VectorXd::Ones(3);
  EXPECT_THROW(JointLimitGuard(v, v, v, v, PERIOD), std::invalid_argument);  // lower >= upper
  EXPECT_THROW(JointLimitGuard(-v, v, Eigen::VectorXd::Ones(2), v, PERIOD), std::invalid_argument);
  EXPECT_THROW(JointLimitGuard(-v, v, 0.0 * v, v, PERIOD), std::invalid_argument);
  EXPECT_THROW(JointLimitGuard(-v, v, v, 0.0 * v, PERIOD), std::invalid_argument);
  EXPECT_THROW(JointLimitGuard(-v, v, v, v, 0.0), std::invalid_argument);
  EXPECT_THROW(
    JointLimitGuard::from_limits(MIN_POSITION, MAX_POSITION, {}, limits, PERIOD),
    std::invalid_argument);
  EXPECT_THROW(
    JointLimitGuard::from_limits(MIN_POSITION, MAX_POSITION, {-0.1}, limits, PERIOD),
    std::invalid_argument);
  EXPECT_THROW(
    JointLimitGuard::from_limits(MIN_POSITION, MAX_POSITION, {MARGIN}, limits, PERIOD, 0.0),
    std::invalid_argument);
  auto short_limits = limits;
  short_limits.max_jerk.pop_back();
  EXPECT_THROW(
    JointLimitGuard::from_limits(MIN_POSITION, MAX_POSITION, {MARGIN}, short_limits, PERIOD),
    std::invalid_argument);
  const auto guard = fer_guard();
  EXPECT_THROW(guard.scale(v, v, v, v), std::invalid_argument);
}

}  // namespace fer_moveit
