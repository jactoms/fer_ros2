#include <gtest/gtest.h>

#include <stdexcept>

#include "fer_handover/core/pose_age.hpp"

using fer_handover::pose_age;
using fer_handover::PoseAgeCheck;

TEST(PoseAge, StaticAndFutureStampsCountAsCurrent)
{
  EXPECT_DOUBLE_EQ(pose_age(100.0, 99.75), 0.25);
  EXPECT_DOUBLE_EQ(pose_age(100.0, 0.0), 0.0);    // static transforms only
  EXPECT_DOUBLE_EQ(pose_age(100.0, 100.5), 0.0);  // ahead of now
}

TEST(PoseAgeCheck, RejectsANegativeTimeout)
{
  EXPECT_THROW(PoseAgeCheck(-0.1), std::invalid_argument);
  EXPECT_NO_THROW(PoseAgeCheck(0.0));
}

TEST(PoseAgeCheck, StaleAboveTheTimeoutFreshAgainOnlyAtHalfOfIt)
{
  PoseAgeCheck check(0.1);
  EXPECT_FALSE(check.update(0.03));
  EXPECT_FALSE(check.changed());
  EXPECT_FALSE(check.update(0.1));  // at the limit: still fresh
  EXPECT_TRUE(check.update(0.11));
  EXPECT_TRUE(check.changed());
  EXPECT_TRUE(check.update(3.0));
  EXPECT_FALSE(check.changed());
  EXPECT_TRUE(check.update(0.08));  // below the timeout, above half of it: still stale
  EXPECT_TRUE(check.update(0.051));
  EXPECT_FALSE(check.update(0.05));  // at half of it: fresh again
  EXPECT_TRUE(check.changed());
  EXPECT_FALSE(check.update(0.09));  // fresh: only above the timeout is stale
  EXPECT_FALSE(check.changed());
}

TEST(PoseAgeCheck, ZeroTimeoutIsOff)
{
  PoseAgeCheck check(0.0);
  EXPECT_FALSE(check.enabled());
  EXPECT_FALSE(check.update(10.0));
  EXPECT_FALSE(check.changed());
}
