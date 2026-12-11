#include <gtest/gtest.h>

#include "hrq_teleop/estop_latch.hpp"

using hrq_teleop::EstopLatch;

TEST(EstopLatch, StartsUnlatched)
{
  EstopLatch latch;
  EXPECT_FALSE(latch.latched());
  EXPECT_FALSE(latch.update(false, false));
}

TEST(EstopLatch, PressLatches)
{
  EstopLatch latch;
  EXPECT_TRUE(latch.update(true, false));
}

TEST(EstopLatch, StaysLatchedAfterRelease)
{
  EstopLatch latch;
  latch.update(true, false);
  EXPECT_TRUE(latch.update(false, false));
  EXPECT_TRUE(latch.update(false, false));
}

TEST(EstopLatch, OnlyResetClears)
{
  EstopLatch latch;
  latch.update(true, false);
  latch.update(false, false);
  EXPECT_FALSE(latch.update(false, true));
}

TEST(EstopLatch, EstopWinsOverReset)
{
  EstopLatch latch;
  EXPECT_TRUE(latch.update(true, true));
  latch.update(false, false);
  EXPECT_TRUE(latch.update(true, true));
}

TEST(EstopLatch, ResetWithoutLatchDoesNothing)
{
  EstopLatch latch;
  EXPECT_FALSE(latch.update(false, true));
}

TEST(EstopLatch, CanLatchAgainAfterReset)
{
  EstopLatch latch;
  latch.update(true, false);
  latch.update(false, true);
  EXPECT_TRUE(latch.update(true, false));
}
