#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "hrq_safety/filter_logic.hpp"

using hrq_safety::Decision;
using hrq_safety::Hazard;
using hrq_safety::Input;
using hrq_safety::Params;
using hrq_safety::State;
using hrq_safety::Velocity;

namespace
{

constexpr double kDegree = M_PI / 180.0;

const Params kParams{0.5, 1e-3, true, 2.0, 1.5, 30.0 * kDegree};

Velocity forward(double speed)
{
  Velocity v;
  v.linear_x = speed;
  return v;
}

Input fresh(const Velocity & cmd, bool armed = true)
{
  Input in;
  in.cmd = cmd;
  in.has_cmd = true;
  in.cmd_age_s = 0.05;
  in.armed = armed;
  in.has_hazard_data = true;
  in.hazard_data_age_s = 0.1;
  return in;
}

void expect_zero(const Decision & d)
{
  EXPECT_TRUE(d.velocity.is_neutral(0.0));
}

}  // namespace

TEST(FilterLogic, PassesCommandThrough)
{
  Velocity cmd = forward(0.3);
  cmd.linear_y = -0.1;
  cmd.angular_z = 0.4;
  const Decision d = decide(fresh(cmd), kParams);
  EXPECT_DOUBLE_EQ(d.velocity.linear_x, 0.3);
  EXPECT_DOUBLE_EQ(d.velocity.linear_y, -0.1);
  EXPECT_DOUBLE_EQ(d.velocity.angular_z, 0.4);
  EXPECT_EQ(d.state, State::kClear);
  EXPECT_TRUE(d.armed);
}

TEST(FilterLogic, EstopStopsAndDisarms)
{
  Input in = fresh(forward(0.3));
  in.estop_latched = true;
  const Decision d = decide(in, kParams);
  expect_zero(d);
  EXPECT_EQ(d.state, State::kEstop);
  EXPECT_FALSE(d.armed);
}

TEST(FilterLogic, EstopWinsOverStaleCommand)
{
  Input in = fresh(forward(0.3));
  in.estop_latched = true;
  in.cmd_age_s = 10.0;
  EXPECT_EQ(decide(in, kParams).state, State::kEstop);
}

TEST(FilterLogic, NoCommandYetStopsAndArms)
{
  Input in;
  in.has_hazard_data = true;
  const Decision d = decide(in, kParams);
  expect_zero(d);
  EXPECT_EQ(d.state, State::kClear);
  EXPECT_TRUE(d.armed);
}

TEST(FilterLogic, TimeoutBoundaryIsInclusive)
{
  Input in = fresh(forward(0.3));
  in.cmd_age_s = 0.5;
  EXPECT_DOUBLE_EQ(decide(in, kParams).velocity.linear_x, 0.3);
  in.cmd_age_s = 0.5001;
  expect_zero(decide(in, kParams));
}

TEST(FilterLogic, StaleCommandStops)
{
  Input in = fresh(forward(0.3));
  in.cmd_age_s = 2.0;
  const Decision d = decide(in, kParams);
  expect_zero(d);
  EXPECT_TRUE(d.armed);
}

TEST(FilterLogic, AfterResetHeldStickDoesNotMove)
{
  // E-stop was reset while R1 and the stick are still held: stay stopped.
  const Decision d = decide(fresh(forward(0.3), false), kParams);
  expect_zero(d);
  EXPECT_FALSE(d.armed);
}

TEST(FilterLogic, AfterResetNeutralCommandArms)
{
  const Decision d = decide(fresh(Velocity{}, false), kParams);
  expect_zero(d);
  EXPECT_TRUE(d.armed);
  // Next command passes.
  EXPECT_DOUBLE_EQ(decide(fresh(forward(0.2), d.armed), kParams).velocity.linear_x, 0.2);
}

TEST(FilterLogic, AfterResetTimeoutArms)
{
  Input in = fresh(forward(0.3), false);
  in.cmd_age_s = 1.0;
  EXPECT_TRUE(decide(in, kParams).armed);
}

TEST(FilterLogic, SmallNoiseCountsAsNeutral)
{
  Velocity noise;
  noise.linear_x = 5e-4;
  noise.angular_z = -5e-4;
  EXPECT_TRUE(decide(fresh(noise, false), kParams).armed);
}

TEST(FilterLogic, ReverseAndTurningPassWhenArmed)
{
  Velocity cmd;
  cmd.linear_x = -0.2;
  cmd.angular_z = -0.5;
  const Decision d = decide(fresh(cmd), kParams);
  EXPECT_DOUBLE_EQ(d.velocity.linear_x, -0.2);
  EXPECT_DOUBLE_EQ(d.velocity.angular_z, -0.5);
}

namespace
{

/// A walking command and a hazard, both given by direction: 0 = ahead, 90 = left, 180 = behind.
Input towards(double travel_deg, double hazard_deg, double hazard_distance)
{
  Velocity cmd;
  cmd.linear_x = 0.25 * std::cos(travel_deg * kDegree);
  cmd.linear_y = 0.25 * std::sin(travel_deg * kDegree);
  cmd.angular_z = 0.4;
  Input in = fresh(cmd);
  in.hazards.push_back(
    Hazard{7, hazard_distance * std::cos(hazard_deg * kDegree),
      hazard_distance * std::sin(hazard_deg * kDegree)});
  return in;
}

void expect_only_turning(const Decision & d, State state)
{
  EXPECT_EQ(d.state, state);
  EXPECT_DOUBLE_EQ(d.velocity.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(d.velocity.linear_y, 0.0);
  EXPECT_DOUBLE_EQ(d.velocity.angular_z, 0.4);
  EXPECT_TRUE(d.armed);
}

}  // namespace

/// Same rule whichever way the robot walks: ahead, left, behind, right and the diagonals.
class EveryDirection : public ::testing::TestWithParam<double> {};
INSTANTIATE_TEST_SUITE_P(
  Directions, EveryDirection,
  ::testing::Values(0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0));

TEST_P(EveryDirection, BlocksWalkingAtAHazardButNotTurning)
{
  const double travel = GetParam();
  for (const double offset : {0.0, 29.0, -29.0}) {
    for (const double distance : {0.3, 1.0, 1.49}) {
      SCOPED_TRACE(std::to_string(offset) + " deg, " + std::to_string(distance) + " m");
      expect_only_turning(
        decide(towards(travel, travel + offset, distance), kParams), State::kBlocked);
    }
  }
}

TEST_P(EveryDirection, PassesWhenNothingIsInTheWay)
{
  const double travel = GetParam();
  for (const Input & in : {towards(travel, travel, 1.51), towards(travel, travel + 31.0, 1.0),
      towards(travel, travel - 31.0, 1.0), towards(travel, travel + 180.0, 0.5)})
  {
    const Decision d = decide(in, kParams);
    EXPECT_EQ(d.state, State::kClear);
    EXPECT_DOUBLE_EQ(d.velocity.linear_x, in.cmd.linear_x);
    EXPECT_DOUBLE_EQ(d.velocity.linear_y, in.cmd.linear_y);
  }
}

TEST(HazardBlocking, AnyListedHazardBlocks)
{
  Input in = towards(0.0, 180.0, 0.5);
  in.hazards.push_back(Hazard{8, 1.2, 0.0});
  expect_only_turning(decide(in, kParams), State::kBlocked);
}

TEST(HazardBlocking, TurningOnTheSpotIsClear)
{
  Input in = towards(0.0, 0.0, 0.5);
  in.cmd.linear_x = in.cmd.linear_y = 0.0;
  const Decision d = decide(in, kParams);
  EXPECT_EQ(d.state, State::kClear);
  EXPECT_DOUBLE_EQ(d.velocity.angular_z, 0.4);
}

TEST_P(EveryDirection, MissingHazardDataBlocksWalking)
{
  Input in = towards(GetParam(), 0.0, 10.0);
  in.hazard_data_age_s = 2.0;
  EXPECT_EQ(decide(in, kParams).state, State::kClear);
  in.hazard_data_age_s = 2.01;
  expect_only_turning(decide(in, kParams), State::kStale);
  in.hazard_data_age_s = 0.0;
  in.has_hazard_data = false;
  expect_only_turning(decide(in, kParams), State::kStale);
}

TEST(HazardBlocking, StaleIsReportedWhileStandingStill)
{
  Input in;
  EXPECT_EQ(decide(in, kParams).state, State::kStale);
}

TEST(HazardBlocking, EstopAndCommandTimeoutComeFirst)
{
  Input in = towards(0.0, 0.0, 0.5);
  in.has_hazard_data = false;
  in.estop_latched = true;
  Decision d = decide(in, kParams);
  expect_zero(d);
  EXPECT_EQ(d.state, State::kEstop);
  in.estop_latched = false;
  in.cmd_age_s = 1.0;
  expect_zero(decide(in, kParams));
}

TEST(HazardBlocking, SwitchedOffIgnoresHazardsAndMissingData)
{
  Params off = kParams;
  off.hazard_blocking = false;
  Input in = towards(0.0, 0.0, 0.5);
  in.has_hazard_data = false;
  const Decision d = decide(in, off);
  EXPECT_EQ(d.state, State::kClear);
  EXPECT_DOUBLE_EQ(d.velocity.linear_x, in.cmd.linear_x);
}

TEST(HazardGeometry, SeenFromATurnedRobot)
{
  // Robot at (10, 5) facing +y: a hazard 2 m further along +y is ahead, one at +x is to the right.
  const hrq_safety::Pose robot{10.0, 5.0, 90.0 * kDegree};
  const Hazard ahead = hrq_safety::seen_from(robot, 1, 10.0, 7.0);
  EXPECT_NEAR(ahead.x, 2.0, 1e-9);
  EXPECT_NEAR(ahead.y, 0.0, 1e-9);
  const Hazard right = hrq_safety::seen_from(robot, 2, 11.0, 5.0);
  EXPECT_NEAR(right.x, 0.0, 1e-9);
  EXPECT_NEAR(right.y, -1.0, 1e-9);
}

TEST(HazardGeometry, NearestHazard)
{
  EXPECT_FALSE(hrq_safety::nearest({}).has_value());
  const auto closest = hrq_safety::nearest({{1, 3.0, 0.0}, {2, 0.0, -1.0}, {3, 2.0, 2.0}});
  ASSERT_TRUE(closest.has_value());
  EXPECT_EQ(closest->id, 2u);
  EXPECT_DOUBLE_EQ(closest->distance(), 1.0);
}
