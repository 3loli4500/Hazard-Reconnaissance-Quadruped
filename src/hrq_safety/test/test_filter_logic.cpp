#include <gtest/gtest.h>

#include "hrq_safety/filter_logic.hpp"

using hrq_safety::Decision;
using hrq_safety::Input;
using hrq_safety::Params;
using hrq_safety::State;
using hrq_safety::Velocity;

namespace
{

const Params kParams{0.5, 1e-3};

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
