#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "hrq_operator/operator_state.hpp"
#include "nlohmann/json.hpp"

using hrq_operator::direction;
using hrq_operator::Pose;
using hrq_operator::Safety;
using hrq_operator::Snapshot;
using hrq_operator::to_json;

namespace
{

constexpr double kDegree = M_PI / 180.0;

Snapshot with_two_hazards()
{
  Snapshot snapshot;
  snapshot.hazards = {{1, 100, "UXO shell", 10.0, 8.0}, {2, 200, "Anti-tank mine", 13.0, 5.0}};
  return snapshot;
}

}  // namespace

TEST(Direction, NamesTheEightSectors)
{
  EXPECT_EQ(direction(0.0), "ahead");
  EXPECT_EQ(direction(22.0 * kDegree), "ahead");
  EXPECT_EQ(direction(23.0 * kDegree), "front left");
  EXPECT_EQ(direction(90.0 * kDegree), "left");
  EXPECT_EQ(direction(135.0 * kDegree), "behind left");
  EXPECT_EQ(direction(180.0 * kDegree), "behind");
  EXPECT_EQ(direction(-180.0 * kDegree), "behind");
  EXPECT_EQ(direction(-135.0 * kDegree), "behind right");
  EXPECT_EQ(direction(-90.0 * kDegree), "right");
  EXPECT_EQ(direction(-45.0 * kDegree), "front right");
}

TEST(Direction, TurnsThatGoPastAFullCircleAreTheSame)
{
  EXPECT_EQ(direction(350.0 * kDegree), "ahead");
  EXPECT_EQ(direction(-270.0 * kDegree), "left");
}

TEST(State, HazardsAreNewestFirstAndSeenFromTheRobot)
{
  auto snapshot = with_two_hazards();
  snapshot.robot = Pose{10.0, 5.0, M_PI / 2.0};  // facing +y
  const auto state = nlohmann::json::parse(to_json(snapshot));
  ASSERT_EQ(state["hazards"].size(), 2u);
  EXPECT_EQ(state["hazards"][0]["id"], 2);
  EXPECT_EQ(state["hazards"][0]["name"], "Anti-tank mine");
  EXPECT_NEAR(state["hazards"][0]["distance_m"], 3.0, 1e-9);
  EXPECT_EQ(state["hazards"][0]["direction"], "right");
  EXPECT_EQ(state["hazards"][1]["direction"], "ahead");
}

TEST(State, WithoutARobotPositionThePlaceIsUnknown)
{
  const auto state = nlohmann::json::parse(to_json(with_two_hazards()));
  EXPECT_TRUE(state["hazards"][0]["distance_m"].is_null());
  EXPECT_TRUE(state["hazards"][0]["direction"].is_null());
}

TEST(State, TheSameNumberAfterARestartIsANewHazard)
{
  auto snapshot = with_two_hazards();
  const auto before = nlohmann::json::parse(to_json(snapshot));
  snapshot.hazards[1].first_seen_ns = 999;
  const auto after = nlohmann::json::parse(to_json(snapshot));
  EXPECT_NE(before["hazards"][0]["key"], after["hazards"][0]["key"]);
  EXPECT_EQ(before["hazards"][1]["key"], after["hazards"][1]["key"]);
}

TEST(State, NothingHeardYetIsLostNotClear)
{
  const auto state = nlohmann::json::parse(to_json(Snapshot{}));
  EXPECT_EQ(state["safety"], "lost");
  EXPECT_EQ(state["video_live"], false);
  EXPECT_TRUE(state["nearest_m"].is_null());
}

TEST(State, InvalidTextDoesNotBreakThePage)
{
  auto snapshot = with_two_hazards();
  snapshot.hazards[0].name = "\xff";
  EXPECT_NO_THROW(nlohmann::json::parse(to_json(snapshot)));
}
