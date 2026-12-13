// Position maths and the hazard list, without ROS.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "hrq_mapping/hazard_list.hpp"

using hrq_mapping::back_project;
using hrq_mapping::Box;
using hrq_mapping::box_depth;
using hrq_mapping::DepthImage;
using hrq_mapping::HazardList;
using hrq_mapping::Point;

namespace
{

constexpr std::size_t kWidth = 10;
constexpr std::size_t kHeight = 8;

DepthImage view(const std::vector<float> & pixels)
{
  return DepthImage{
    reinterpret_cast<const std::uint8_t *>(pixels.data()), kWidth, kHeight,
    kWidth * sizeof(float)};
}

std::vector<float> filled(float depth) {return std::vector<float>(kWidth * kHeight, depth);}

}  // namespace

TEST(BoxDepth, UsesOnlyTheMiddleOfTheBox)
{
  auto pixels = filled(9.0F);
  for (std::size_t v = 3; v < 5; ++v) {
    for (std::size_t u = 4; u < 6; ++u) {
      pixels[v * kWidth + u] = 2.0F;
    }
  }
  EXPECT_DOUBLE_EQ(box_depth(view(pixels), Box{5, 4, 4, 4}, 0.5).value(), 2.0);
}

TEST(BoxDepth, SkipsPixelsWithoutDepth)
{
  auto pixels = filled(std::numeric_limits<float>::infinity());
  pixels[4 * kWidth + 5] = 3.0F;
  pixels[4 * kWidth + 4] = 0.0F;
  pixels[3 * kWidth + 4] = std::nanf("");
  EXPECT_DOUBLE_EQ(box_depth(view(pixels), Box{5, 4, 4, 4}, 0.5).value(), 3.0);
}

TEST(BoxDepth, NothingWhenNoPixelIsValid)
{
  EXPECT_FALSE(box_depth(view(filled(std::nanf(""))), Box{5, 4, 4, 4}, 0.5).has_value());
}

TEST(BoxDepth, StaysInsideTheImage)
{
  const auto pixels = filled(1.5F);
  EXPECT_DOUBLE_EQ(box_depth(view(pixels), Box{0, 0, 6, 6}, 1.0).value(), 1.5);
  EXPECT_DOUBLE_EQ(box_depth(view(pixels), Box{10, 8, 6, 6}, 1.0).value(), 1.5);
  EXPECT_FALSE(box_depth(view(pixels), Box{-50, 4, 4, 4}, 1.0).has_value());
  EXPECT_FALSE(box_depth(view(pixels), Box{50, 4, 4, 4}, 1.0).has_value());
}

TEST(BackProject, MatchesAHandComputedPoint)
{
  // 100 px right of and 50 px below the image centre, focal length 200 px, 4 m away.
  const Point p = back_project({200.0, 200.0, 320.0, 240.0}, Box{420, 290, 10, 10}, 4.0);
  EXPECT_DOUBLE_EQ(p.x, 2.0);
  EXPECT_DOUBLE_EQ(p.y, 1.0);
  EXPECT_DOUBLE_EQ(p.z, 4.0);
}

TEST(HazardListTest, ListsAHazardOnTheThirdSighting)
{
  HazardList list(0.75, 3);
  EXPECT_FALSE(list.add({1.0, 2.0, 0.0}, "mine", 0.7, 100));
  EXPECT_FALSE(list.add({1.2, 2.0, 0.0}, "mine", 0.9, 200));
  EXPECT_TRUE(list.confirmed().empty());
  EXPECT_TRUE(list.add({1.1, 2.0, 0.3}, "mine", 0.8, 300));
  ASSERT_EQ(list.confirmed().size(), 1u);
  const auto & hazard = list.confirmed()[0];
  EXPECT_EQ(hazard.id, 1u);
  EXPECT_EQ(hazard.sightings, 3u);
  EXPECT_NEAR(hazard.position.x, 1.1, 1e-9);
  EXPECT_NEAR(hazard.position.z, 0.1, 1e-9);
  EXPECT_DOUBLE_EQ(hazard.score, 0.9);
  EXPECT_EQ(hazard.first_seen_ns, 100);
  EXPECT_EQ(hazard.last_seen_ns, 300);
}

TEST(HazardListTest, MergesByDistanceWhateverTheClass)
{
  HazardList list(0.75, 1);
  EXPECT_TRUE(list.add({0.0, 0.0, 0.0}, "shell", 0.6, 1));
  EXPECT_FALSE(list.add({0.74, 0.0, 0.0}, "mine", 0.9, 2));
  ASSERT_EQ(list.confirmed().size(), 1u);
  EXPECT_EQ(list.confirmed()[0].class_name, "mine");  // the better-scoring sighting
  EXPECT_NEAR(list.confirmed()[0].position.x, 0.37, 1e-9);
  EXPECT_TRUE(list.add({0.37 + 0.76, 0.0, 0.0}, "mine", 0.9, 3));
  EXPECT_EQ(list.confirmed()[1].id, 2u);
}

TEST(HazardListTest, SightingsInDifferentPlacesDoNotAddUp)
{
  HazardList list(0.75, 3);
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(list.add({2.0 * i, 0.0, 0.0}, "mine", 0.9, i));
  }
  EXPECT_TRUE(list.confirmed().empty());
}

TEST(HazardListTest, RejectsBadSettings)
{
  EXPECT_THROW(HazardList(0.0, 3), std::invalid_argument);
  EXPECT_THROW(HazardList(0.75, 0), std::invalid_argument);
}
