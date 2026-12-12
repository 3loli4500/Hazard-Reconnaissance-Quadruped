#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "hrq_perception/detection_logic.hpp"

using hrq_perception::Box;
using hrq_perception::Candidate;
using hrq_perception::Detection;
using hrq_perception::RateLimiter;

TEST(Letterbox, PadsTheShortSideAndMapsBoxesBack)
{
  // 640x480 into 320x320: scale 0.5, 320x240, 40 px above and below.
  const auto fit = hrq_perception::fit_letterbox(640, 480, 320, 320);
  EXPECT_DOUBLE_EQ(fit.scale, 0.5);
  EXPECT_EQ(fit.width, 320);
  EXPECT_EQ(fit.height, 240);
  EXPECT_EQ(fit.pad_left, 0);
  EXPECT_EQ(fit.pad_top, 40);
  const Box box = hrq_perception::to_image(Box{100, 90, 20, 10}, fit, 640, 480);
  EXPECT_DOUBLE_EQ(box.cx, 200.0);
  EXPECT_DOUBLE_EQ(box.cy, 100.0);
  EXPECT_DOUBLE_EQ(box.w, 40.0);
  EXPECT_DOUBLE_EQ(box.h, 20.0);
}

TEST(Letterbox, ClipsBoxesToTheImage)
{
  const auto fit = hrq_perception::fit_letterbox(100, 100, 100, 100);
  const Box edge = hrq_perception::to_image(Box{0, 50, 20, 10}, fit, 100, 100);
  EXPECT_DOUBLE_EQ(edge.cx, 5.0);
  EXPECT_DOUBLE_EQ(edge.w, 10.0);
  const Box outside = hrq_perception::to_image(Box{-50, 50, 20, 10}, fit, 100, 100);
  EXPECT_DOUBLE_EQ(outside.w, 0.0);
}

TEST(Letterbox, RejectsEmptySizes)
{
  EXPECT_THROW(hrq_perception::fit_letterbox(0, 480, 320, 320), std::invalid_argument);
}

TEST(DecodeYolo, TakesTheBestClassOfEachAnchorAboveTheThreshold)
{
  // 2 classes, 3 anchors; one row per channel: cx, cy, w, h, class 0, class 1.
  const std::vector<float> data{
    10, 20, 30,
    11, 21, 31,
    4, 5, 6,
    7, 8, 9,
    0.9F, 0.1F, 0.2F,
    0.3F, 0.75F, 0.3F};
  const auto found = hrq_perception::decode_yolo(data.data(), 6, 3, 0.5);
  ASSERT_EQ(found.size(), 2u);
  EXPECT_EQ(found[0].class_index, 0u);
  EXPECT_FLOAT_EQ(found[0].score, 0.9);
  EXPECT_DOUBLE_EQ(found[0].box.h, 7.0);
  EXPECT_EQ(found[1].class_index, 1u);
  EXPECT_DOUBLE_EQ(found[1].box.cx, 20.0);
  EXPECT_THROW(hrq_perception::decode_yolo(data.data(), 4, 3, 0.5), std::invalid_argument);
}

TEST(Iou, MatchesHandComputedValues)
{
  const Box a{5, 5, 10, 10};
  EXPECT_DOUBLE_EQ(hrq_perception::iou(a, a), 1.0);
  EXPECT_DOUBLE_EQ(hrq_perception::iou(a, Box{10, 5, 10, 10}), 50.0 / 150.0);
  EXPECT_DOUBLE_EQ(hrq_perception::iou(a, Box{15, 5, 10, 10}), 0.0);  // touching edges
}

TEST(SuppressOverlaps, KeepsTheBestPerClassAndFarAwayBoxes)
{
  const auto kept = hrq_perception::suppress_overlaps(
    {Candidate{0, 0.6, Box{5, 5, 10, 10}}, Candidate{0, 0.9, Box{6, 5, 10, 10}},
      Candidate{1, 0.5, Box{5, 5, 10, 10}}, Candidate{0, 0.7, Box{50, 5, 10, 10}}}, 0.5);
  ASSERT_EQ(kept.size(), 3u);
  EXPECT_DOUBLE_EQ(kept[0].score, 0.9);
  EXPECT_DOUBLE_EQ(kept[1].score, 0.7);
  EXPECT_EQ(kept[2].class_index, 1u);  // same place, other class: kept
}

TEST(SelectDetections, AppliesThresholdAndClassList)
{
  const std::vector<Detection> all{
    {"mine", 0.5, {}}, {"mine", 0.49, {}}, {"can", 0.9, {}}};
  EXPECT_EQ(hrq_perception::select_detections(all, 0.5, {}).size(), 2u);
  const auto mines = hrq_perception::select_detections(all, 0.5, {"mine"});
  ASSERT_EQ(mines.size(), 1u);
  EXPECT_EQ(mines[0].class_name, "mine");
}

TEST(ParseClassNames, ReadsThePythonDictOfAnExport)
{
  const std::vector<std::string> expected{"at_mine", "cat's eye", "a, b: {c}", "it's"};
  EXPECT_EQ(
    hrq_perception::parse_class_names(
      R"({0: 'at_mine', 1: "cat's eye", 2: 'a, b: {c}', 3: 'it\'s'})"), expected);
}

TEST(ParseClassNames, RejectsMalformedText)
{
  for (const std::string text :
    {"", "{}", "[0]", "{1: 'a'}", "{0: 'a' 1: 'b'}", "{0: 'a", "{0: a}", "{0: 'a', 2: 'b'}"})
  {
    EXPECT_THROW(hrq_perception::parse_class_names(text), std::invalid_argument) << text;
  }
}

TEST(RateLimiter, KeepsTheAverageRateAndDoesNotBurstAfterAGap)
{
  RateLimiter limiter(15.0);
  int passed = 0;
  for (int i = 0; i < 200; ++i) {  // 20 Hz for 10 s
    passed += limiter.allow(100.0 + i * 0.05) ? 1 : 0;
  }
  EXPECT_NEAR(passed, 150, 2);
  EXPECT_TRUE(limiter.allow(200.0));
  EXPECT_FALSE(limiter.allow(200.01));
}

TEST(RateLimiter, ZeroMeansNoLimitAndNegativeIsRejected)
{
  RateLimiter limiter(0.0);
  EXPECT_TRUE(limiter.allow(1.0));
  EXPECT_TRUE(limiter.allow(1.0));
  EXPECT_THROW(RateLimiter(-1.0), std::invalid_argument);
}

TEST(ModelPath, NameInThePackageFullPathAndHome)
{
  using hrq_perception::resolve_model_path;
  EXPECT_EQ(resolve_model_path("a.onnx", "/home/me", "/share/models"), "/share/models/a.onnx");
  EXPECT_EQ(resolve_model_path("/data/a.onnx", "/home/me", "/share/models"), "/data/a.onnx");
  EXPECT_EQ(resolve_model_path("~/a.onnx", "/home/me", "/share/models"), "/home/me/a.onnx");
  EXPECT_EQ(resolve_model_path("", "/home/me", "/share/models"), "");
}

TEST(ModelPath, RecognisesAGitLfsPointer)
{
  EXPECT_TRUE(hrq_perception::is_lfs_pointer("version https://git-lfs.github.com/spec/v1\noid"));
  EXPECT_FALSE(hrq_perception::is_lfs_pointer("\x08\x0apytorch"));
}
