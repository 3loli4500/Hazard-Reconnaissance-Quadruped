// Runs the node with a fake backend: message conversion, filtering and the annotated image.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "hrq_perception/detector_node.hpp"

using hrq_perception::BackendConfig;
using hrq_perception::Box;
using hrq_perception::Detection;
using hrq_perception::DetectorNode;
using sensor_msgs::msg::Image;
using vision_msgs::msg::Detection2DArray;

namespace
{

class FakeBackend : public hrq_perception::DetectorBackend
{
public:
  void load(const BackendConfig & config) override
  {
    if (config.model_path != "fake.model") {
      throw std::runtime_error("no model at " + config.model_path);
    }
  }

  std::vector<Detection> infer(const cv::Mat &) override
  {
    return {{"mine", 0.8, Box{16, 12, 10, 8}}, {"mine", 0.2, Box{5, 5, 2, 2}},
      {"can", 0.9, Box{8, 8, 4, 4}}};
  }

  std::string description() const override {return "fake";}
};

HRQ_REGISTER_BACKEND("fake", FakeBackend);

rclcpp::NodeOptions options(const std::string & model = "fake.model")
{
  return rclcpp::NodeOptions().parameter_overrides(
    {{"image_topic", "/test_detector/image"}, {"detections_topic", "/test_detector/detections"},
      {"annotated_topic", "/test_detector/annotated"}, {"backend", "fake"},
      {"model_path", model}, {"device", "cpu"}, {"conf_threshold", 0.5}, {"iou_threshold", 0.5},
      {"cpu_threads", 1}, {"classes", std::vector<std::string>{"mine"}}, {"max_rate_hz", 0.0},
      {"publish_annotated", true}, {"stats_period_s", 60.0}});
}

Image grey_image()
{
  Image image;
  image.header.frame_id = "test_optical_frame";
  image.header.stamp.sec = 42;
  image.width = 32;
  image.height = 24;
  image.encoding = "rgb8";
  image.step = image.width * 3;
  image.data.assign(image.step * image.height, 128);
  return image;
}

}  // namespace

class DetectorNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(DetectorNodeTest, PublishesSelectedDetectionsWithTheImageHeader)
{
  const auto node = std::make_shared<DetectorNode>(options());
  const auto tester = std::make_shared<rclcpp::Node>("detector_tester");
  const auto qos = rclcpp::QoS(1).reliable();
  const auto pub = tester->create_publisher<Image>("/test_detector/image", qos);
  Detection2DArray::ConstSharedPtr detections;
  Image::ConstSharedPtr annotated;
  const auto detections_sub = tester->create_subscription<Detection2DArray>(
    "/test_detector/detections", 10,
    [&](Detection2DArray::ConstSharedPtr msg) {detections = msg;});
  const auto annotated_sub = tester->create_subscription<Image>(
    "/test_detector/annotated", qos, [&](Image::ConstSharedPtr msg) {annotated = msg;});

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(tester);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while ((!detections || !annotated) && std::chrono::steady_clock::now() < deadline) {
    pub->publish(grey_image());
    executor.spin_some();
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }

  ASSERT_TRUE(detections);
  EXPECT_EQ(detections->header.frame_id, "test_optical_frame");
  EXPECT_EQ(detections->header.stamp.sec, 42);
  ASSERT_EQ(detections->detections.size(), 1u);  // low score and other class are dropped
  const auto & d = detections->detections[0];
  EXPECT_EQ(d.results.at(0).hypothesis.class_id, "mine");
  EXPECT_DOUBLE_EQ(d.results.at(0).hypothesis.score, 0.8);
  EXPECT_DOUBLE_EQ(d.bbox.center.position.x, 16.0);
  EXPECT_DOUBLE_EQ(d.bbox.size_y, 8.0);
  ASSERT_TRUE(annotated);
  EXPECT_EQ(annotated->width, 32u);
  EXPECT_EQ(annotated->header.stamp.sec, 42);
  EXPECT_NE(annotated->data, grey_image().data);
}

TEST_F(DetectorNodeTest, FailsAtStartWhenTheModelIsMissing)
{
  EXPECT_THROW(DetectorNode(options("other.model")), std::runtime_error);
}

TEST(ToMessage, AnEmptyListKeepsTheHeader)
{
  std_msgs::msg::Header header;
  header.frame_id = "cam";
  const auto msg = hrq_perception::to_message({}, header);
  EXPECT_TRUE(msg.detections.empty());
  EXPECT_EQ(msg.header.frame_id, "cam");
}

TEST(ExpandHome, ReplacesOnlyALeadingTilde)
{
  EXPECT_EQ(hrq_perception::expand_home("/a/~/b"), "/a/~/b");
  EXPECT_EQ(hrq_perception::expand_home("~/x").find('~'), std::string::npos);
}
