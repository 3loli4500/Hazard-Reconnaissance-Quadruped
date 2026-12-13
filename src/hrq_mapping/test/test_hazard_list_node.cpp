// Runs the node with made-up detections, depth, camera mount and robot position.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "hrq_mapping/hazard_list_node.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

using hrq_interfaces::msg::HazardArray;
using hrq_mapping::HazardListNode;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using vision_msgs::msg::Detection2DArray;

namespace
{

constexpr int kWidth = 64;
constexpr int kHeight = 48;

rclcpp::NodeOptions options()
{
  return rclcpp::NodeOptions().parameter_overrides(
    {{"detections_topic", "/test_list/detections"}, {"depth_topic", "/test_list/depth"},
      {"camera_info_topic", "/test_list/camera_info"}, {"pose_topic", "/test_list/pose"},
      {"hazards_topic", "/test_list/hazards"}, {"max_range_m", 5.0}, {"merge_radius_m", 0.75},
      {"confirm_count", 3}, {"box_centre_fraction", 0.5}, {"depth_tolerance_s", 0.02},
      {"pose_tolerance_s", 0.05}, {"pose_history_s", 3.0}});
}

}  // namespace

class HazardListNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<HazardListNode>(options());
    tester_ = std::make_shared<rclcpp::Node>("hazard_list_tester");
    const auto reliable = rclcpp::QoS(1).reliable();
    detections_pub_ = tester_->create_publisher<Detection2DArray>("/test_list/detections", 10);
    depth_pub_ = tester_->create_publisher<Image>("/test_list/depth", reliable);
    info_pub_ = tester_->create_publisher<CameraInfo>("/test_list/camera_info", 10);
    pose_pub_ = tester_->create_publisher<Odometry>("/test_list/pose", 10);
    hazards_sub_ = tester_->create_subscription<HazardArray>(
      "/test_list/hazards", rclcpp::QoS(1).reliable().transient_local(),
      [this](HazardArray::ConstSharedPtr msg) {hazards_ = msg;});

    // Camera 0.3 m ahead of and 0.2 m above the robot's centre, looking straight ahead.
    mount_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(tester_);
    geometry_msgs::msg::TransformStamped mount;
    mount.header.frame_id = "test_base";
    mount.child_frame_id = "test_optical";
    mount.transform.translation.x = 0.3;
    mount.transform.translation.z = 0.2;
    mount.transform.rotation.x = -0.5;
    mount.transform.rotation.y = 0.5;
    mount.transform.rotation.z = -0.5;
    mount.transform.rotation.w = 0.5;
    mount_->sendTransform(mount);
    executor_.add_node(node_);
    executor_.add_node(tester_);
  }

  /// Publish frames of one detection `depth` m ahead until `done`, or the time is up.
  void run(
    double depth, const std::function<bool()> & done, bool with_pose = true,
    std::chrono::seconds limit = std::chrono::seconds(10))
  {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      const auto stamp = tester_->now();
      CameraInfo info;
      info.width = kWidth;
      info.height = kHeight;
      info.k = {50.0, 0.0, 32.0, 0.0, 50.0, 24.0, 0.0, 0.0, 1.0};
      info_pub_->publish(info);

      // The robot stands at (10, 5), facing +y.
      Odometry pose;
      pose.header.stamp = stamp;
      pose.header.frame_id = "test_world";
      pose.child_frame_id = "test_base";
      pose.pose.pose.position.x = 10.0;
      pose.pose.pose.position.y = 5.0;
      pose.pose.pose.orientation.z = std::sqrt(0.5);
      pose.pose.pose.orientation.w = std::sqrt(0.5);
      if (with_pose) {
        pose_pub_->publish(pose);
      }
      spin(20);

      Image image;
      image.header.stamp = stamp;
      image.header.frame_id = "test_optical";
      image.width = kWidth;
      image.height = kHeight;
      image.encoding = "32FC1";
      image.step = kWidth * sizeof(float);
      const std::vector<float> pixels(kWidth * kHeight, static_cast<float>(depth));
      image.data.resize(image.step * kHeight);
      std::memcpy(image.data.data(), pixels.data(), image.data.size());
      depth_pub_->publish(image);

      Detection2DArray detections;
      detections.header = image.header;
      detections.detections.resize(1);
      auto & detection = detections.detections[0];
      detection.bbox.center.position.x = 32.0;
      detection.bbox.center.position.y = 24.0;
      detection.bbox.size_x = 10.0;
      detection.bbox.size_y = 8.0;
      detection.results.resize(1);
      detection.results[0].hypothesis.class_id = "mine";
      detection.results[0].hypothesis.score = 0.8;
      detections_pub_->publish(detections);
      spin(30);
    }
  }

  void spin(int milliseconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(1));
    }
  }

  std::shared_ptr<HazardListNode> node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<CameraInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<Odometry>::SharedPtr pose_pub_;
  rclcpp::Subscription<HazardArray>::SharedPtr hazards_sub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> mount_;
  HazardArray::ConstSharedPtr hazards_;
};

TEST_F(HazardListNodeTest, PutsTheHazardWhereItIs)
{
  run(2.0, [this]() {return hazards_ && !hazards_->hazards.empty();});
  ASSERT_TRUE(hazards_);
  EXPECT_EQ(hazards_->header.frame_id, "test_world");
  ASSERT_EQ(hazards_->hazards.size(), 1u);
  const auto & hazard = hazards_->hazards[0];
  // 2 m ahead of a camera that sits 0.3 m ahead of a robot at (10, 5) facing +y.
  EXPECT_NEAR(hazard.position.x, 10.0, 1e-6);
  EXPECT_NEAR(hazard.position.y, 7.3, 1e-6);
  EXPECT_NEAR(hazard.position.z, 0.2, 1e-6);
  EXPECT_EQ(hazard.class_name, "mine");
  EXPECT_GE(hazard.observations, 3u);
}

TEST_F(HazardListNodeTest, PublishesAnEmptyListWhenTheDetectionIsTooFar)
{
  int lists = 0;
  run(
    6.0, [&]() {
      lists += hazards_ ? 1 : 0;
      return lists > 10;
    });
  ASSERT_TRUE(hazards_);
  EXPECT_TRUE(hazards_->hazards.empty());
}

TEST_F(HazardListNodeTest, StaysSilentWithoutARobotPosition)
{
  run(2.0, [this]() {return hazards_ != nullptr;}, false, std::chrono::seconds(2));
  EXPECT_FALSE(hazards_);
}
