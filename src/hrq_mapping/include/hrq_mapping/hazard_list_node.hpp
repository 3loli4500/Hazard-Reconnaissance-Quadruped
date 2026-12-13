#ifndef HRQ_MAPPING__HAZARD_LIST_NODE_HPP_
#define HRQ_MAPPING__HAZARD_LIST_NODE_HPP_

#include <deque>
#include <memory>
#include <optional>
#include <string>

#include "hrq_interfaces/msg/hazard_array.hpp"
#include "hrq_mapping/hazard_list.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace hrq_mapping
{

/// Turns detections into a list of hazard positions for the safety filter (SYS-MAP-01 to
/// SYS-MAP-03). Robot-agnostic: topics and numbers come from config/hazard_list.yaml.
class HazardListNode : public rclcpp::Node
{
public:
  explicit HazardListNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Detections = vision_msgs::msg::Detection2DArray;
  using Image = sensor_msgs::msg::Image;
  using Odometry = nav_msgs::msg::Odometry;
  using Policy = message_filters::sync_policies::ApproximateTime<Detections, Image>;

  /// Called with the detections and the depth image of the same camera picture.
  void on_detections(
    const Detections::ConstSharedPtr & detections, const Image::ConstSharedPtr & depth);
  /// The robot position closest to `stamp`, or null when none is close enough.
  Odometry::ConstSharedPtr pose_at(const rclcpp::Time & stamp) const;
  /// Locate every detection in the world and add it to the list.
  void add_detections(const Detections & detections, const Image & depth, const Odometry & pose);
  /// Publish the confirmed hazards.
  void publish(const rclcpp::Time & stamp, const std::string & frame_id);

  std::unique_ptr<HazardList> hazards_;
  double max_range_m_;
  double centre_fraction_;
  double pose_tolerance_s_;
  double pose_history_s_;
  std::deque<Odometry::ConstSharedPtr> poses_;  // the last pose_history_s_ seconds
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;
  // Where the camera is mounted on the robot.
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  // Pairs each detection message with the depth image taken at the same time.
  message_filters::Subscriber<Detections> detections_sub_;
  message_filters::Subscriber<Image> depth_sub_;
  std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr pose_sub_;
  rclcpp::Publisher<hrq_interfaces::msg::HazardArray>::SharedPtr hazards_pub_;
};

}  // namespace hrq_mapping

#endif  // HRQ_MAPPING__HAZARD_LIST_NODE_HPP_
