#include "hrq_mapping/hazard_list_node.hpp"

#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "sensor_msgs/image_encodings.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace hrq_mapping
{

namespace
{
constexpr int kLogPeriodMs = 2000;
constexpr int kSyncQueue = 10;  // messages kept while waiting for the matching one
}  // namespace

HazardListNode::HazardListNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("hazard_list", options),
  tf_buffer_(get_clock()),
  tf_listener_(tf_buffer_)
{
  // No defaults in code: values come from config/hazard_list.yaml (SYS-MOD-08).
  const auto detections_topic = declare_parameter<std::string>("detections_topic");
  const auto depth_topic = declare_parameter<std::string>("depth_topic");
  const auto camera_info_topic = declare_parameter<std::string>("camera_info_topic");
  const auto pose_topic = declare_parameter<std::string>("pose_topic");
  const auto hazards_topic = declare_parameter<std::string>("hazards_topic");
  const auto confirm_count = declare_parameter<std::int64_t>("confirm_count");
  const double merge_radius_m = declare_parameter<double>("merge_radius_m");
  max_range_m_ = declare_parameter<double>("max_range_m");
  centre_fraction_ = declare_parameter<double>("box_centre_fraction");
  const double depth_tolerance_s = declare_parameter<double>("depth_tolerance_s");
  pose_tolerance_s_ = declare_parameter<double>("pose_tolerance_s");
  pose_history_s_ = declare_parameter<double>("pose_history_s");
  if (confirm_count < 1 || max_range_m_ <= 0.0 || centre_fraction_ <= 0.0 ||
    centre_fraction_ > 1.0 || depth_tolerance_s <= 0.0 || pose_tolerance_s_ <= 0.0 ||
    pose_history_s_ <= 0.0)
  {
    throw std::invalid_argument(
            "confirm_count must be >= 1, box_centre_fraction above 0 and at most 1, the rest > 0");
  }
  hazards_ = std::make_unique<HazardList>(
    merge_radius_m, static_cast<std::uint32_t>(confirm_count));

  // Late joiners get the last list.
  hazards_pub_ = create_publisher<hrq_interfaces::msg::HazardArray>(
    hazards_topic, rclcpp::QoS(1).reliable().transient_local());
  camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {camera_info_ = msg;});
  pose_sub_ = create_subscription<Odometry>(
    pose_topic, rclcpp::SensorDataQoS(),
    // Keep a short history: pictures arrive after the position they were taken at.
    [this](Odometry::ConstSharedPtr msg) {
      poses_.push_back(msg);
      const rclcpp::Time newest(msg->header.stamp);
      while (std::abs((newest - rclcpp::Time(poses_.front()->header.stamp)).seconds()) >
      pose_history_s_)
      {
        poses_.pop_front();
      }
    });

  detections_sub_.subscribe(this, detections_topic, rclcpp::QoS(10).get_rmw_qos_profile());
  // Depth images: reliable, keep-last 1 (D-014).
  depth_sub_.subscribe(this, depth_topic, rclcpp::QoS(1).reliable().get_rmw_qos_profile());
  sync_ = std::make_unique<message_filters::Synchronizer<Policy>>(
    Policy(kSyncQueue), detections_sub_, depth_sub_);
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(depth_tolerance_s));
  sync_->registerCallback(
    std::bind(
      &HazardListNode::on_detections, this, std::placeholders::_1, std::placeholders::_2));
  RCLCPP_INFO(
    get_logger(), "%s + %s, robot position from %s -> %s", detections_topic.c_str(),
    depth_topic.c_str(), pose_topic.c_str(), hazards_topic.c_str());
}

HazardListNode::Odometry::ConstSharedPtr HazardListNode::pose_at(const rclcpp::Time & stamp) const
{
  Odometry::ConstSharedPtr best;
  double best_gap = pose_tolerance_s_;
  for (const auto & pose : poses_) {
    const double gap = std::abs((rclcpp::Time(pose->header.stamp) - stamp).seconds());
    if (gap <= best_gap) {
      best = pose;
      best_gap = gap;
    }
  }
  return best;
}

void HazardListNode::on_detections(
  const Detections::ConstSharedPtr & detections, const Image::ConstSharedPtr & depth)
{
  // Whatever is missing here, stay silent: the safety filter then sees that hazard data stopped
  // and blocks walking (SYS-SAF-03), instead of trusting a list that can no longer grow.
  const rclcpp::Time stamp(detections->header.stamp);
  const auto pose = pose_at(stamp);
  if (!pose) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kLogPeriodMs, "no robot position for this image");
    return;
  }
  if (!camera_info_ || camera_info_->k[0] <= 0.0 || camera_info_->k[4] <= 0.0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogPeriodMs, "no camera parameters yet");
    return;
  }
  if (depth->encoding != sensor_msgs::image_encodings::TYPE_32FC1 || depth->is_bigendian ||
    depth->width != camera_info_->width || depth->height != camera_info_->height ||
    depth->step < depth->width * sizeof(float) || depth->data.size() < depth->step * depth->height)
  {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), kLogPeriodMs,
      "depth image must be little-endian 32FC1 and as large as the camera image");
    return;
  }
  try {
    add_detections(*detections, *depth, *pose);
  } catch (const tf2::TransformException & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kLogPeriodMs, "camera mount unknown: %s", error.what());
    return;
  }
  publish(stamp, pose->header.frame_id);
}

void HazardListNode::add_detections(
  const Detections & detections, const Image & depth, const Odometry & pose)
{
  // Where the camera sits on the robot, then where the robot was when the image was taken.
  tf2::Transform robot_from_camera;
  tf2::fromMsg(
    tf_buffer_.lookupTransform(
      pose.child_frame_id, detections.header.frame_id, tf2::TimePointZero).transform,
    robot_from_camera);
  tf2::Transform world_from_robot;
  tf2::fromMsg(pose.pose.pose, world_from_robot);
  const tf2::Transform world_from_camera = world_from_robot * robot_from_camera;

  const auto & k = camera_info_->k;
  const Intrinsics camera{k[0], k[4], k[2], k[5]};
  const DepthImage image{depth.data.data(), depth.width, depth.height, depth.step};
  const rclcpp::Time stamp(detections.header.stamp);
  for (const auto & detection : detections.detections) {
    if (detection.results.empty()) {
      continue;
    }
    const auto & hypothesis = detection.results[0].hypothesis;
    const Box box{detection.bbox.center.position.x, detection.bbox.center.position.y,
      detection.bbox.size_x, detection.bbox.size_y};
    const auto box_distance = box_depth(image, box, centre_fraction_);
    if (!box_distance) {
      continue;
    }
    const Point seen = back_project(camera, box, *box_distance);
    if (distance(seen, Point{}) > max_range_m_) {
      continue;
    }
    const tf2::Vector3 world = world_from_camera * tf2::Vector3(seen.x, seen.y, seen.z);
    const Point position{world.x(), world.y(), world.z()};
    if (hazards_->add(position, hypothesis.class_id, hypothesis.score, stamp.nanoseconds())) {
      const auto & hazard = hazards_->confirmed().back();
      RCLCPP_INFO(
        get_logger(), "hazard %u on the list: %s at (%.2f, %.2f)", hazard.id,
        hazard.class_name.c_str(), hazard.position.x, hazard.position.y);
    }
  }
}

void HazardListNode::publish(const rclcpp::Time & stamp, const std::string & frame_id)
{
  // Published when empty too: "nothing found" differs from "no data".
  hrq_interfaces::msg::HazardArray array;
  array.header.stamp = stamp;
  array.header.frame_id = frame_id;
  for (const auto & hazard : hazards_->confirmed()) {
    hrq_interfaces::msg::Hazard out;
    out.id = hazard.id;
    out.class_name = hazard.class_name;
    out.position.x = hazard.position.x;
    out.position.y = hazard.position.y;
    out.position.z = hazard.position.z;
    out.confidence = static_cast<float>(hazard.score);
    out.observations = hazard.sightings;
    out.first_seen = rclcpp::Time(hazard.first_seen_ns);
    out.last_seen = rclcpp::Time(hazard.last_seen_ns);
    array.hazards.push_back(out);
  }
  hazards_pub_->publish(array);
}

}  // namespace hrq_mapping
