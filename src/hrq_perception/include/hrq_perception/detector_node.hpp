#ifndef HRQ_PERCEPTION__DETECTOR_NODE_HPP_
#define HRQ_PERCEPTION__DETECTOR_NODE_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "hrq_perception/detection_logic.hpp"
#include "hrq_perception/detector_backend.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace hrq_perception
{

/// Convert detections to a message stamped with the image's header.
vision_msgs::msg::Detection2DArray to_message(
  const std::vector<Detection> & detections, const std_msgs::msg::Header & header);

/// Runs the chosen backend on a camera topic and publishes detections (SYS-DET-01 to SYS-DET-04).
/// Robot-agnostic: every topic and number comes from parameters (config/detector.yaml).
class DetectorNode : public rclcpp::Node
{
public:
  explicit DetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  /// Run the detector on one picture, unless the rate limit skips it.
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg);
  /// Publish the picture with the boxes drawn on it.
  void publish_annotated(
    const sensor_msgs::msg::Image::ConstSharedPtr & msg,
    const std::vector<Detection> & detections);
  /// Log the achieved rate and time per picture since the last call.
  void log_stats();

  std::unique_ptr<DetectorBackend> backend_;
  std::unique_ptr<RateLimiter> limiter_;
  double conf_threshold_;
  std::vector<std::string> classes_;
  bool annotate_;
  // Counters for log_stats().
  std::size_t frames_{0};
  std::chrono::duration<double> busy_{0.0};
  std::chrono::steady_clock::time_point stats_start_{std::chrono::steady_clock::now()};
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
};

}  // namespace hrq_perception

#endif  // HRQ_PERCEPTION__DETECTOR_NODE_HPP_
