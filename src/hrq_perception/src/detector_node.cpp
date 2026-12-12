#include "hrq_perception/detector_node.hpp"

#include <cstdlib>
#include <exception>
#include <stdexcept>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "hrq_perception/annotate.hpp"

namespace hrq_perception
{

using vision_msgs::msg::Detection2DArray;

Detection2DArray to_message(
  const std::vector<Detection> & detections, const std_msgs::msg::Header & header)
{
  Detection2DArray array;
  array.header = header;
  for (const auto & d : detections) {
    vision_msgs::msg::Detection2D out;
    out.header = header;
    out.bbox.center.position.x = d.box.cx;
    out.bbox.center.position.y = d.box.cy;
    out.bbox.size_x = d.box.w;
    out.bbox.size_y = d.box.h;
    out.results.resize(1);
    out.results[0].hypothesis.class_id = d.class_name;
    out.results[0].hypothesis.score = d.score;
    array.detections.push_back(out);
  }
  return array;
}

DetectorNode::DetectorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("detector", options)
{
  // No defaults in code: values come from config/detector.yaml (SYS-MOD-08).
  const auto image_topic = declare_parameter<std::string>("image_topic");
  const auto detections_topic = declare_parameter<std::string>("detections_topic");
  const auto annotated_topic = declare_parameter<std::string>("annotated_topic");
  const auto backend_name = declare_parameter<std::string>("backend");
  BackendConfig config;
  const char * home = std::getenv("HOME");
  config.model_path = resolve_model_path(
    declare_parameter<std::string>("model_path"), home != nullptr ? home : "",
    ament_index_cpp::get_package_share_directory("hrq_perception") + "/models");
  config.device = declare_parameter<std::string>("device");
  config.conf_threshold = conf_threshold_ = declare_parameter<double>("conf_threshold");
  config.iou_threshold = declare_parameter<double>("iou_threshold");
  config.cpu_threads = static_cast<int>(declare_parameter<std::int64_t>("cpu_threads"));
  for (const auto & name : declare_parameter<std::vector<std::string>>("classes")) {
    if (!name.empty()) {  // [''] in the YAML file means every class
      classes_.push_back(name);
    }
  }
  limiter_ = std::make_unique<RateLimiter>(declare_parameter<double>("max_rate_hz"));
  annotate_ = declare_parameter<bool>("publish_annotated");
  const double stats_period_s = declare_parameter<double>("stats_period_s");
  if (conf_threshold_ < 0.0 || conf_threshold_ > 1.0 || config.iou_threshold < 0.0 ||
    config.iou_threshold > 1.0 || config.cpu_threads < 0 || stats_period_s <= 0.0)
  {
    throw std::invalid_argument(
            "conf_threshold and iou_threshold must be 0 to 1, cpu_threads >= 0, "
            "stats_period_s > 0");
  }

  backend_ = create_backend(backend_name);
  backend_->load(config);
  RCLCPP_INFO(
    get_logger(), "%s: %s", backend_name.c_str(), backend_->description().c_str());
  if (!backend_->warning().empty()) {
    RCLCPP_WARN(get_logger(), "%s: %s", backend_name.c_str(), backend_->warning().c_str());
  }

  detections_pub_ = create_publisher<Detection2DArray>(detections_topic, rclcpp::QoS(10));
  // Raw images: reliable, keep-last 1 (D-014). While the detector is busy the queue of one holds
  // only the newest frame, so stale frames are dropped, never queued.
  const auto image_qos = rclcpp::QoS(1).reliable();
  annotated_pub_ = create_publisher<sensor_msgs::msg::Image>(annotated_topic, image_qos);
  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    image_topic, image_qos,
    [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {on_image(msg);});
  stats_timer_ = create_wall_timer(
    std::chrono::duration<double>(stats_period_s), [this]() {log_stats();});
  RCLCPP_INFO(get_logger(), "%s -> %s", image_topic.c_str(), detections_topic.c_str());
}

void DetectorNode::on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  const auto start = std::chrono::steady_clock::now();
  if (!limiter_->allow(std::chrono::duration<double>(start.time_since_epoch()).count())) {
    return;
  }
  constexpr int kLogPeriodMs = 2000;
  try {
    const auto image = cv_bridge::toCvShare(msg, "bgr8");
    const auto detections =
      select_detections(backend_->infer(image->image), conf_threshold_, classes_);
    // Published when empty too: "nothing seen" differs from "the detector stopped".
    detections_pub_->publish(to_message(detections, msg->header));
    ++frames_;
    busy_ += std::chrono::steady_clock::now() - start;
    if (annotate_ && annotated_pub_->get_subscription_count() > 0) {
      publish_annotated(msg, detections);
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), kLogPeriodMs, "frame skipped: %s", error.what());
  }
}

void DetectorNode::publish_annotated(
  const sensor_msgs::msg::Image::ConstSharedPtr & msg, const std::vector<Detection> & detections)
{
  const auto image = cv_bridge::toCvCopy(msg, "bgr8");
  draw_detections(image->image, detections);
  annotated_pub_->publish(*image->toImageMsg());
}

void DetectorNode::log_stats()
{
  const auto now = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now - stats_start_).count();
  if (frames_ > 0) {
    RCLCPP_INFO(
      get_logger(), "%.1f Hz, %.1f ms per frame", static_cast<double>(frames_) / elapsed,
      busy_.count() * 1000.0 / static_cast<double>(frames_));
  } else {
    RCLCPP_WARN(get_logger(), "no frames processed in the last %.0f s", elapsed);
  }
  frames_ = 0;
  busy_ = std::chrono::duration<double>(0.0);
  stats_start_ = now;
}

}  // namespace hrq_perception
