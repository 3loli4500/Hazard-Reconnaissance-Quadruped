#include "hrq_operator/operator_node.hpp"

#include <cmath>
#include <cstdint>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/imgcodecs.hpp"

namespace hrq_operator
{

namespace
{

/// The banner for a safety status message.
Safety safety_of(const hrq_interfaces::msg::SafetyStatus & status)
{
  using hrq_interfaces::msg::SafetyStatus;
  switch (status.state) {
    case SafetyStatus::CLEAR: return Safety::kClear;
    case SafetyStatus::BLOCKED: return Safety::kBlocked;
    case SafetyStatus::ESTOP: return Safety::kEstop;
    case SafetyStatus::STALE: return Safety::kNoData;
    default: return Safety::kLost;  // never show an unknown state as clear
  }
}

}  // namespace

OperatorNode::OperatorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("operator_screen", options)
{
  // No defaults in code: values come from config/operator.yaml (SYS-MOD-08).
  const auto address = declare_parameter<std::string>("address");
  const auto port = declare_parameter<std::int64_t>("port");
  const auto image_topic = declare_parameter<std::string>("image_topic");
  fallback_topic_ = declare_parameter<std::string>("fallback_image_topic");
  const auto status_topic = declare_parameter<std::string>("status_topic");
  const auto hazards_topic = declare_parameter<std::string>("hazards_topic");
  const auto pose_topic = declare_parameter<std::string>("pose_topic");
  const auto drive_topic = declare_parameter<std::string>("drive_topic");
  fixed_.hazard_blocking = declare_parameter<bool>("hazard_blocking");
  fixed_.estop_hint = declare_parameter<std::string>("estop_hint");
  fixed_.poll_period_s = declare_parameter<double>("poll_period_s");
  fixed_.link_timeout_s = declare_parameter<double>("link_timeout_s");
  video_timeout_s_ = declare_parameter<double>("video_timeout_s");
  drive_timeout_s_ = declare_parameter<double>("drive_timeout_s");
  fallback_after_s_ = declare_parameter<double>("fallback_after_s");
  const auto quality = declare_parameter<std::int64_t>("jpeg_quality");
  const auto class_names = declare_parameter<std::vector<std::string>>("class_names");
  const auto class_labels = declare_parameter<std::vector<std::string>>("class_labels");
  if (port < 0 || port > 65535 || quality < 1 || quality > 100) {
    throw std::invalid_argument("port must be 0 to 65535 and jpeg_quality 1 to 100");
  }
  if (fixed_.poll_period_s <= 0.0 || fixed_.link_timeout_s <= 0.0 || video_timeout_s_ <= 0.0 ||
    drive_timeout_s_ <= 0.0 || fallback_after_s_ <= 0.0)
  {
    throw std::invalid_argument("poll_period_s and the timeouts must be > 0");
  }
  if (class_names.size() != class_labels.size()) {
    throw std::invalid_argument("class_names and class_labels must be equally long");
  }
  for (std::size_t i = 0; i < class_names.size(); ++i) {
    labels_[class_names[i]] = class_labels[i];
  }
  jpeg_quality_ = static_cast<int>(quality);
  load_page();

  // Camera images: reliable, keep-last 1 (D-014).
  image_sub_ = create_subscription<Image>(
    image_topic, rclcpp::QoS(1).reliable(), [this](Image::ConstSharedPtr msg) {
      last_boxes_ = Clock::now();
      show(msg);
    });
  if (!fallback_topic_.empty()) {
    video_timer_ = create_wall_timer(
      std::chrono::duration<double>(fallback_after_s_ / 2.0), [this]() {check_video();});
  }
  status_sub_ = create_subscription<SafetyStatus>(
    status_topic, rclcpp::QoS(10), [this](SafetyStatus::ConstSharedPtr msg) {
      const std::lock_guard<std::mutex> lock(mutex_);
      status_.set(msg);
    });
  hazards_sub_ = create_subscription<HazardArray>(
    hazards_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](HazardArray::ConstSharedPtr msg) {
      const std::lock_guard<std::mutex> lock(mutex_);
      hazards_.set(msg);
    });
  pose_sub_ = create_subscription<Odometry>(
    pose_topic, rclcpp::SensorDataQoS(), [this](Odometry::ConstSharedPtr msg) {
      const std::lock_guard<std::mutex> lock(mutex_);
      pose_.set(msg);
    });
  // Drive commands only arrive while the enable button is held (SYS-TEL-02).
  drive_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    drive_topic, rclcpp::QoS(10), [this](geometry_msgs::msg::Twist::ConstSharedPtr) {
      const std::lock_guard<std::mutex> lock(mutex_);
      last_drive_ = Clock::now();
    });

  const std::string place = address + ":" + std::to_string(port);
  try {
    server_ = std::make_unique<WebServer>(
      address, static_cast<std::uint16_t>(port),
      [this](const std::string & target) {return on_request(target);});
  } catch (const std::exception & error) {
    throw std::runtime_error("operator screen: cannot open " + place + ": " + error.what());
  }
  RCLCPP_INFO(
    get_logger(), "operator screen: open http://%s:%u in a browser%s",
    address == "0.0.0.0" ? "<this computer's address>" : address.c_str(), server_->port(),
    address == "0.0.0.0" ? " (anyone on the network can watch)" : "");
}

void OperatorNode::show(const Image::ConstSharedPtr & image)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  image_.set(image);
  ++frame_;
}

void OperatorNode::check_video()
{
  const std::chrono::duration<double> quiet = Clock::now() - last_boxes_;
  if (quiet.count() <= fallback_after_s_) {
    fallback_sub_.reset();
  } else if (!fallback_sub_) {
    RCLCPP_WARN(get_logger(), "no pictures from the detector: showing the plain camera");
    fallback_sub_ = create_subscription<Image>(
      fallback_topic_, rclcpp::QoS(1).reliable(),
      [this](Image::ConstSharedPtr msg) {show(msg);});
  }
}

void OperatorNode::load_page()
{
  auto folder = declare_parameter<std::string>("web_dir");
  if (folder.empty()) {
    folder = ament_index_cpp::get_package_share_directory("hrq_operator") + "/web";
  }
  // Only these files are served, so no request can reach another file.
  const auto add = [&](const std::string & target, const std::string & file,
    const std::string & type) {
      std::ifstream in(folder + "/" + file, std::ios::binary);
      std::ostringstream text;
      if (!in || !(text << in.rdbuf())) {
        throw std::runtime_error("cannot read " + folder + "/" + file);
      }
      pages_[target] = {200, type, text.str(), ""};
    };
  add("/", "index.html", "text/html; charset=utf-8");
  add("/style.css", "style.css", "text/css; charset=utf-8");
  add("/app.js", "app.js", "text/javascript; charset=utf-8");
}

Reply OperatorNode::on_request(const std::string & target)
{
  const auto mark = target.find('?');
  const std::string path = target.substr(0, mark);
  if (path == "/state") {
    return {200, "application/json", to_json(snapshot()), ""};
  }
  if (path == "/frame.jpg") {
    // ?shown=<number of the picture on the screen>: no picture is sent twice.
    const std::string query = mark == std::string::npos ? "" : target.substr(mark + 1);
    return frame_reply(query.rfind("shown=", 0) == 0 ? query.substr(6) : "");
  }
  const auto page = pages_.find(path);
  return page != pages_.end() ? page->second : Reply{404, "text/plain", "not found\n", ""};
}

Reply OperatorNode::frame_reply(const std::string & shown)
{
  Image::ConstSharedPtr image;
  std::string number;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    image = image_.msg;
    number = std::to_string(frame_);
  }
  if (!image || number == shown) {
    return {204, "text/plain", "", ""};
  }
  if (encoded_.frame != number) {
    const auto picture = cv_bridge::toCvShare(image, "bgr8");
    std::vector<unsigned char> jpeg;
    cv::imencode(".jpg", picture->image, jpeg, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_});
    encoded_ = {200, "image/jpeg", std::string(jpeg.begin(), jpeg.end()), number};
  }
  return encoded_;
}

Snapshot OperatorNode::snapshot() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  Snapshot out = fixed_;
  if (status_.fresh(fixed_.link_timeout_s)) {
    out.safety = safety_of(*status_.msg);
    if (status_.msg->has_nearest_hazard) {
      out.nearest_m = status_.msg->nearest_hazard_distance;
    }
  }
  out.video_live = image_.fresh(video_timeout_s_);
  out.driving = last_drive_ &&
    std::chrono::duration<double>(Clock::now() - *last_drive_).count() <= drive_timeout_s_;
  if (!hazards_.msg) {
    return out;
  }
  if (pose_.fresh(fixed_.link_timeout_s) &&
    pose_.msg->header.frame_id == hazards_.msg->header.frame_id)
  {
    const auto & p = pose_.msg->pose.pose.position;
    const auto & q = pose_.msg->pose.pose.orientation;
    const Pose robot{p.x, p.y,
      std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    if (std::isfinite(robot.x) && std::isfinite(robot.y) && std::isfinite(robot.yaw)) {
      out.robot = robot;
    }
  }
  for (const auto & hazard : hazards_.msg->hazards) {
    out.hazards.push_back(
      {hazard.id, rclcpp::Time(hazard.first_seen).nanoseconds(), label(hazard.class_name),
        hazard.position.x, hazard.position.y});
  }
  return out;
}

std::string OperatorNode::label(const std::string & class_name) const
{
  const auto found = labels_.find(class_name);
  return found != labels_.end() ? found->second : "Hazard";
}

}  // namespace hrq_operator
