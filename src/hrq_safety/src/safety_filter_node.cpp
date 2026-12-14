// Safety filter: teleop command -> robot command, with e-stop, command timeout and hazard blocking.
// Robot-agnostic: every topic and number comes from parameters (config/safety.yaml).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "hrq_interfaces/msg/hazard_array.hpp"
#include "hrq_interfaces/msg/safety_status.hpp"
#include "hrq_safety/filter_logic.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace hrq_safety
{

using hrq_interfaces::msg::HazardArray;
using nav_msgs::msg::Odometry;
using SafetyStatus = hrq_interfaces::msg::SafetyStatus;
// The state is published as a plain number, so both lists must agree.
static_assert(SafetyStatus::CLEAR == static_cast<std::uint8_t>(State::kClear), "state mismatch");
static_assert(SafetyStatus::BLOCKED == static_cast<std::uint8_t>(State::kBlocked),
    "state mismatch");
static_assert(SafetyStatus::ESTOP == static_cast<std::uint8_t>(State::kEstop), "state mismatch");
static_assert(SafetyStatus::STALE == static_cast<std::uint8_t>(State::kStale), "state mismatch");

/// The only path from the joystick to the robot (SYS-SAF-01 to SYS-SAF-04). It feeds the newest
/// command, e-stop, hazard list and robot position to decide() and sends on the result.
class SafetyFilterNode : public rclcpp::Node
{
public:
  SafetyFilterNode()
  : rclcpp::Node("safety_filter"),
    steady_(RCL_STEADY_TIME)
  {
    // No defaults in code: values come from config/safety.yaml (SYS-MOD-08).
    const auto input_topic = declare_parameter<std::string>("input_topic");
    const auto output_topic = declare_parameter<std::string>("output_topic");
    const auto estop_topic = declare_parameter<std::string>("estop_topic");
    const auto status_topic = declare_parameter<std::string>("status_topic");
    const auto hazards_topic = declare_parameter<std::string>("hazards_topic");
    const auto pose_topic = declare_parameter<std::string>("pose_topic");
    params_.cmd_timeout_s = declare_parameter<double>("cmd_timeout_s");
    params_.neutral_epsilon = declare_parameter<double>("neutral_epsilon");
    params_.hazard_blocking = declare_parameter<bool>("hazard_blocking");
    params_.hazard_timeout_s = declare_parameter<double>("hazard_timeout_s");
    params_.block_distance_m = declare_parameter<double>("block_distance_m");
    const double half_angle_deg = declare_parameter<double>("block_half_angle_deg");
    params_.block_half_angle_rad = half_angle_deg * M_PI / 180.0;
    const double output_rate_hz = declare_parameter<double>("output_rate_hz");
    const double status_rate_hz = declare_parameter<double>("status_rate_hz");
    if (params_.cmd_timeout_s <= 0.0 || output_rate_hz <= 0.0 || status_rate_hz <= 0.0) {
      throw std::invalid_argument("cmd_timeout_s and the rates must be > 0");
    }
    if (params_.hazard_timeout_s <= 0.0 || params_.block_distance_m <= 0.0 ||
      half_angle_deg <= 0.0 || half_angle_deg > 180.0)
    {
      throw std::invalid_argument(
              "hazard_timeout_s and block_distance_m must be > 0, block_half_angle_deg 0 to 180");
    }

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, rclcpp::QoS(10));
    status_pub_ = create_publisher<SafetyStatus>(status_topic, rclcpp::QoS(10));
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      input_topic, rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {on_cmd(*msg);});
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {on_estop(msg->data);});
    if (params_.hazard_blocking) {
      hazards_sub_ = create_subscription<HazardArray>(
        hazards_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](HazardArray::ConstSharedPtr msg) {hazards_ = msg; hazards_time_ = steady_.now();});
      pose_sub_ = create_subscription<Odometry>(
        pose_topic, rclcpp::SensorDataQoS(),
        [this](Odometry::ConstSharedPtr msg) {pose_ = msg; pose_time_ = steady_.now();});
    } else {
      RCLCPP_WARN(get_logger(), "hazard blocking is off: the robot can walk onto hazards");
    }

    // Wall timers: the filter must keep stopping the robot even if simulation time stalls.
    output_timer_ = create_wall_timer(
      period(output_rate_hz), [this]() {step();});
    status_timer_ = create_wall_timer(
      period(status_rate_hz), [this]() {publish_status();});
    RCLCPP_INFO(
      get_logger(), "%s -> %s, e-stop on %s, timeout %.2f s",
      input_topic.c_str(), output_topic.c_str(), estop_topic.c_str(), params_.cmd_timeout_s);
  }

private:
  /// Time between two timer calls at this rate.
  static std::chrono::nanoseconds period(double rate_hz)
  {
    return std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / rate_hz));
  }

  /// Store a new joystick command and act on it.
  void on_cmd(const geometry_msgs::msg::Twist & msg)
  {
    input_.cmd.linear_x = msg.linear.x;
    input_.cmd.linear_y = msg.linear.y;
    input_.cmd.linear_z = msg.linear.z;
    input_.cmd.angular_x = msg.angular.x;
    input_.cmd.angular_y = msg.angular.y;
    input_.cmd.angular_z = msg.angular.z;
    input_.has_cmd = true;
    last_cmd_time_ = steady_.now();
    step();  // forward immediately: SYS-PRF-04 latency
  }

  /// Store the e-stop state and act on it.
  void on_estop(bool latched)
  {
    input_.estop_latched = latched;
    step();  // stop immediately: SYS-PRF-05 latency
  }

  /// Put the listed hazards into input_ as seen from the robot.
  void update_hazards()
  {
    input_.has_hazard_data = false;
    input_.hazards.clear();
    if (!hazards_ || !pose_) {
      return;
    }
    if (hazards_->header.frame_id != pose_->header.frame_id) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), steady_, 2000, "hazards are in frame '%s' but the robot position is in '%s'",
        hazards_->header.frame_id.c_str(), pose_->header.frame_id.c_str());
      return;
    }
    const auto & p = pose_->pose.pose.position;
    const auto & q = pose_->pose.pose.orientation;
    const Pose robot{p.x, p.y,
      std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    if (!std::isfinite(robot.x) || !std::isfinite(robot.y) || !std::isfinite(robot.yaw)) {
      return;  // a position source without a fix counts as missing data
    }
    for (const auto & hazard : hazards_->hazards) {
      input_.hazards.push_back(
        seen_from(robot, hazard.id, hazard.position.x, hazard.position.y));
    }
    input_.has_hazard_data = true;
    input_.hazard_data_age_s = (steady_.now() - std::min(hazards_time_, pose_time_)).seconds();
  }

  /// Apply the safety rules once and send the result to the robot.
  void step()
  {
    update_hazards();
    input_.cmd_age_s = input_.has_cmd ? (steady_.now() - last_cmd_time_).seconds() : 0.0;
    const Decision decision = decide(input_, params_);
    input_.armed = decision.armed;

    geometry_msgs::msg::Twist out;
    out.linear.x = decision.velocity.linear_x;
    out.linear.y = decision.velocity.linear_y;
    out.linear.z = decision.velocity.linear_z;
    out.angular.x = decision.velocity.angular_x;
    out.angular.y = decision.velocity.angular_y;
    out.angular.z = decision.velocity.angular_z;
    cmd_pub_->publish(out);

    if (!have_state_ || decision.state != state_) {
      state_ = decision.state;
      have_state_ = true;
      publish_status();
    }
  }

  /// Tell the operator the state and the nearest hazard. No distance while the data is stale.
  void publish_status()
  {
    SafetyStatus status;
    status.header.stamp = now();
    status.state = static_cast<std::uint8_t>(state_);
    if (const auto hazard = nearest(input_.hazards); hazard && state_ != State::kStale) {
      status.has_nearest_hazard = true;
      status.nearest_hazard_id = hazard->id;
      status.nearest_hazard_distance = static_cast<float>(hazard->distance());
    }
    status_pub_->publish(status);
  }

  // Ages are measured on this clock: it never stalls or jumps, unlike simulation time.
  rclcpp::Clock steady_;
  Params params_;
  Input input_;
  // The newest inputs and when they arrived.
  rclcpp::Time last_cmd_time_{0, 0, RCL_STEADY_TIME};
  HazardArray::ConstSharedPtr hazards_;
  rclcpp::Time hazards_time_{0, 0, RCL_STEADY_TIME};
  Odometry::ConstSharedPtr pose_;
  rclcpp::Time pose_time_{0, 0, RCL_STEADY_TIME};
  // The last published state, to publish changes at once.
  State state_{State::kClear};
  bool have_state_{false};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<SafetyStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<HazardArray>::SharedPtr hazards_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr pose_sub_;
  rclcpp::TimerBase::SharedPtr output_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace hrq_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hrq_safety::SafetyFilterNode>());
  rclcpp::shutdown();
  return 0;
}
