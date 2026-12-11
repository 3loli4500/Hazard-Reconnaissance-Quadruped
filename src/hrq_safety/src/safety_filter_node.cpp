// Safety filter (M1 version): teleop command -> robot command, with e-stop and command timeout.
// Robot-agnostic: every topic and number comes from parameters (config/safety.yaml).
// M4 adds hazard blocking (BLOCKED, STALE) to filter_logic without changing this structure.

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "hrq_interfaces/msg/safety_status.hpp"
#include "hrq_safety/filter_logic.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace hrq_safety
{

using SafetyStatus = hrq_interfaces::msg::SafetyStatus;
static_assert(SafetyStatus::CLEAR == static_cast<std::uint8_t>(State::kClear), "state mismatch");
static_assert(SafetyStatus::BLOCKED == static_cast<std::uint8_t>(State::kBlocked),
    "state mismatch");
static_assert(SafetyStatus::ESTOP == static_cast<std::uint8_t>(State::kEstop), "state mismatch");
static_assert(SafetyStatus::STALE == static_cast<std::uint8_t>(State::kStale), "state mismatch");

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
    params_.cmd_timeout_s = declare_parameter<double>("cmd_timeout_s");
    params_.neutral_epsilon = declare_parameter<double>("neutral_epsilon");
    const double output_rate_hz = declare_parameter<double>("output_rate_hz");
    const double status_rate_hz = declare_parameter<double>("status_rate_hz");
    if (params_.cmd_timeout_s <= 0.0 || output_rate_hz <= 0.0 || status_rate_hz <= 0.0) {
      throw std::invalid_argument("cmd_timeout_s and the rates must be > 0");
    }

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, rclcpp::QoS(10));
    status_pub_ = create_publisher<SafetyStatus>(status_topic, rclcpp::QoS(10));
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      input_topic, rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {on_cmd(*msg);});
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {on_estop(msg->data);});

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
  static std::chrono::nanoseconds period(double rate_hz)
  {
    return std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / rate_hz));
  }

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

  void on_estop(bool latched)
  {
    input_.estop_latched = latched;
    step();  // stop immediately: SYS-PRF-05 latency
  }

  void step()
  {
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

  void publish_status()
  {
    SafetyStatus status;
    status.header.stamp = now();
    status.state = static_cast<std::uint8_t>(state_);
    status.has_nearest_hazard = false;  // hazards arrive in M4
    status_pub_->publish(status);
  }

  rclcpp::Clock steady_;
  Params params_;
  Input input_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_STEADY_TIME};
  State state_{State::kClear};
  bool have_state_{false};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<SafetyStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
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
