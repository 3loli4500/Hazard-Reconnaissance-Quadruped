// E-stop node (SYS-TEL-03): reads the joystick and publishes a latched emergency stop.
// Robot-agnostic: topics and button indices come from parameters (config/<controller>.yaml).

#include <algorithm>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>

#include "hrq_teleop/estop_latch.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"

namespace hrq_teleop
{

/// Turns the e-stop and reset buttons into the latched /hrq/estop state. Publishes on start and on
/// every change; the safety filter does the actual stopping.
class EstopNode : public rclcpp::Node
{
public:
  EstopNode()
  : rclcpp::Node("estop_node")
  {
    // No defaults in code: values come from the controller config (SYS-MOD-08).
    const auto joy_topic = declare_parameter<std::string>("joy_topic");
    const auto estop_topic = declare_parameter<std::string>("estop_topic");
    estop_button_ = declare_parameter<int>("estop_button");
    reset_button_ = declare_parameter<int>("reset_button");
    if (estop_button_ < 0 || reset_button_ < 0 || estop_button_ == reset_button_) {
      throw std::invalid_argument("estop_button and reset_button must be different, >= 0");
    }

    // Reliable + transient_local: late joiners get the current state.
    pub_ = create_publisher<std_msgs::msg::Bool>(
      estop_topic, rclcpp::QoS(1).reliable().transient_local());
    sub_ = create_subscription<sensor_msgs::msg::Joy>(
      joy_topic, rclcpp::QoS(10),
      [this](sensor_msgs::msg::Joy::ConstSharedPtr msg) {on_joy(*msg);});
    publish();
    RCLCPP_INFO(
      get_logger(), "e-stop button %d, reset button %d, publishing on %s",
      estop_button_, reset_button_, estop_topic.c_str());
  }

private:
  /// Read both buttons from a joystick message and update the latch.
  void on_joy(const sensor_msgs::msg::Joy & msg)
  {
    const auto needed = static_cast<std::size_t>(std::max(estop_button_, reset_button_));
    if (msg.buttons.size() <= needed) {
      // Cannot see the e-stop button: latch, because a stop that can't be read is unsafe.
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "joystick reports %zu buttons, e-stop/reset need index %zu: latching e-stop",
        msg.buttons.size(), needed);
      set(latch_.update(true, false));
      return;
    }
    const bool estop = msg.buttons[static_cast<std::size_t>(estop_button_)] != 0;
    const bool reset = msg.buttons[static_cast<std::size_t>(reset_button_)] != 0;
    set(latch_.update(estop, reset));
  }

  /// Log and publish the latch state when it changed.
  void set(bool latched)
  {
    if (latched != published_) {
      RCLCPP_WARN(get_logger(), latched ? "E-STOP LATCHED" : "e-stop reset");
      publish();
    }
  }

  /// Publish the current latch state.
  void publish()
  {
    std_msgs::msg::Bool out;
    out.data = latch_.latched();
    published_ = out.data;
    pub_->publish(out);
  }

  EstopLatch latch_;
  // The last state sent out.
  bool published_{false};
  int estop_button_{0};
  int reset_button_{0};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_;
};

}  // namespace hrq_teleop

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hrq_teleop::EstopNode>());
  rclcpp::shutdown();
  return 0;
}
