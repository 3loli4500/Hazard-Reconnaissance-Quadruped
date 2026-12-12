#include <exception>
#include <memory>

#include "hrq_perception/detector_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<hrq_perception::DetectorNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("detector"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
