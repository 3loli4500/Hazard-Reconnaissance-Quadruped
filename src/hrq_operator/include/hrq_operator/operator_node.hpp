#ifndef HRQ_OPERATOR__OPERATOR_NODE_HPP_
#define HRQ_OPERATOR__OPERATOR_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "hrq_interfaces/msg/hazard_array.hpp"
#include "hrq_interfaces/msg/safety_status.hpp"
#include "hrq_operator/operator_state.hpp"
#include "hrq_operator/web_server.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace hrq_operator
{

/// Serves the operator screen: the page, the system state and the video (SYS-OPV-01 to SYS-OPV-05).
/// It only listens: it has no publishers, and the web server only answers read requests.
class OperatorNode : public rclcpp::Node
{
public:
  explicit OperatorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Port the page is served on.
  std::uint16_t port() const {return server_->port();}

private:
  using Clock = std::chrono::steady_clock;
  using HazardArray = hrq_interfaces::msg::HazardArray;
  using Image = sensor_msgs::msg::Image;
  using Odometry = nav_msgs::msg::Odometry;
  using SafetyStatus = hrq_interfaces::msg::SafetyStatus;

  /// The newest message of a topic and when it arrived (wall clock: simulation time can stall).
  template<typename Message>
  struct Latest
  {
    typename Message::ConstSharedPtr msg;
    Clock::time_point time;

    void set(const typename Message::ConstSharedPtr & newest)
    {
      msg = newest;
      time = Clock::now();
    }
    bool fresh(double limit_s) const
    {
      return msg && std::chrono::duration<double>(Clock::now() - time).count() <= limit_s;
    }
  };

  /// Read the page's files once, at the start.
  void load_page();
  /// Make this the picture the screen gets next.
  void show(const Image::ConstSharedPtr & image);
  /// Watch the plain camera while the pictures with hazard boxes are missing.
  void check_video();

  // The rest is called from the web server's thread.
  /// Answer one request of the page.
  Reply on_request(const std::string & target);
  /// The newest picture as JPEG, or "204 no content" when `shown` is still the newest.
  Reply frame_reply(const std::string & shown);
  /// Everything the screen shows right now.
  Snapshot snapshot() const;
  /// The operator's word for a detector class.
  std::string label(const std::string & class_name) const;

  Snapshot fixed_;  // the parts that come from parameters
  std::map<std::string, std::string> labels_;
  double video_timeout_s_;
  double drive_timeout_s_;
  double fallback_after_s_;
  std::string fallback_topic_;
  int jpeg_quality_;
  std::map<std::string, Reply> pages_;  // path -> file

  mutable std::mutex mutex_;  // guards the members up to the subscriptions
  Latest<Image> image_;
  std::uint64_t frame_{0};  // number of the newest picture
  Latest<SafetyStatus> status_;
  Latest<HazardArray> hazards_;
  Latest<Odometry> pose_;
  std::optional<Clock::time_point> last_drive_;  // last command from the held enable button

  Clock::time_point last_boxes_{Clock::now()};  // when the last picture with hazard boxes came
  Reply encoded_;  // the last picture as JPEG, so several screens cost one encoding
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  rclcpp::Subscription<Image>::SharedPtr fallback_sub_;  // only while it is needed
  rclcpp::TimerBase::SharedPtr video_timer_;
  rclcpp::Subscription<SafetyStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<HazardArray>::SharedPtr hazards_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr drive_sub_;
  std::unique_ptr<WebServer> server_;  // last: stops before anything it reads is gone
};

}  // namespace hrq_operator

#endif  // HRQ_OPERATOR__OPERATOR_NODE_HPP_
