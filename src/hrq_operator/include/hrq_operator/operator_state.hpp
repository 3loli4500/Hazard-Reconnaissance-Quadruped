// What the operator screen shows, as plain data and as JSON. No ROS dependency.

#ifndef HRQ_OPERATOR__OPERATOR_STATE_HPP_
#define HRQ_OPERATOR__OPERATOR_STATE_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace hrq_operator
{

/// The robot on the ground plane; yaw in rad, counter-clockwise.
struct Pose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// What the banner says. kNoData: the safety filter blocks walking because hazard data is missing.
/// kLost: nothing heard from the safety filter.
enum class Safety {kClear, kBlocked, kEstop, kNoData, kLost};

/// One entry of the alert list.
struct ListedHazard
{
  std::uint32_t id{0};
  std::int64_t first_seen_ns{0};
  std::string name;  // as the operator reads it
  double x{0.0};
  double y{0.0};
};

/// Everything the screen shows at one moment.
struct Snapshot
{
  Safety safety{Safety::kLost};
  bool hazard_blocking{true};            // false: started without detector or hazard list
  std::optional<double> nearest_m;       // distance of the nearest hazard, from the safety filter
  bool driving{false};                   // enable button held
  bool video_live{false};
  std::optional<Pose> robot;             // empty when the position is missing or old
  std::vector<ListedHazard> hazards;
  std::string estop_hint;
  double poll_period_s{0.2};
  double link_timeout_s{2.0};
};

/// "ahead", "front left", "left" ... for an angle from the robot's nose, counter-clockwise (rad).
std::string direction(double bearing);

/// The text the page reads. Hazards newest first; no ROS names.
std::string to_json(const Snapshot & snapshot);

}  // namespace hrq_operator

#endif  // HRQ_OPERATOR__OPERATOR_STATE_HPP_
