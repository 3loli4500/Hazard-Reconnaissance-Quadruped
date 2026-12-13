// The safety rules: which velocity may reach the robot. No ROS dependency.

#ifndef HRQ_SAFETY__FILTER_LOGIC_HPP_
#define HRQ_SAFETY__FILTER_LOGIC_HPP_

#include <cstdint>
#include <optional>
#include <vector>

namespace hrq_safety
{

/// A velocity command in the robot's own frame: m/s and rad/s.
struct Velocity
{
  double linear_x{0.0};
  double linear_y{0.0};
  double linear_z{0.0};
  double angular_x{0.0};
  double angular_y{0.0};
  double angular_z{0.0};

  /// True when every component is within +/- epsilon of zero.
  bool is_neutral(double epsilon) const;
};

/// Safety state. Values match hrq_interfaces/msg/SafetyStatus constants
/// (checked with static_assert in the node).
enum class State : std::uint8_t
{
  kClear = 0,
  kBlocked = 1,
  kEstop = 2,
  kStale = 3,
};

/// A hazard as seen from the robot: metres ahead (x) and to the left (y) of its centre.
struct Hazard
{
  std::uint32_t id{0};
  double x{0.0};
  double y{0.0};

  /// Metres from the centre of the robot, on the ground plane.
  double distance() const;
};

/// Robot position and heading in the frame of the hazard list.
struct Pose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// Position of a listed hazard as seen from the robot.
Hazard seen_from(const Pose & robot, std::uint32_t id, double x, double y);

/// The closest hazard, or nothing when the list is empty.
std::optional<Hazard> nearest(const std::vector<Hazard> & hazards);

/// The tunable limits, from config/safety.yaml.
struct Params
{
  double cmd_timeout_s{0.0};    ///< no command for longer than this -> stop
  double neutral_epsilon{0.0};  ///< command magnitude treated as "stick released"
  bool hazard_blocking{true};       ///< false: ignore hazards (no detector or hazard list running)
  double hazard_timeout_s{0.0};     ///< hazard list or robot position older than this -> STALE
  double block_distance_m{0.0};     ///< block towards hazards at most this far away...
  double block_half_angle_rad{0.0};  ///< ...and at most this far off the direction of travel
};

/// Everything the rules look at for one decision.
struct Input
{
  Velocity cmd;                 ///< latest teleop command
  bool has_cmd{false};          ///< false until the first command arrives
  double cmd_age_s{0.0};        ///< time since the latest command
  bool estop_latched{false};
  bool armed{false};            ///< from the previous decision
  bool has_hazard_data{false};  ///< false until a hazard list and a robot position arrived
  double hazard_data_age_s{0.0};  ///< age of the older of the two
  std::vector<Hazard> hazards;  ///< listed hazards as seen from the robot
};

/// The outcome of the rules.
struct Decision
{
  Velocity velocity;            ///< what to send to the robot
  State state{State::kClear};
  bool armed{false};            ///< feed back into the next Input
};

/// Decide the velocity to send (SYS-TEL-02, SYS-TEL-03, SYS-SAF-01 to SYS-SAF-03). Rules, in
/// priority order:
///   1. e-stop latched: zero, ESTOP, disarm.
///   2. no command yet, or older than cmd_timeout_s: zero, arm.
///   3. not armed (just after an e-stop reset): zero until a neutral command arrives, then arm.
///   4. hazard data missing or older than hazard_timeout_s: no walking, turning passes.
///   5. a hazard close in the direction of travel, whichever way: no walking, turning passes.
///   6. otherwise pass the command through.
/// The state is STALE whenever hazard data is missing, BLOCKED only while rule 5 applies.
/// Boundaries are inclusive: a command exactly cmd_timeout_s old still passes, and a hazard exactly
/// block_distance_m away still blocks.
Decision decide(const Input & input, const Params & params);

}  // namespace hrq_safety

#endif  // HRQ_SAFETY__FILTER_LOGIC_HPP_
