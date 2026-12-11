#ifndef HRQ_SAFETY__FILTER_LOGIC_HPP_
#define HRQ_SAFETY__FILTER_LOGIC_HPP_

#include <cstdint>

namespace hrq_safety
{

/// Planar body velocity plus the remaining twist components. No ROS dependency.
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

struct Params
{
  double cmd_timeout_s{0.0};    ///< no command for longer than this -> stop
  double neutral_epsilon{0.0};  ///< command magnitude treated as "stick released"
};

struct Input
{
  Velocity cmd;                 ///< latest teleop command
  bool has_cmd{false};          ///< false until the first command arrives
  double cmd_age_s{0.0};        ///< time since the latest command
  bool estop_latched{false};
  bool armed{false};            ///< from the previous decision
};

struct Decision
{
  Velocity velocity;            ///< what to send to the robot
  State state{State::kClear};
  bool armed{false};            ///< feed back into the next Input
};

/// Decide the velocity to send (SYS-TEL-02, SYS-TEL-03). Rules, in priority order:
///   1. e-stop latched: zero, ESTOP, disarm.
///   2. no command yet, or older than cmd_timeout_s: zero, CLEAR, arm.
///   3. not armed (just after an e-stop reset): zero until a neutral command arrives, then arm.
///   4. otherwise pass the command through.
/// The age boundary is inclusive: a command exactly cmd_timeout_s old still passes.
Decision decide(const Input & input, const Params & params);

}  // namespace hrq_safety

#endif  // HRQ_SAFETY__FILTER_LOGIC_HPP_
