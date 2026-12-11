#ifndef HRQ_TELEOP__ESTOP_LATCH_HPP_
#define HRQ_TELEOP__ESTOP_LATCH_HPP_

namespace hrq_teleop
{

/// Latched emergency stop (SYS-TEL-03). No ROS dependency.
///
/// Pressing the e-stop button latches the stop. Only the reset button clears it, and only
/// while the e-stop button is not pressed (the e-stop wins). Starts unlatched.
class EstopLatch
{
public:
  /// Feed the current button states; returns whether the stop is latched afterwards.
  bool update(bool estop_pressed, bool reset_pressed);

  /// Whether the stop is latched.
  bool latched() const;

private:
  bool latched_{false};
};

}  // namespace hrq_teleop

#endif  // HRQ_TELEOP__ESTOP_LATCH_HPP_
