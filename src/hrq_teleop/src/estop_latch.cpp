#include "hrq_teleop/estop_latch.hpp"

namespace hrq_teleop
{

bool EstopLatch::update(bool estop_pressed, bool reset_pressed)
{
  if (estop_pressed) {
    latched_ = true;
  } else if (reset_pressed) {
    latched_ = false;
  }
  return latched_;
}

bool EstopLatch::latched() const
{
  return latched_;
}

}  // namespace hrq_teleop
