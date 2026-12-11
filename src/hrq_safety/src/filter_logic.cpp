#include "hrq_safety/filter_logic.hpp"

#include <cmath>

namespace hrq_safety
{

bool Velocity::is_neutral(double epsilon) const
{
  return std::abs(linear_x) <= epsilon && std::abs(linear_y) <= epsilon &&
         std::abs(linear_z) <= epsilon && std::abs(angular_x) <= epsilon &&
         std::abs(angular_y) <= epsilon && std::abs(angular_z) <= epsilon;
}

Decision decide(const Input & input, const Params & params)
{
  if (input.estop_latched) {
    return Decision{Velocity{}, State::kEstop, false};
  }
  if (!input.has_cmd || input.cmd_age_s > params.cmd_timeout_s) {
    return Decision{Velocity{}, State::kClear, true};
  }
  if (!input.armed) {
    const bool released = input.cmd.is_neutral(params.neutral_epsilon);
    return Decision{Velocity{}, State::kClear, released};
  }
  return Decision{input.cmd, State::kClear, true};
}

}  // namespace hrq_safety
