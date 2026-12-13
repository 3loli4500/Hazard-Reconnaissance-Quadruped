#include "hrq_safety/filter_logic.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace hrq_safety
{

bool Velocity::is_neutral(double epsilon) const
{
  return std::abs(linear_x) <= epsilon && std::abs(linear_y) <= epsilon &&
         std::abs(linear_z) <= epsilon && std::abs(angular_x) <= epsilon &&
         std::abs(angular_y) <= epsilon && std::abs(angular_z) <= epsilon;
}

double Hazard::distance() const {return std::hypot(x, y);}

Hazard seen_from(const Pose & robot, std::uint32_t id, double x, double y)
{
  const double dx = x - robot.x;
  const double dy = y - robot.y;
  const double c = std::cos(robot.yaw);
  const double s = std::sin(robot.yaw);
  return Hazard{id, c * dx + s * dy, -s * dx + c * dy};
}

std::optional<Hazard> nearest(const std::vector<Hazard> & hazards)
{
  const auto closest = std::min_element(
    hazards.begin(), hazards.end(),
    [](const Hazard & a, const Hazard & b) {return a.distance() < b.distance();});
  return closest == hazards.end() ? std::nullopt : std::optional<Hazard>(*closest);
}

namespace
{

/// True when the command walks towards a hazard that is close enough to block for.
bool leads_to(const Velocity & cmd, const Hazard & hazard, const Params & params)
{
  if ((cmd.linear_x == 0.0 && cmd.linear_y == 0.0) ||
    hazard.distance() > params.block_distance_m)
  {
    return false;
  }
  // Angle between the direction of travel and the direction of the hazard, 0 to pi.
  const double cross = cmd.linear_x * hazard.y - cmd.linear_y * hazard.x;
  const double dot = cmd.linear_x * hazard.x + cmd.linear_y * hazard.y;
  return std::abs(std::atan2(cross, dot)) <= params.block_half_angle_rad;
}

/// The same command without its walking part.
Velocity turning_only(const Velocity & cmd)
{
  Velocity out = cmd;
  out.linear_x = out.linear_y = out.linear_z = 0.0;
  return out;
}

}  // namespace

Decision decide(const Input & input, const Params & params)
{
  const bool stale = params.hazard_blocking &&
    (!input.has_hazard_data || input.hazard_data_age_s > params.hazard_timeout_s);
  const State idle = stale ? State::kStale : State::kClear;
  if (input.estop_latched) {
    return Decision{Velocity{}, State::kEstop, false};
  }
  if (!input.has_cmd || input.cmd_age_s > params.cmd_timeout_s) {
    return Decision{Velocity{}, idle, true};
  }
  if (!input.armed) {
    const bool released = input.cmd.is_neutral(params.neutral_epsilon);
    return Decision{Velocity{}, idle, released};
  }
  if (stale) {
    return Decision{turning_only(input.cmd), State::kStale, true};
  }
  if (params.hazard_blocking) {
    for (const auto & hazard : input.hazards) {
      if (leads_to(input.cmd, hazard, params)) {
        return Decision{turning_only(input.cmd), State::kBlocked, true};
      }
    }
  }
  return Decision{input.cmd, State::kClear, true};
}

}  // namespace hrq_safety
