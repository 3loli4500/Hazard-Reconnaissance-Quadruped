#include "hrq_operator/operator_state.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"

namespace hrq_operator
{

namespace
{

/// The banner state as the page knows it.
const char * word(Safety safety)
{
  switch (safety) {
    case Safety::kClear: return "clear";
    case Safety::kBlocked: return "blocked";
    case Safety::kEstop: return "estop";
    case Safety::kNoData: return "no_data";
    case Safety::kLost: break;
  }
  return "lost";
}

}  // namespace

std::string direction(double bearing)
{
  static const std::array<const char *, 8> kNames{
    "ahead", "front left", "left", "behind left", "behind", "behind right", "right",
    "front right"};
  const auto sector = std::lround(bearing / (M_PI / 4.0));
  return kNames[static_cast<std::size_t>(((sector % 8) + 8) % 8)];
}

std::string to_json(const Snapshot & snapshot)
{
  nlohmann::json out;
  out["safety"] = word(snapshot.safety);
  out["hazard_protection"] = snapshot.hazard_blocking;
  out["nearest_m"] = nullptr;
  if (snapshot.nearest_m) {
    out["nearest_m"] = *snapshot.nearest_m;
  }
  out["driving"] = snapshot.driving;
  out["video_live"] = snapshot.video_live;
  out["estop_hint"] = snapshot.estop_hint;
  out["poll_period_s"] = snapshot.poll_period_s;
  out["link_timeout_s"] = snapshot.link_timeout_s;

  std::vector<ListedHazard> hazards = snapshot.hazards;
  std::sort(
    hazards.begin(), hazards.end(),
    [](const ListedHazard & a, const ListedHazard & b) {return a.id > b.id;});
  out["hazards"] = nlohmann::json::array();
  for (const auto & hazard : hazards) {
    nlohmann::json item;
    // IDs start again after a restart; with the time first seen, a new #1 is a new alert.
    item["key"] = std::to_string(hazard.id) + "-" + std::to_string(hazard.first_seen_ns);
    item["id"] = hazard.id;
    item["name"] = hazard.name;
    item["distance_m"] = nullptr;
    item["direction"] = nullptr;
    if (snapshot.robot) {
      const double dx = hazard.x - snapshot.robot->x;
      const double dy = hazard.y - snapshot.robot->y;
      item["distance_m"] = std::hypot(dx, dy);
      item["direction"] = direction(std::atan2(dy, dx) - snapshot.robot->yaw);
    }
    out["hazards"].push_back(item);
  }
  // Replace invalid UTF-8 instead of throwing: names come from the detector model.
  return out.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

}  // namespace hrq_operator
