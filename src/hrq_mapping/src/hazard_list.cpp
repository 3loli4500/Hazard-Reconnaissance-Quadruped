#include "hrq_mapping/hazard_list.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace hrq_mapping
{

namespace
{

/// The closest hazard at most `radius` away, or null.
Hazard * nearest_within(std::vector<Hazard> & hazards, const Point & position, double radius)
{
  Hazard * best = nullptr;
  double best_distance = radius;
  for (auto & hazard : hazards) {
    const double d = distance(hazard.position, position);
    if (d <= best_distance) {
      best = &hazard;
      best_distance = d;
    }
  }
  return best;
}

/// Add a sighting: the position becomes the average of all, the class that of the best score.
void merge(
  Hazard & hazard, const Point & position, const std::string & class_name, double score,
  std::int64_t stamp_ns)
{
  ++hazard.sightings;
  const double weight = 1.0 / static_cast<double>(hazard.sightings);
  hazard.position.x += weight * (position.x - hazard.position.x);
  hazard.position.y += weight * (position.y - hazard.position.y);
  hazard.position.z += weight * (position.z - hazard.position.z);
  if (score > hazard.score) {
    hazard.score = score;
    hazard.class_name = class_name;
  }
  hazard.last_seen_ns = stamp_ns;
}

}  // namespace

std::optional<double> box_depth(const DepthImage & image, const Box & box, double centre_fraction)
{
  // First and one-past-last pixel of the middle part, at least one pixel, cut off at the
  // image border (empty when the box lies outside the image).
  const auto range = [centre_fraction](double centre, double size, std::size_t limit) {
      const double half = 0.5 * size * centre_fraction;
      const double last = static_cast<double>(limit);
      const double first = std::floor(centre - half);
      const double begin = std::clamp(first, 0.0, last);
      const double end = std::clamp(std::max(std::ceil(centre + half), first + 1.0), 0.0, last);
      return std::pair<std::size_t, std::size_t>(
        static_cast<std::size_t>(begin), static_cast<std::size_t>(end));
    };
  const auto [u_begin, u_end] = range(box.cx, box.w, image.width);
  const auto [v_begin, v_end] = range(box.cy, box.h, image.height);

  std::vector<float> depths;
  for (std::size_t v = v_begin; v < v_end; ++v) {
    for (std::size_t u = u_begin; u < u_end; ++u) {
      float depth;
      std::memcpy(&depth, image.data + v * image.step + u * sizeof(float), sizeof(float));
      if (std::isfinite(depth) && depth > 0.0F) {
        depths.push_back(depth);
      }
    }
  }
  if (depths.empty()) {
    return std::nullopt;
  }
  const auto middle = depths.begin() + static_cast<std::ptrdiff_t>(depths.size() / 2);
  std::nth_element(depths.begin(), middle, depths.end());
  return static_cast<double>(*middle);
}

Point back_project(const Intrinsics & camera, const Box & box, double depth)
{
  return Point{
    (box.cx - camera.cx) * depth / camera.fx, (box.cy - camera.cy) * depth / camera.fy, depth};
}

double distance(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

HazardList::HazardList(double merge_radius_m, std::uint32_t confirm_count)
: merge_radius_m_(merge_radius_m), confirm_count_(confirm_count)
{
  if (merge_radius_m <= 0.0 || confirm_count < 1) {
    throw std::invalid_argument("merge_radius_m must be > 0 and confirm_count >= 1");
  }
}

bool HazardList::add(
  const Point & position, const std::string & class_name, double score, std::int64_t stamp_ns)
{
  if (Hazard * known = nearest_within(confirmed_, position, merge_radius_m_)) {
    merge(*known, position, class_name, score, stamp_ns);
    return false;
  }
  // Not on the list yet: count it as a candidate until it was seen often enough.
  Hazard * candidate = nearest_within(candidates_, position, merge_radius_m_);
  if (candidate == nullptr) {
    Hazard fresh;
    fresh.first_seen_ns = stamp_ns;
    candidates_.push_back(fresh);
    candidate = &candidates_.back();
  }
  merge(*candidate, position, class_name, score, stamp_ns);
  if (candidate->sightings < confirm_count_) {
    return false;
  }
  candidate->id = static_cast<std::uint32_t>(confirmed_.size()) + 1;
  confirmed_.push_back(*candidate);
  candidates_.erase(candidates_.begin() + (candidate - candidates_.data()));
  return true;
}

}  // namespace hrq_mapping
