// From a detection box to a list of hazard positions. No ROS dependency.

#ifndef HRQ_MAPPING__HAZARD_LIST_HPP_
#define HRQ_MAPPING__HAZARD_LIST_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace hrq_mapping
{

/// A position in metres.
struct Point
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// Detection box in pixels: centre and size.
struct Box
{
  double cx{0.0};
  double cy{0.0};
  double w{0.0};
  double h{0.0};
};

/// Pinhole camera parameters in pixels.
struct Intrinsics
{
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
};

/// A depth image owned by someone else: 32-bit floats in metres along the viewing axis.
struct DepthImage
{
  const std::uint8_t * data{nullptr};
  std::size_t width{0};
  std::size_t height{0};
  std::size_t step{0};  ///< bytes per row
};

/// Median depth in the middle of the box (`centre_fraction` of its width and height). Pixels
/// without a valid depth are skipped; nothing is returned when no pixel is left.
std::optional<double> box_depth(const DepthImage & image, const Box & box, double centre_fraction);

/// The point seen at the centre of the box, in the camera's optical frame (z forward, x right).
Point back_project(const Intrinsics & camera, const Box & box, double depth);

/// Straight-line distance in metres.
double distance(const Point & a, const Point & b);

/// One spot on the list.
struct Hazard
{
  std::uint32_t id{0};  ///< 1, 2, 3, ... in the order the hazards were confirmed
  std::string class_name;       ///< class and score of the best-scoring sighting
  double score{0.0};
  Point position;               ///< average over all sightings
  std::uint32_t sightings{0};
  std::int64_t first_seen_ns{0};
  std::int64_t last_seen_ns{0};
};

/// Remembers where hazards were seen (SYS-MAP-02, SYS-MAP-03). Sightings within `merge_radius_m`
/// of a known spot count as the same hazard, whatever their class. A spot is confirmed after
/// `confirm_count` sightings and then stays on the list.
class HazardList
{
public:
  /// Throws std::invalid_argument unless merge_radius_m > 0 and confirm_count >= 1.
  HazardList(double merge_radius_m, std::uint32_t confirm_count);

  /// Add one sighting. Returns true when it confirms a new hazard.
  bool add(
    const Point & position, const std::string & class_name, double score, std::int64_t stamp_ns);

  /// Confirmed hazards, oldest first.
  const std::vector<Hazard> & confirmed() const {return confirmed_;}

private:
  double merge_radius_m_;
  std::uint32_t confirm_count_;
  std::vector<Hazard> confirmed_;
  std::vector<Hazard> candidates_;  // seen, but not often enough yet
};

}  // namespace hrq_mapping

#endif  // HRQ_MAPPING__HAZARD_LIST_HPP_
