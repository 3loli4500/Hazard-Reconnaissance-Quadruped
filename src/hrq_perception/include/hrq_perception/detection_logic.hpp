// From raw network output to detections in image pixels. No ROS dependency.

#ifndef HRQ_PERCEPTION__DETECTION_LOGIC_HPP_
#define HRQ_PERCEPTION__DETECTION_LOGIC_HPP_

#include <cstddef>
#include <string>
#include <vector>

namespace hrq_perception
{

/// Axis-aligned box: centre and size in pixels.
struct Box
{
  double cx{0.0};
  double cy{0.0};
  double w{0.0};
  double h{0.0};
};

/// One detected object in image pixels.
struct Detection
{
  std::string class_name;
  double score{0.0};
  Box box;
};

/// One candidate of the network, in network-input pixels.
struct Candidate
{
  std::size_t class_index{0};
  double score{0.0};
  Box box;
};

/// How an image is scaled and padded (centred, aspect ratio kept) into the network input.
struct Letterbox
{
  double scale{1.0};  ///< network pixels per image pixel
  int width{0};       ///< scaled image size, before padding
  int height{0};
  int pad_left{0};
  int pad_top{0};
};

/// Fit an image into the network input. Throws std::invalid_argument on sizes <= 0.
Letterbox fit_letterbox(int image_width, int image_height, int net_width, int net_height);

/// Map a network-input box back to image pixels, clipped to the image.
Box to_image(const Box & box, const Letterbox & fit, int image_width, int image_height);

/// Decode a YOLO output tensor laid out as [4 + classes][anchors]: cx, cy, w, h, class scores.
/// Each anchor gives its best class, if the score is at least conf_threshold.
std::vector<Candidate> decode_yolo(
  const float * data, std::size_t channels, std::size_t anchors, double conf_threshold);

/// Intersection over union of two boxes (0 when they do not overlap).
double iou(const Box & a, const Box & b);

/// Keep the best-scoring box of each group of same-class boxes overlapping by more than
/// iou_threshold. The result is sorted by score, highest first.
std::vector<Candidate> suppress_overlaps(std::vector<Candidate> candidates, double iou_threshold);

/// Keep detections with at least conf_threshold and, unless classes is empty, a listed class.
std::vector<Detection> select_detections(
  const std::vector<Detection> & detections, double conf_threshold,
  const std::vector<std::string> & classes);

/// Parse the class names a YOLO export stores in the model: {0: 'person', 1: "cat's eye"}.
/// Throws std::invalid_argument if the text is malformed or the numbers are not 0, 1, 2, ...
std::vector<std::string> parse_class_names(const std::string & text);

/// Where a model file is: a full path stays as it is, "~/" is the home folder, and anything else
/// is a file in models_dir (the models that come with the package).
std::string resolve_model_path(
  const std::string & path, const std::string & home, const std::string & models_dir);

/// True if the first bytes of a file are a Git LFS pointer: the real file was never fetched.
bool is_lfs_pointer(const std::string & first_bytes);

/// Lets events through at no more than a given average rate.
class RateLimiter
{
public:
  /// max_rate_hz 0 = no limit. Throws std::invalid_argument when negative.
  explicit RateLimiter(double max_rate_hz);

  /// True if an event at time now_s (monotonic, seconds) may pass.
  bool allow(double now_s);

private:
  double period_s_;
  double next_s_{0.0};
  bool started_{false};
};

}  // namespace hrq_perception

#endif  // HRQ_PERCEPTION__DETECTION_LOGIC_HPP_
