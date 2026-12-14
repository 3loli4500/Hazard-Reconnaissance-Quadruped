#ifndef HRQ_PERCEPTION__DETECTOR_BACKEND_HPP_
#define HRQ_PERCEPTION__DETECTOR_BACKEND_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "hrq_perception/detection_logic.hpp"
#include "opencv2/core.hpp"

namespace hrq_perception
{

/// What every backend gets from the node's parameters.
struct BackendConfig
{
  std::string model_path;
  std::string device;          ///< auto (GPU if it works, else CPU), cuda or cpu
  double conf_threshold{0.0};  ///< drop candidates below this score
  double iou_threshold{0.0};   ///< same-class boxes overlapping more than this are one object
  int cpu_threads{0};          ///< threads for CPU inference (0 = backend default)
};

/// A detection model behind a common interface (SYS-DET-03, SYS-MOD-06).
///
/// To add a backend: derive from this class, put HRQ_REGISTER_BACKEND(name, Class) in its source
/// file and add the file to detector_backends in CMakeLists.txt. The node does not change.
class DetectorBackend
{
public:
  virtual ~DetectorBackend() = default;

  /// Load the model. Throws std::runtime_error (or a subclass) with the reason on failure.
  virtual void load(const BackendConfig & config) = 0;

  /// Detect objects in a BGR image. Boxes are in pixels of that image.
  virtual std::vector<Detection> infer(const cv::Mat & bgr) = 0;

  /// What was loaded and on which device, for the log.
  virtual std::string description() const = 0;

  /// Why it runs worse than asked for (for example no GPU), or empty. Logged as a warning.
  virtual std::string warning() const {return "";}
};

using BackendFactory = std::function<std::unique_ptr<DetectorBackend>()>;

/// Register a backend under a name. Returns true (so it can initialise a static).
bool register_backend(const std::string & name, BackendFactory factory);

/// Create a backend by name. Throws std::invalid_argument listing the known names.
std::unique_ptr<DetectorBackend> create_backend(const std::string & name);

}  // namespace hrq_perception

/// Registers a backend class under a name when the program starts.
#define HRQ_REGISTER_BACKEND(name, Class) \
  static const bool registered_ ## Class = ::hrq_perception::register_backend( \
    name, []() {return std::make_unique<Class>();})

#endif  // HRQ_PERCEPTION__DETECTOR_BACKEND_HPP_
