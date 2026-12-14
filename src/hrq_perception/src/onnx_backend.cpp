// ONNX Runtime backend for YOLO models exported by Ultralytics (D-037).
// The model file itself gives the input size and the class names.

#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "hrq_perception/detection_logic.hpp"
#include "hrq_perception/detector_backend.hpp"
#include "onnxruntime_cxx_api.h"  // NOLINT(build/include_subdir)
#include "opencv2/imgproc.hpp"

namespace hrq_perception
{

namespace
{

constexpr int kColourChannels = 3;
constexpr double kPadGrey = 114.0;  // the padding colour YOLO models are trained with

/// Throws with a clear reason when the model file is missing or was never downloaded.
void check_file(const std::string & path)
{
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("model file not found: " + path);
  }
  std::string start(64, '\0');
  stream.read(start.data(), static_cast<std::streamsize>(start.size()));
  if (is_lfs_pointer(start)) {
    throw std::runtime_error(
            path + " is only a Git LFS pointer: run 'git lfs pull' in the repository");
  }
}

/// Runs a YOLO model on the GPU (CUDA) or the CPU.
class OnnxBackend : public DetectorBackend
{
public:
  void load(const BackendConfig & config) override
  {
    check_file(config.model_path);
    config_ = config;
    warning_.clear();
    if (config.device != "auto" && config.device != "cuda" && config.device != "cpu") {
      throw std::runtime_error("device must be auto, cuda or cpu, got '" + config.device + "'");
    }
    if (config.device == "cpu") {
      open(false);
      device_ = "CPU";
      return;
    }
    try {
      open(true);
      device_ = "CUDA";
    } catch (const Ort::Exception & error) {
      if (config.device == "cuda") {
        throw std::runtime_error(std::string("CUDA is not usable: ") + error.what());
      }
      open(false);
      device_ = "CPU";
      warning_ = std::string("running on the CPU, CUDA is not usable: ") + error.what();
    }
  }

  std::vector<Detection> infer(const cv::Mat & bgr) override
  {
    if (!session_) {
      throw std::runtime_error("infer() called before load()");
    }
    const Letterbox fit = fit_letterbox(bgr.cols, bgr.rows, net_width_, net_height_);
    fill_input(bgr, fit);
    const auto outputs = run();
    const auto shape = outputs.front().GetTensorTypeAndShapeInfo().GetShape();
    if (shape.size() != 3 || shape[0] != 1 ||
      shape[1] != static_cast<std::int64_t>(class_names_.size()) + 4)
    {
      throw std::runtime_error("the model output is not [1, 4 + classes, anchors]");
    }
    const auto candidates = suppress_overlaps(
      decode_yolo(
        outputs.front().GetTensorData<float>(), static_cast<std::size_t>(shape[1]),
        static_cast<std::size_t>(shape[2]), config_.conf_threshold),
      config_.iou_threshold);
    std::vector<Detection> result;
    for (const auto & c : candidates) {
      const Box box = to_image(c.box, fit, bgr.cols, bgr.rows);
      if (box.w > 0.0 && box.h > 0.0) {
        result.push_back(Detection{class_names_[c.class_index], c.score, box});
      }
    }
    return result;
  }

  std::string description() const override
  {
    return config_.model_path + ", " + std::to_string(class_names_.size()) + " classes, input " +
           std::to_string(net_width_) + "x" + std::to_string(net_height_) + ", on " + device_;
  }

  std::string warning() const override {return warning_;}

private:
  /// Load the model on the GPU or the CPU and prove that it runs.
  void open(bool use_cuda)
  {
    Ort::SessionOptions options;
    if (config_.cpu_threads > 0) {
      options.SetIntraOpNumThreads(config_.cpu_threads);
    }
    // Idle worker threads sleep instead of spinning: the simulator needs the CPU too.
    options.AddConfigEntry("session.intra_op.allow_spinning", "0");
    if (use_cuda) {
      options.AppendExecutionProvider_CUDA(OrtCUDAProviderOptions{});
    }
    session_ = std::make_unique<Ort::Session>(env_, config_.model_path.c_str(), options);
    read_model_info();
    // One run on an empty image: the GPU libraries load here, so a GPU that does not work shows
    // up now (and falls back) instead of at the first camera frame.
    std::fill(input_.begin(), input_.end(), 0.0F);
    run();
  }

  /// Read the input size and class names from the model, and reject other model types.
  void read_model_info()
  {
    Ort::AllocatorWithDefaultOptions allocator;
    if (session_->GetInputCount() != 1 || session_->GetOutputCount() != 1) {
      throw std::runtime_error("the model needs exactly one input and one output");
    }
    input_name_ = session_->GetInputNameAllocated(0, allocator).get();
    output_name_ = session_->GetOutputNameAllocated(0, allocator).get();
    const auto shape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (shape.size() != 4 || shape[0] != 1 || shape[1] != kColourChannels || shape[2] <= 0 ||
      shape[3] <= 0)
    {
      throw std::runtime_error("the model input is not a fixed [1, 3, height, width]");
    }
    net_height_ = static_cast<int>(shape[2]);
    net_width_ = static_cast<int>(shape[3]);
    input_.resize(static_cast<std::size_t>(kColourChannels) * net_width_ * net_height_);
    const auto names =
      session_->GetModelMetadata().LookupCustomMetadataMapAllocated("names", allocator);
    if (!names) {
      throw std::runtime_error("the model has no class names; export it with export_model.py");
    }
    class_names_ = parse_class_names(names.get());
  }

  /// Fill input_ from a picture: scale, pad, BGR to RGB, 0..255 to 0..1, one plane per colour.
  void fill_input(const cv::Mat & bgr, const Letterbox & fit)
  {
    if (bgr.type() != CV_8UC3) {
      throw std::runtime_error("the image is not 8-bit BGR");
    }
    cv::Mat padded(net_height_, net_width_, CV_8UC3, cv::Scalar::all(kPadGrey));
    cv::Mat target = padded(cv::Rect(fit.pad_left, fit.pad_top, fit.width, fit.height));
    cv::resize(bgr, target, target.size(), 0.0, 0.0, cv::INTER_LINEAR);
    cv::Mat scaled;
    padded.convertTo(scaled, CV_32FC3, 1.0 / 255.0);
    const std::size_t plane = static_cast<std::size_t>(net_width_) * net_height_;
    const auto plane_mat = [&](std::size_t index) {
        return cv::Mat(net_height_, net_width_, CV_32FC1, input_.data() + index * plane);
      };
    std::array<cv::Mat, kColourChannels> planes{plane_mat(2), plane_mat(1), plane_mat(0)};
    cv::split(scaled, planes.data());
  }

  /// Run the network on input_.
  std::vector<Ort::Value> run()
  {
    const std::array<std::int64_t, 4> shape{1, kColourChannels, net_height_, net_width_};
    const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const auto input = Ort::Value::CreateTensor<float>(
      memory, input_.data(), input_.size(), shape.data(), shape.size());
    const char * input_name = input_name_.c_str();
    const char * output_name = output_name_.c_str();
    return session_->Run(Ort::RunOptions{nullptr}, &input_name, &input, 1, &output_name, 1);
  }

  BackendConfig config_;
  // Errors arrive as exceptions; the library's own log would only repeat them.
  Ort::Env env_{ORT_LOGGING_LEVEL_FATAL, "hrq_perception"};
  std::unique_ptr<Ort::Session> session_;
  std::string input_name_;
  std::string output_name_;
  std::string device_;
  std::string warning_;
  std::vector<std::string> class_names_;
  std::vector<float> input_;  // the scaled picture, reused for every frame
  int net_width_{0};
  int net_height_{0};
};

HRQ_REGISTER_BACKEND("onnxruntime", OnnxBackend);

}  // namespace

}  // namespace hrq_perception
