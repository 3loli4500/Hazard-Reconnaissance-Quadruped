// Runs the real ONNX Runtime on the CPU with tiny.onnx (see data/make_tiny_model.py): its class
// scores are the mean of the red and blue planes, so colours and scaling can be checked by hand.

#include <gtest/gtest.h>

#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include "hrq_perception/detector_backend.hpp"

using hrq_perception::BackendConfig;
using hrq_perception::create_backend;

namespace
{

BackendConfig config(const std::string & device = "cpu")
{
  return BackendConfig{TEST_MODEL, device, 0.4, 0.5, 1};
}

}  // namespace

TEST(OnnxBackend, FindsTheColourOfTheImage)
{
  const auto backend = create_backend("onnxruntime");
  backend->load(config());
  const auto red = backend->infer(cv::Mat(64, 64, CV_8UC3, cv::Scalar(0, 0, 255)));  // BGR
  ASSERT_EQ(red.size(), 1u);  // the second anchor has the same box and is suppressed
  EXPECT_EQ(red[0].class_name, "red");
  EXPECT_NEAR(red[0].score, 1.0, 1e-5);
  EXPECT_DOUBLE_EQ(red[0].box.cx, 32.0);  // 64 px image into a 32 px input: boxes double
  EXPECT_DOUBLE_EQ(red[0].box.w, 16.0);
  const auto blue = backend->infer(cv::Mat(64, 64, CV_8UC3, cv::Scalar(255, 0, 0)));
  ASSERT_EQ(blue.size(), 1u);
  EXPECT_EQ(blue[0].class_name, "blue");
  EXPECT_TRUE(backend->infer(cv::Mat(64, 64, CV_8UC3, cv::Scalar(0, 255, 0))).empty());
}

TEST(OnnxBackend, AutoDeviceAlwaysWorks)
{
  const auto backend = create_backend("onnxruntime");
  EXPECT_NO_THROW(backend->load(config("auto")));  // GPU or CPU, depending on the machine
  EXPECT_NE(backend->description().find("2 classes, input 32x32"), std::string::npos);
  EXPECT_EQ(backend->infer(cv::Mat(64, 64, CV_8UC3, cv::Scalar(0, 0, 255))).size(), 1u);
}

TEST(OnnxBackend, ReportsWhatIsWrong)
{
  const auto backend = create_backend("onnxruntime");
  EXPECT_THROW(backend->infer(cv::Mat(8, 8, CV_8UC3)), std::runtime_error);
  EXPECT_THROW(backend->load(config("tpu")), std::runtime_error);
  auto missing = config();
  missing.model_path = "/nonexistent/model.onnx";
  EXPECT_ANY_THROW(backend->load(missing));
  try {
    create_backend("nope");
    FAIL() << "expected an exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("onnxruntime"), std::string::npos);
  }
}

TEST(OnnxBackend, ShippedModelKnowsOurHazards)
{
  auto shipped = config();
  shipped.model_path = SHIPPED_MODEL;
  const auto backend = create_backend("onnxruntime");
  backend->load(shipped);
  EXPECT_NE(backend->description().find("3 classes, input 640x640"), std::string::npos);
  EXPECT_TRUE(backend->infer(cv::Mat(480, 640, CV_8UC3, cv::Scalar(60, 90, 80))).empty());
}

TEST(OnnxBackend, SaysWhenTheModelWasNeverFetched)
{
  auto pointer = config();
  pointer.model_path = testing::TempDir() + "pointer.onnx";
  std::ofstream(pointer.model_path) << "version https://git-lfs.github.com/spec/v1\noid sha256:0\n";
  try {
    create_backend("onnxruntime")->load(pointer);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("git lfs pull"), std::string::npos);
  }
}
