// Runs the node with made-up robot data and reads the page the way a browser does.

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "boost/asio/connect.hpp"
#include "boost/beast/core.hpp"
#include "boost/beast/http.hpp"
#include "hrq_operator/operator_node.hpp"
#include "nlohmann/json.hpp"
#include "opencv2/imgcodecs.hpp"

namespace http = boost::beast::http;
using geometry_msgs::msg::Twist;
using hrq_interfaces::msg::HazardArray;
using hrq_interfaces::msg::SafetyStatus;
using hrq_operator::OperatorNode;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::Image;

namespace
{

rclcpp::NodeOptions options(int port = 0, bool hazard_blocking = true)
{
  return rclcpp::NodeOptions().parameter_overrides(
    {{"address", "127.0.0.1"}, {"port", port}, {"web_dir", WEB_DIR},
      {"image_topic", "/test_operator/image"}, {"status_topic", "/test_operator/status"},
      {"fallback_image_topic", "/test_operator/plain"}, {"fallback_after_s", 0.2},
      {"hazards_topic", "/test_operator/hazards"}, {"pose_topic", "/test_operator/pose"},
      {"drive_topic", "/test_operator/drive"}, {"hazard_blocking", hazard_blocking},
      {"estop_hint", "Press reset."}, {"poll_period_s", 0.2}, {"link_timeout_s", 0.5},
      {"video_timeout_s", 0.5}, {"drive_timeout_s", 0.3}, {"jpeg_quality", 80},
      {"class_names", std::vector<std::string>{"mine"}},
      {"class_labels", std::vector<std::string>{"Test mine"}}});
}

}  // namespace

class OperatorNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override {start(options());}

  void start(const rclcpp::NodeOptions & with)
  {
    if (node_) {
      executor_.remove_node(node_);
    }
    node_ = std::make_shared<OperatorNode>(with);
    executor_.add_node(node_);
    if (tester_) {
      return;
    }
    tester_ = std::make_shared<rclcpp::Node>("operator_tester");
    executor_.add_node(tester_);
    image_pub_ =
      tester_->create_publisher<Image>("/test_operator/image", rclcpp::QoS(1).reliable());
    status_pub_ = tester_->create_publisher<SafetyStatus>("/test_operator/status", 10);
    hazards_pub_ = tester_->create_publisher<HazardArray>(
      "/test_operator/hazards", rclcpp::QoS(1).reliable().transient_local());
    pose_pub_ = tester_->create_publisher<Odometry>("/test_operator/pose", 10);
    drive_pub_ = tester_->create_publisher<Twist>("/test_operator/drive", 10);
  }

  http::response<http::string_body> get(
    const std::string & target, http::verb method = http::verb::get)
  {
    boost::asio::io_context io;
    boost::beast::tcp_stream stream(io);
    stream.connect({boost::asio::ip::make_address("127.0.0.1"), node_->port()});
    http::request<http::string_body> request{method, target, 11};
    request.set(http::field::host, "localhost");
    request.prepare_payload();
    http::write(stream, request);
    boost::beast::flat_buffer buffer;
    http::response<http::string_body> response;
    http::read(stream, buffer, response);
    return response;
  }

  nlohmann::json state() {return nlohmann::json::parse(get("/state").body());}

  /// Publish robot data until the page shows what `done` asks for, or 10 s have passed.
  bool publish_until(
    const std::function<bool(const nlohmann::json &)> & done,
    std::uint8_t safety = SafetyStatus::CLEAR, const std::string & pose_frame = "world")
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < end) {
      Image image;
      image.width = 8;
      image.height = 6;
      image.encoding = "rgb8";
      image.step = 24;
      image.data.assign(24 * 6, 0);
      for (std::size_t i = 0; i < image.data.size(); i += 3) {
        image.data[i] = 255;  // red
      }
      image_pub_->publish(image);
      SafetyStatus status;
      status.state = safety;
      status.has_nearest_hazard = true;
      status.nearest_hazard_distance = 2.0F;
      status_pub_->publish(status);
      HazardArray hazards;
      hazards.header.frame_id = "world";
      hazards.hazards.resize(1);
      hazards.hazards[0].id = 7;
      hazards.hazards[0].class_name = "mine";
      hazards.hazards[0].position.x = 2.0;
      hazards_pub_->publish(hazards);
      Odometry pose;
      pose.header.frame_id = pose_frame;
      pose.pose.pose.orientation.w = 1.0;
      pose_pub_->publish(pose);
      drive_pub_->publish(Twist());
      spin(20);
      if (done(state())) {
        return true;
      }
    }
    return false;
  }

  void spin(int milliseconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(1));
    }
  }

  static bool complete(const nlohmann::json & s)
  {
    return s["safety"] != "lost" && s["video_live"] && s["driving"] &&
           !s["hazards"].empty() && !s["hazards"][0]["distance_m"].is_null();
  }

  std::shared_ptr<OperatorNode> node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Publisher<SafetyStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<HazardArray>::SharedPtr hazards_pub_;
  rclcpp::Publisher<Odometry>::SharedPtr pose_pub_;
  rclcpp::Publisher<Twist>::SharedPtr drive_pub_;
};

TEST_F(OperatorNodeTest, ServesThePageAndNothingElse)
{
  EXPECT_NE(get("/").body().find("<html"), std::string::npos);
  EXPECT_EQ(get("/").at(http::field::content_type), "text/html; charset=utf-8");
  EXPECT_EQ(get("/app.js").result_int(), 200u);
  EXPECT_EQ(get("/style.css").result_int(), 200u);
  EXPECT_EQ(get("/../config/operator.yaml").result_int(), 404u);
  EXPECT_EQ(get("/etc/passwd").result_int(), 404u);
}

TEST_F(OperatorNodeTest, RefusesEverythingButReading)
{
  for (const auto method : {http::verb::post, http::verb::put, http::verb::delete_}) {
    EXPECT_EQ(get("/state", method).result_int(), 405u);
  }
}

TEST_F(OperatorNodeTest, ShowsTheRobotData)
{
  ASSERT_TRUE(publish_until(complete));
  const auto s = state();
  EXPECT_EQ(s["safety"], "clear");
  EXPECT_NEAR(s["nearest_m"], 2.0, 1e-6);
  EXPECT_EQ(s["hazards"][0]["id"], 7);
  EXPECT_EQ(s["hazards"][0]["name"], "Test mine");
  EXPECT_NEAR(s["hazards"][0]["distance_m"], 2.0, 1e-9);
  EXPECT_EQ(s["hazards"][0]["direction"], "ahead");
}

TEST_F(OperatorNodeTest, ShowsEverySafetyState)
{
  const std::vector<std::pair<std::uint8_t, std::string>> states{
    {SafetyStatus::CLEAR, "clear"}, {SafetyStatus::BLOCKED, "blocked"},
    {SafetyStatus::ESTOP, "estop"}, {SafetyStatus::STALE, "no_data"}};
  for (const auto & [sent, shown] : states) {
    EXPECT_TRUE(
      publish_until(
        [&shown = shown](const nlohmann::json & s) {return s["safety"] == shown;}, sent)) << shown;
  }
}

TEST_F(OperatorNodeTest, OldDataIsNotShownAsCurrent)
{
  ASSERT_TRUE(publish_until(complete));
  spin(700);
  const auto s = state();
  EXPECT_EQ(s["safety"], "lost");
  EXPECT_TRUE(s["nearest_m"].is_null());
  EXPECT_FALSE(s["video_live"]);
  EXPECT_FALSE(s["driving"]);
  ASSERT_EQ(s["hazards"].size(), 1u);  // a hazard stays, but where it is from here is unknown
  EXPECT_TRUE(s["hazards"][0]["distance_m"].is_null());
}

TEST_F(OperatorNodeTest, APositionInAnotherFrameIsNotUsed)
{
  ASSERT_TRUE(
    publish_until(
      [](const nlohmann::json & s) {return s["driving"] && !s["hazards"].empty();},
      SafetyStatus::CLEAR, "other"));
  spin(100);
  EXPECT_TRUE(state()["hazards"][0]["distance_m"].is_null());
}

TEST_F(OperatorNodeTest, SendsEachPictureOnce)
{
  EXPECT_EQ(get("/frame.jpg").result_int(), 204u);  // no picture yet
  ASSERT_TRUE(publish_until(complete));
  const auto first = get("/frame.jpg?shown=");
  ASSERT_EQ(first.result_int(), 200u);
  EXPECT_EQ(first.at(http::field::content_type), "image/jpeg");
  const std::vector<char> bytes(first.body().begin(), first.body().end());
  const cv::Mat picture = cv::imdecode(bytes, cv::IMREAD_COLOR);
  ASSERT_EQ(picture.cols, 8);
  ASSERT_EQ(picture.rows, 6);
  EXPECT_GT(picture.at<cv::Vec3b>(3, 4)[2], 200);  // still red: OpenCV order is blue, green, red
  EXPECT_LT(picture.at<cv::Vec3b>(3, 4)[0], 60);
  const std::string number(first.at("Frame-Number"));
  EXPECT_EQ(get("/frame.jpg?shown=" + number).result_int(), 204u);
  EXPECT_EQ(get("/frame.jpg?shown=0").result_int(), 200u);
}

TEST_F(OperatorNodeTest, ShowsThePlainCameraWhileTheDetectorIsSilent)
{
  const auto plain = tester_->create_publisher<Image>(
    "/test_operator/plain", rclcpp::QoS(1).reliable());
  Image image;
  image.width = 4;
  image.height = 4;
  image.encoding = "rgb8";
  image.step = 12;
  image.data.assign(48, 0);
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!state()["video_live"] && std::chrono::steady_clock::now() < end) {
    plain->publish(image);
    spin(20);
  }
  EXPECT_TRUE(state()["video_live"]);
  // The detector is back: the plain camera is no longer read.
  ASSERT_TRUE(
    publish_until(
      [&plain](const nlohmann::json &) {return plain->get_subscription_count() == 0;}));
}

TEST_F(OperatorNodeTest, SaysWhenHazardProtectionIsOff)
{
  EXPECT_TRUE(state()["hazard_protection"]);
  start(options(0, false));
  EXPECT_FALSE(state()["hazard_protection"]);
}

TEST_F(OperatorNodeTest, SaysWhichAddressIsTaken)
{
  try {
    OperatorNode second(options(node_->port()));
    FAIL() << "the address was opened twice";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("127.0.0.1:"), std::string::npos) << error.what();
  }
}

TEST_F(OperatorNodeTest, ListensOnly)
{
  // Only what every ROS node publishes: its log and its parameter changes.
  const auto published = node_->get_node_graph_interface()->get_publisher_names_and_types_by_node(
    node_->get_name(), node_->get_namespace());
  for (const auto & [topic, types] : published) {
    EXPECT_TRUE(topic == "/rosout" || topic == "/parameter_events") << topic;
  }
}
