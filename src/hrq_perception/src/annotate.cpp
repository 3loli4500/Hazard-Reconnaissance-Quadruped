#include "hrq_perception/annotate.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "opencv2/imgproc.hpp"

namespace hrq_perception
{

void draw_detections(cv::Mat & bgr, const std::vector<Detection> & detections)
{
  const cv::Scalar box_colour(0, 0, 255);
  const cv::Scalar text_colour(255, 255, 255);
  constexpr int kFont = cv::FONT_HERSHEY_SIMPLEX;
  constexpr double kFontScale = 0.5;
  for (const auto & d : detections) {
    const cv::Rect box(
      cvRound(d.box.cx - d.box.w / 2.0), cvRound(d.box.cy - d.box.h / 2.0),
      cvRound(d.box.w), cvRound(d.box.h));
    cv::rectangle(bgr, box, box_colour, 2);
    const std::string label =
      d.class_name + " " + std::to_string(static_cast<int>(std::lround(d.score * 100.0))) + "%";
    int baseline = 0;
    const cv::Size text = cv::getTextSize(label, kFont, kFontScale, 1, &baseline);
    // Above the box, or just inside the image when the box touches the top edge.
    const int bottom = std::max(box.y, text.height + baseline);
    cv::rectangle(
      bgr, cv::Point(box.x, bottom - text.height - baseline),
      cv::Point(box.x + text.width, bottom), box_colour, cv::FILLED);
    cv::putText(
      bgr, label, cv::Point(box.x, bottom - baseline), kFont, kFontScale, text_colour, 1,
      cv::LINE_AA);
  }
}

}  // namespace hrq_perception
