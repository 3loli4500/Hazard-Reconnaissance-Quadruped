#ifndef HRQ_PERCEPTION__ANNOTATE_HPP_
#define HRQ_PERCEPTION__ANNOTATE_HPP_

#include <vector>

#include "hrq_perception/detection_logic.hpp"
#include "opencv2/core.hpp"

namespace hrq_perception
{

/// Draw every detection's box, class and score on a BGR image.
void draw_detections(cv::Mat & bgr, const std::vector<Detection> & detections);

}  // namespace hrq_perception

#endif  // HRQ_PERCEPTION__ANNOTATE_HPP_
