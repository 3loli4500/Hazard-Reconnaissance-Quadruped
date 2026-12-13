#include "hrq_perception/detection_logic.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace hrq_perception
{

Letterbox fit_letterbox(int image_width, int image_height, int net_width, int net_height)
{
  if (image_width <= 0 || image_height <= 0 || net_width <= 0 || net_height <= 0) {
    throw std::invalid_argument("image and network sizes must be > 0");
  }
  Letterbox fit;
  fit.scale = std::min(
    static_cast<double>(net_width) / image_width, static_cast<double>(net_height) / image_height);
  fit.width = std::clamp(static_cast<int>(std::lround(image_width * fit.scale)), 1, net_width);
  fit.height = std::clamp(static_cast<int>(std::lround(image_height * fit.scale)), 1, net_height);
  fit.pad_left = (net_width - fit.width) / 2;
  fit.pad_top = (net_height - fit.height) / 2;
  return fit;
}

Box to_image(const Box & box, const Letterbox & fit, int image_width, int image_height)
{
  const auto clip = [](double value, int limit) {
      return std::clamp(value, 0.0, static_cast<double>(limit));
    };
  const double x0 = clip((box.cx - box.w / 2.0 - fit.pad_left) / fit.scale, image_width);
  const double x1 = clip((box.cx + box.w / 2.0 - fit.pad_left) / fit.scale, image_width);
  const double y0 = clip((box.cy - box.h / 2.0 - fit.pad_top) / fit.scale, image_height);
  const double y1 = clip((box.cy + box.h / 2.0 - fit.pad_top) / fit.scale, image_height);
  return Box{(x0 + x1) / 2.0, (y0 + y1) / 2.0, x1 - x0, y1 - y0};
}

std::vector<Candidate> decode_yolo(
  const float * data, std::size_t channels, std::size_t anchors, double conf_threshold)
{
  constexpr std::size_t kBoxChannels = 4;
  if (data == nullptr || channels <= kBoxChannels) {
    throw std::invalid_argument("a YOLO output needs 4 box channels and at least one class");
  }
  const auto at = [data, anchors](std::size_t channel, std::size_t anchor) {
      return static_cast<double>(data[channel * anchors + anchor]);
    };
  std::vector<Candidate> result;
  for (std::size_t a = 0; a < anchors; ++a) {
    std::size_t best = kBoxChannels;
    for (std::size_t c = kBoxChannels + 1; c < channels; ++c) {
      if (at(c, a) > at(best, a)) {
        best = c;
      }
    }
    if (at(best, a) >= conf_threshold) {
      result.push_back(
        Candidate{best - kBoxChannels, at(best, a), Box{at(0, a), at(1, a), at(2, a), at(3, a)}});
    }
  }
  return result;
}

double iou(const Box & a, const Box & b)
{
  const double w = std::min(a.cx + a.w / 2.0, b.cx + b.w / 2.0) -
    std::max(a.cx - a.w / 2.0, b.cx - b.w / 2.0);
  const double h = std::min(a.cy + a.h / 2.0, b.cy + b.h / 2.0) -
    std::max(a.cy - a.h / 2.0, b.cy - b.h / 2.0);
  if (w <= 0.0 || h <= 0.0) {
    return 0.0;
  }
  const double overlap = w * h;
  return overlap / (a.w * a.h + b.w * b.h - overlap);
}

std::vector<Candidate> suppress_overlaps(std::vector<Candidate> candidates, double iou_threshold)
{
  std::stable_sort(
    candidates.begin(), candidates.end(),
    [](const Candidate & a, const Candidate & b) {return a.score > b.score;});
  std::vector<Candidate> kept;
  for (const auto & candidate : candidates) {
    const bool repeated = std::any_of(
      kept.begin(), kept.end(), [&](const Candidate & better) {
        return better.class_index == candidate.class_index &&
               iou(better.box, candidate.box) > iou_threshold;
      });
    if (!repeated) {
      kept.push_back(candidate);
    }
  }
  return kept;
}

std::vector<Detection> select_detections(
  const std::vector<Detection> & detections, double conf_threshold,
  const std::vector<std::string> & classes)
{
  std::vector<Detection> result;
  std::copy_if(
    detections.begin(), detections.end(), std::back_inserter(result), [&](const Detection & d) {
      return d.score >= conf_threshold &&
             (classes.empty() ||
             std::find(classes.begin(), classes.end(), d.class_name) != classes.end());
    });
  return result;
}

std::vector<std::string> parse_class_names(const std::string & text)
{
  // A tiny parser: `pos` walks through the text, the helpers read or check one character.
  std::size_t pos = 0;
  const auto fail = [&pos](const std::string & what) {
      throw std::invalid_argument(
              "class names: " + what + " at character " + std::to_string(pos));
    };
  const auto next = [&]() {  // the next character that is not a space, or 0 at the end
      while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos]))) {
        ++pos;
      }
      return pos < text.size() ? text[pos] : '\0';
    };
  const auto expect = [&](char wanted) {
      if (next() != wanted) {
        fail(std::string("expected '") + wanted + "'");
      }
      ++pos;
    };

  std::vector<std::string> names;
  expect('{');
  while (next() != '}') {
    std::string index;
    while (std::isdigit(static_cast<unsigned char>(next()))) {
      index += text[pos++];
    }
    if (index != std::to_string(names.size())) {
      fail("expected class number " + std::to_string(names.size()));
    }
    expect(':');
    const char quote = next();
    if (quote != '\'' && quote != '"') {
      fail("expected a quoted name");
    }
    ++pos;
    std::string name;
    while (pos < text.size() && text[pos] != quote) {
      if (text[pos] == '\\' && pos + 1 < text.size()) {
        ++pos;
      }
      name += text[pos++];
    }
    if (pos >= text.size()) {
      fail("unfinished name");
    }
    ++pos;
    names.push_back(std::move(name));
    if (next() == ',') {
      ++pos;
    } else if (next() != '}') {
      fail("expected ',' or '}'");
    }
  }
  if (names.empty()) {
    fail("no classes");
  }
  return names;
}

std::string resolve_model_path(
  const std::string & path, const std::string & home, const std::string & models_dir)
{
  if (path.empty() || path.front() == '/') {
    return path;
  }
  return path.rfind("~/", 0) == 0 ? home + path.substr(1) : models_dir + "/" + path;
}

bool is_lfs_pointer(const std::string & first_bytes)
{
  return first_bytes.rfind("version https://git-lfs", 0) == 0;
}

RateLimiter::RateLimiter(double max_rate_hz)
: period_s_(max_rate_hz > 0.0 ? 1.0 / max_rate_hz : 0.0)
{
  if (max_rate_hz < 0.0) {
    throw std::invalid_argument("the maximum rate must be >= 0");
  }
}

bool RateLimiter::allow(double now_s)
{
  if (started_ && now_s < next_s_) {
    return false;
  }
  // Schedule from the planned time, not from now, so a 20 Hz input limited to 15 Hz averages
  // 15 Hz instead of falling to 10 Hz. After a gap, start again from now (no burst).
  const bool on_schedule = started_ && now_s < next_s_ + period_s_;
  next_s_ = (on_schedule ? next_s_ : now_s) + period_s_;
  started_ = true;
  return true;
}

}  // namespace hrq_perception
