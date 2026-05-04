#include "perception_2/yolo_depth_processor.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

#include "sensor_msgs/image_encodings.hpp"

namespace
{

template<typename T>
T median_of(std::vector<T> & values)
{
  if (values.empty()) {
    if constexpr (std::is_floating_point<T>::value) {
      return std::numeric_limits<T>::quiet_NaN();
    }
    return T{};
  }
  const size_t n = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + n, values.end());
  return values[n];
}

float median_of_subset(
  const std::vector<float> & values,
  const std::vector<int> & subset_indices,
  std::vector<float> & scratch)
{
  scratch.clear();
  scratch.reserve(subset_indices.size());
  for (const int idx : subset_indices) {
    if (idx >= 0 && static_cast<size_t>(idx) < values.size()) {
      scratch.push_back(values[static_cast<size_t>(idx)]);
    }
  }
  return median_of(scratch);
}

int median_of_subset_int(
  const std::vector<int> & values,
  const std::vector<int> & subset_indices,
  std::vector<int> & scratch)
{
  scratch.clear();
  scratch.reserve(subset_indices.size());
  for (const int idx : subset_indices) {
    if (idx >= 0 && static_cast<size_t>(idx) < values.size()) {
      scratch.push_back(values[static_cast<size_t>(idx)]);
    }
  }
  return median_of(scratch);
}

std::string normalize_mode(std::string mode)
{
  std::transform(
    mode.begin(), mode.end(), mode.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return mode;
}

}  // namespace

YoloDepthProcessor::YoloDepthProcessor(const YoloFusionConfig & cfg)
: frame_transform_(
    cfg.cam_height,
    cfg.cam_pitch,
    cfg.cam_x,
    cfg.cam_y,
    cfg.cam_z)
{
  depth_scale_ = static_cast<float>(cfg.depth_scale);
  min_depth_m_ = static_cast<float>(cfg.min_depth_m);
  max_depth_m_ = static_cast<float>(cfg.max_depth_m);
  roi_ratio_ = static_cast<float>(cfg.roi_ratio);
  min_samples_ = cfg.min_samples;
  class_min_samples_ = cfg.class_min_samples;

  base_x_eps_m_ = static_cast<float>(cfg.base_x_eps_m);
  base_x_min_count_ = std::max(1, cfg.base_x_min_count);
  base_x_min_ratio_ = static_cast<float>(std::clamp(cfg.base_x_min_ratio, 0.0, 1.0));
  repr_exclude_bottom_v_ratio_ = static_cast<float>(
    std::clamp(cfg.repr_exclude_bottom_v_ratio, 0.0, 0.99));
  repr_min_v_ratio_ = static_cast<float>(std::clamp(cfg.repr_min_v_ratio, 0.0, 1.0));
  repr_max_v_ratio_ = static_cast<float>(std::clamp(cfg.repr_max_v_ratio, 0.0, 1.0));
  if (repr_min_v_ratio_ >= repr_max_v_ratio_) {
    repr_min_v_ratio_ = 0.0f;
    repr_max_v_ratio_ = 1.0f;
  }

  const std::string mode = normalize_mode(cfg.depth_repr_mode);
  if (mode == "base_x_repeated_min") {
    depth_repr_mode_ = DepthReprMode::kBaseXRepeatedMin;
  } else if (mode == "repeated_min") {
    depth_repr_mode_ = DepthReprMode::kRepeatedMin;
  } else {
    depth_repr_mode_ = DepthReprMode::kMedian;
  }

  depths_.reserve(512);
  us_.reserve(512);
  vs_.reserve(512);
  xb_samples_.reserve(512);
  yb_samples_.reserve(512);
  zb_samples_.reserve(512);
  near_indices_.reserve(512);
  candidate_sample_indices_.reserve(512);
}

int YoloDepthProcessor::min_samples_for_class(int class_id) const
{
  auto it = class_min_samples_.find(class_id);
  return (it != class_min_samples_.end()) ? it->second : min_samples_;
}

bool YoloDepthProcessor::to_depth_view(
  const sensor_msgs::msg::Image::ConstSharedPtr & depth_msg,
  cv::Mat & depth) const
{
  if (!depth_msg || depth_msg->height == 0U || depth_msg->width == 0U || depth_msg->data.empty()) {
    return false;
  }

  const auto & encoding = depth_msg->encoding;
  if (
    encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
    encoding == sensor_msgs::image_encodings::MONO16)
  {
    depth = cv::Mat(
      static_cast<int>(depth_msg->height),
      static_cast<int>(depth_msg->width),
      CV_16UC1,
      const_cast<unsigned char *>(depth_msg->data.data()),
      static_cast<std::size_t>(depth_msg->step));
    return true;
  }

  if (encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
    depth = cv::Mat(
      static_cast<int>(depth_msg->height),
      static_cast<int>(depth_msg->width),
      CV_32FC1,
      const_cast<unsigned char *>(depth_msg->data.data()),
      static_cast<std::size_t>(depth_msg->step));
    return true;
  }

  return false;
}

YoloDepthProcessor::DepthResult YoloDepthProcessor::estimate(
  const cv::Mat & depth,
  const cv::Rect & box,
  int min_samples,
  double fx, double fy, double cx, double cy,
  const cv::Mat * owner_z,
  float my_rough_z,
  float margin_m)
{
  DepthResult result;
  result.rough_z = my_rough_z;
  if (depth.empty()) {
    return result;
  }
  if (fx <= 1e-6 || fy <= 1e-6) {
    return result;
  }

  const bool occlusion_active =
    owner_z != nullptr &&
    !owner_z->empty() &&
    owner_z->type() == CV_32FC1 &&
    owner_z->cols == depth.cols &&
    owner_z->rows == depth.rows &&
    std::isfinite(my_rough_z);

  const cv::Rect clipped = box & cv::Rect(0, 0, depth.cols, depth.rows);
  if (clipped.area() <= 0) {
    return result;
  }

  const int roi_w = std::max(2, static_cast<int>(clipped.width * roi_ratio_));
  const int roi_h = std::max(2, static_cast<int>(clipped.height * roi_ratio_));
  const int roi_x = clipped.x + clipped.width / 2 - roi_w / 2;
  const int roi_y = clipped.y + clipped.height / 2 - roi_h / 2;
  const cv::Rect roi =
    cv::Rect(roi_x, roi_y, roi_w, roi_h) & cv::Rect(0, 0, depth.cols, depth.rows);
  result.roi = roi;
  if (roi.area() <= 0) {
    return result;
  }

  const int step = std::max(1, std::min(roi.width, roi.height) / 20);
  const int expected = (roi.width / step + 1) * (roi.height / step + 1);

  depths_.clear();
  us_.clear();
  vs_.clear();
  xb_samples_.clear();
  yb_samples_.clear();
  zb_samples_.clear();
  near_indices_.clear();
  candidate_sample_indices_.clear();
  if (expected > static_cast<int>(depths_.capacity())) {
    depths_.reserve(expected);
    us_.reserve(expected);
    vs_.reserve(expected);
    xb_samples_.reserve(expected);
    yb_samples_.reserve(expected);
    zb_samples_.reserve(expected);
    near_indices_.reserve(expected);
    candidate_sample_indices_.reserve(expected);
  }

  const float fx_f = static_cast<float>(fx);
  const float fy_f = static_cast<float>(fy);
  const float cx_f = static_cast<float>(cx);
  const float cy_f = static_cast<float>(cy);
  const float max_v_ratio = std::max(
    repr_min_v_ratio_,
    std::min(repr_max_v_ratio_, 1.0f - repr_exclude_bottom_v_ratio_));

  const bool need_base_x_candidates = depth_repr_mode_ == DepthReprMode::kBaseXRepeatedMin;

  auto process_sample = [&](int u, int v, float z) {
      depths_.push_back(z);
      us_.push_back(u);
      vs_.push_back(v);

      if (!need_base_x_candidates) {
        return;
      }

      const float v_norm = (roi.height > 1) ?
        static_cast<float>(v - roi.y) / static_cast<float>(roi.height - 1) :
        0.5f;
      if (v_norm < repr_min_v_ratio_ || v_norm > max_v_ratio) {
        return;
      }

      const float xo = (static_cast<float>(u) - cx_f) / fx_f * z;
      const float yo = (static_cast<float>(v) - cy_f) / fy_f * z;
      float xb = 0.0f;
      float yb = 0.0f;
      float zb = 0.0f;
      frame_transform_.optical_to_base(xo, yo, z, xb, yb, zb);

      xb_samples_.push_back(xb);
      yb_samples_.push_back(yb);
      zb_samples_.push_back(zb);
      candidate_sample_indices_.push_back(static_cast<int>(depths_.size() - 1));
    };

  auto skip_by_occlusion = [&](int u, int v) -> bool {
      if (!occlusion_active) {
        return false;
      }
      const float owner = owner_z->at<float>(v, u);
      return (owner + margin_m) < my_rough_z;
    };

  if (depth.type() == CV_16UC1) {
    for (int v = roi.y; v < roi.y + roi.height; v += step) {
      const uint16_t * row = depth.ptr<uint16_t>(v);
      for (int u = roi.x; u < roi.x + roi.width; u += step) {
        const uint16_t raw = row[u];
        if (raw == 0U) {
          continue;
        }
        const float z = raw * depth_scale_;
        if (z < min_depth_m_ || z > max_depth_m_) {
          continue;
        }
        if (skip_by_occlusion(u, v)) {
          ++result.masked_pixels;
          continue;
        }
        process_sample(u, v, z);
      }
    }
  } else if (depth.type() == CV_32FC1) {
    for (int v = roi.y; v < roi.y + roi.height; v += step) {
      const float * row = depth.ptr<float>(v);
      for (int u = roi.x; u < roi.x + roi.width; u += step) {
        const float z = row[u];
        if (z < min_depth_m_ || z > max_depth_m_) {
          continue;
        }
        if (skip_by_occlusion(u, v)) {
          ++result.masked_pixels;
          continue;
        }
        process_sample(u, v, z);
      }
    }
  }

  result.samples = depths_.size();
  if (depths_.size() < static_cast<size_t>(min_samples)) {
    return result;
  }

  auto apply_median_fallback = [&](const std::string & mode_name) {
      result.z_m = median_of(depths_);
      result.u = static_cast<float>(median_of(us_));
      result.v = static_cast<float>(median_of(vs_));
      result.repr_mode_used = mode_name;
      result.valid = true;
    };

  if (depth_repr_mode_ != DepthReprMode::kBaseXRepeatedMin) {
    apply_median_fallback(
      depth_repr_mode_ == DepthReprMode::kRepeatedMin ? "repeated_min_fallback" : "median");
    return result;
  }

  result.candidate_count = xb_samples_.size();
  if (xb_samples_.empty()) {
    apply_median_fallback("base_x_repeated_min_fallback_no_candidates");
    return result;
  }

  result.x_min_m = *std::min_element(xb_samples_.begin(), xb_samples_.end());
  for (size_t i = 0; i < xb_samples_.size(); ++i) {
    if (xb_samples_[i] <= result.x_min_m + base_x_eps_m_) {
      near_indices_.push_back(static_cast<int>(i));
    }
  }
  result.near_x_count = near_indices_.size();

  const size_t ratio_required = static_cast<size_t>(std::ceil(
    base_x_min_ratio_ * static_cast<float>(xb_samples_.size())));
  const size_t required = std::max(static_cast<size_t>(base_x_min_count_), ratio_required);
  if (near_indices_.size() < required) {
    apply_median_fallback("base_x_repeated_min_fallback_threshold");
    return result;
  }

  std::vector<float> scratch_float;
  std::vector<int> scratch_int;
  std::vector<int> near_sample_indices;
  near_sample_indices.reserve(near_indices_.size());
  for (const int near_idx : near_indices_) {
    if (near_idx < 0 || static_cast<size_t>(near_idx) >= candidate_sample_indices_.size()) {
      continue;
    }
    near_sample_indices.push_back(candidate_sample_indices_[static_cast<size_t>(near_idx)]);
  }
  if (near_sample_indices.empty()) {
    apply_median_fallback("base_x_repeated_min_fallback_index");
    return result;
  }

  result.x_rep_m = median_of_subset(xb_samples_, near_indices_, scratch_float);
  result.y_rep_m = median_of_subset(yb_samples_, near_indices_, scratch_float);
  result.z_rep_m = median_of_subset(zb_samples_, near_indices_, scratch_float);
  result.z_m = median_of_subset(depths_, near_sample_indices, scratch_float);
  result.u = static_cast<float>(median_of_subset_int(us_, near_sample_indices, scratch_int));
  result.v = static_cast<float>(median_of_subset_int(vs_, near_sample_indices, scratch_int));
  result.has_base_rep = true;
  result.repr_mode_used = "base_x_repeated_min";
  result.valid = true;
  return result;
}

float YoloDepthProcessor::estimate_rough_depth(
  const cv::Mat & depth,
  const cv::Rect & box,
  float center_roi_ratio,
  float lower_percentile) const
{
  const float NaN = std::numeric_limits<float>::quiet_NaN();
  if (depth.empty()) {
    return NaN;
  }
  const cv::Rect clipped = box & cv::Rect(0, 0, depth.cols, depth.rows);
  if (clipped.area() <= 0) {
    return NaN;
  }

  const float c = std::clamp(center_roi_ratio, 0.1f, 1.0f);
  const int rw = std::max(2, static_cast<int>(clipped.width * c));
  const int rh = std::max(2, static_cast<int>(clipped.height * c));
  const int rx = clipped.x + clipped.width / 2 - rw / 2;
  const int ry = clipped.y + clipped.height / 2 - rh / 2;
  const cv::Rect roi =
    cv::Rect(rx, ry, rw, rh) & cv::Rect(0, 0, depth.cols, depth.rows);
  if (roi.area() <= 0) {
    return NaN;
  }

  const int step = std::max(1, std::min(roi.width, roi.height) / 12);
  std::vector<float> values;
  values.reserve(256);

  if (depth.type() == CV_16UC1) {
    for (int v = roi.y; v < roi.y + roi.height; v += step) {
      const uint16_t * row = depth.ptr<uint16_t>(v);
      for (int u = roi.x; u < roi.x + roi.width; u += step) {
        const uint16_t raw = row[u];
        if (raw == 0U) {
          continue;
        }
        const float z = raw * depth_scale_;
        if (z >= min_depth_m_ && z <= max_depth_m_) {
          values.push_back(z);
        }
      }
    }
  } else if (depth.type() == CV_32FC1) {
    for (int v = roi.y; v < roi.y + roi.height; v += step) {
      const float * row = depth.ptr<float>(v);
      for (int u = roi.x; u < roi.x + roi.width; u += step) {
        const float z = row[u];
        if (z >= min_depth_m_ && z <= max_depth_m_) {
          values.push_back(z);
        }
      }
    }
  } else {
    return NaN;
  }

  constexpr size_t kMinRoughSamples = 8;
  if (values.size() < kMinRoughSamples) {
    return NaN;
  }

  const float p = std::clamp(lower_percentile, 0.05f, 0.95f);
  const size_t k = std::min(
    values.size() - 1,
    static_cast<size_t>(static_cast<float>(values.size()) * p));
  std::nth_element(values.begin(), values.begin() + k, values.end());
  return values[k];
}
