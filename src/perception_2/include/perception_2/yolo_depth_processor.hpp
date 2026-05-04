#pragma once

#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>
#include "sensor_msgs/msg/image.hpp"

#include "perception_2/yolo_fusion_config.hpp"
#include "perception_2/yolo_frame_transform.hpp"

class YoloDepthProcessor
{
public:
  struct DepthResult
  {
    bool valid{false};
    float z_m{0.0f};
    float u{0.0f};
    float v{0.0f};
    float x_rep_m{0.0f};
    float y_rep_m{0.0f};
    float z_rep_m{0.0f};
    bool has_base_rep{false};
    float x_min_m{0.0f};
    size_t candidate_count{0};
    size_t near_x_count{0};
    std::string repr_mode_used{"median"};
    cv::Rect roi;
    size_t samples{0};
    size_t masked_pixels{0};
    float rough_z{std::numeric_limits<float>::quiet_NaN()};
  };

  explicit YoloDepthProcessor(const YoloFusionConfig & cfg);

  bool to_depth_view(const sensor_msgs::msg::Image::ConstSharedPtr & depth_msg, cv::Mat & depth) const;
  DepthResult estimate(
    const cv::Mat & depth,
    const cv::Rect & box,
    int min_samples,
    double fx, double fy, double cx, double cy,
    const cv::Mat * owner_z = nullptr,
    float my_rough_z = std::numeric_limits<float>::quiet_NaN(),
    float margin_m = 0.0f);
  float estimate_rough_depth(
    const cv::Mat & depth,
    const cv::Rect & box,
    float center_roi_ratio = 0.5f,
    float lower_percentile = 0.30f) const;
  int min_samples_for_class(int class_id) const;

private:
  enum class DepthReprMode
  {
    kMedian,
    kRepeatedMin,
    kBaseXRepeatedMin
  };

  float depth_scale_{0.001f};
  float min_depth_m_{0.05f};
  float max_depth_m_{3.0f};
  float roi_ratio_{0.25f};
  float base_x_eps_m_{0.06f};
  int base_x_min_count_{6};
  float base_x_min_ratio_{0.15f};
  float repr_exclude_bottom_v_ratio_{0.05f};
  float repr_min_v_ratio_{0.35f};
  float repr_max_v_ratio_{0.92f};
  int min_samples_{30};
  DepthReprMode depth_repr_mode_{DepthReprMode::kMedian};
  std::unordered_map<int, int> class_min_samples_;
  YoloFrameTransform frame_transform_;
  std::vector<float> depths_;
  std::vector<int> us_;
  std::vector<int> vs_;
  std::vector<float> xb_samples_;
  std::vector<float> yb_samples_;
  std::vector<float> zb_samples_;
  std::vector<int> near_indices_;
  std::vector<int> candidate_sample_indices_;
};
