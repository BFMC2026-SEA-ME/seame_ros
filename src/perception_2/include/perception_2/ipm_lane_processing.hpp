#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "perception_2/ipm_lane_detection_config.hpp"

namespace ipm_lane_detection
{

struct LaneCenterlineMetrics
{
  std::size_t num_points{0U};
  double span_x{0.0};
  double max_gap_x{0.0};
  double both_edge_ratio{0.0};
  double continuity_score{0.0};
  double confidence{0.0};
  bool valid{false};
  std::string invalid_reason;
};

struct LaneCenterlineDebugInfo
{
  std::vector<std::vector<cv::Point2f>> component_polylines;
  std::vector<cv::Point2f> left_candidates;
  std::vector<cv::Point2f> right_candidates;
  std::vector<cv::Point2f> provisional_centerline;
  std::vector<cv::Point2f> final_centerline;
};

namespace detail
{

inline double clamp_unit(double value)
{
  return std::clamp(value, 0.0, 1.0);
}

inline void resample_polyline(
  const std::vector<cv::Point2f> & input,
  double ds,
  std::vector<cv::Point2f> & output)
{
  output.clear();
  if (input.empty()) {
    return;
  }
  if (input.size() == 1U || ds <= 1e-6) {
    output = input;
    return;
  }

  std::vector<double> arclength(input.size(), 0.0);
  for (std::size_t i = 1U; i < input.size(); ++i) {
    const double dx = static_cast<double>(input[i].x - input[i - 1U].x);
    const double dy = static_cast<double>(input[i].y - input[i - 1U].y);
    arclength[i] = arclength[i - 1U] + std::hypot(dx, dy);
  }

  const double total_length = arclength.back();
  if (total_length <= ds) {
    output = input;
    return;
  }

  output.reserve(static_cast<std::size_t>(std::ceil(total_length / ds)) + 2U);
  output.push_back(input.front());

  std::size_t segment = 1U;
  for (double target_s = ds; target_s < total_length; target_s += ds) {
    while (segment < arclength.size() && arclength[segment] < target_s) {
      ++segment;
    }
    if (segment >= arclength.size()) {
      break;
    }

    const double prev_s = arclength[segment - 1U];
    const double next_s = arclength[segment];
    const double seg_len = next_s - prev_s;
    if (seg_len <= 1e-9) {
      continue;
    }

    const double ratio = (target_s - prev_s) / seg_len;
    const double x = static_cast<double>(input[segment - 1U].x) +
      ratio * static_cast<double>(input[segment].x - input[segment - 1U].x);
    const double y = static_cast<double>(input[segment - 1U].y) +
      ratio * static_cast<double>(input[segment].y - input[segment - 1U].y);
    output.emplace_back(static_cast<float>(x), static_cast<float>(y));
  }

  if (output.empty() ||
    std::abs(output.back().x - input.back().x) > 1e-5F ||
    std::abs(output.back().y - input.back().y) > 1e-5F)
  {
    output.push_back(input.back());
  }
}

}  // namespace detail

class RobustLaneBinarizer
{
public:
  void set_params(const IpmLaneParams & cfg)
  {
    hsv_s_max_ = static_cast<int>(std::clamp(cfg.hsv_s_max, 0.0, 255.0));
    hsv_v_min_ = static_cast<int>(std::clamp(cfg.hsv_v_min, 0.0, 255.0));
    bgr_white_min_ = std::clamp(cfg.bgr_white_min, 0, 255);

    use_clahe_ = cfg.binary_use_clahe;
    clahe_clip_limit_ = std::max(0.0, cfg.binary_clahe_clip_limit);
    clahe_grid_size_ = std::max(1, cfg.binary_clahe_grid_size);
    use_white_mask_ = cfg.binary_use_white_mask;
    use_sobel_x_ = cfg.binary_use_sobel_x;
    sobel_thresh_min_ = std::clamp(cfg.binary_sobel_thresh_min, 0, 255);
    sobel_thresh_max_ = std::clamp(cfg.binary_sobel_thresh_max, sobel_thresh_min_, 255);
    use_adaptive_threshold_ = cfg.binary_use_adaptive_threshold;
    adaptive_block_size_ = std::max(3, cfg.binary_adaptive_block_size | 1);
    adaptive_c_ = cfg.binary_adaptive_c;
    close_kernel_size_ = std::max(1, cfg.binary_morph_close_kernel);
    open_kernel_size_ = std::max(1, cfg.binary_morph_open_kernel);
    vertical_kernel_rows_ = std::max(1, cfg.binary_vertical_emphasis_kernel_rows);

    close_kernel_ = cv::getStructuringElement(
      cv::MORPH_RECT, cv::Size(close_kernel_size_, close_kernel_size_));
    open_kernel_ = cv::getStructuringElement(
      cv::MORPH_RECT, cv::Size(open_kernel_size_, open_kernel_size_));
    vertical_kernel_ = cv::getStructuringElement(
      cv::MORPH_RECT, cv::Size(3, vertical_kernel_rows_));

    if (use_clahe_) {
      clahe_ = cv::createCLAHE(clahe_clip_limit_, cv::Size(clahe_grid_size_, clahe_grid_size_));
    } else {
      clahe_.release();
    }
  }

  bool extract(const cv::Mat & bev, cv::Mat & mask_out)
  {
    if (bev.empty()) {
      mask_out.release();
      return false;
    }

    cv::cvtColor(bev, gray_, cv::COLOR_BGR2GRAY);
    if (use_clahe_ && clahe_) {
      clahe_->apply(gray_, gray_enhanced_);
    } else {
      gray_.copyTo(gray_enhanced_);
    }

    if (use_white_mask_) {
      cv::cvtColor(bev, hsv_, cv::COLOR_BGR2HSV);
      cv::inRange(
        hsv_,
        cv::Scalar(0, 0, hsv_v_min_),
        cv::Scalar(180, hsv_s_max_, 255),
        mask_hsv_);
      cv::inRange(
        bev,
        cv::Scalar(bgr_white_min_, bgr_white_min_, bgr_white_min_),
        cv::Scalar(255, 255, 255),
        mask_bgr_);
      cv::bitwise_and(mask_hsv_, mask_bgr_, white_mask_);
    } else {
      white_mask_ = cv::Mat::zeros(bev.rows, bev.cols, CV_8UC1);
    }

    if (use_sobel_x_) {
      cv::Sobel(gray_enhanced_, grad_x_16s_, CV_16S, 1, 0, 3);
      cv::convertScaleAbs(grad_x_16s_, grad_x_abs_);
      cv::inRange(
        grad_x_abs_,
        cv::Scalar(sobel_thresh_min_),
        cv::Scalar(sobel_thresh_max_),
        grad_mask_);
    } else {
      grad_mask_ = cv::Mat::zeros(bev.rows, bev.cols, CV_8UC1);
    }

    if (use_adaptive_threshold_) {
      cv::adaptiveThreshold(
        gray_enhanced_,
        adaptive_mask_,
        255,
        cv::ADAPTIVE_THRESH_GAUSSIAN_C,
        cv::THRESH_BINARY,
        adaptive_block_size_,
        adaptive_c_);
    } else {
      adaptive_mask_ = cv::Mat::zeros(bev.rows, bev.cols, CV_8UC1);
    }

    combined_mask_ = cv::Mat::zeros(bev.rows, bev.cols, CV_8UC1);
    if (use_white_mask_) {
      white_mask_.copyTo(combined_mask_);
    }

    if (use_sobel_x_) {
      if (use_adaptive_threshold_) {
        cv::bitwise_and(grad_mask_, adaptive_mask_, edge_support_mask_);
      } else {
        grad_mask_.copyTo(edge_support_mask_);
      }
      cv::bitwise_or(combined_mask_, edge_support_mask_, combined_mask_);
    } else if (use_adaptive_threshold_) {
      cv::bitwise_or(combined_mask_, adaptive_mask_, combined_mask_);
    }

    if (vertical_kernel_rows_ > 1) {
      cv::morphologyEx(combined_mask_, combined_mask_, cv::MORPH_CLOSE, vertical_kernel_);
    }
    if (close_kernel_size_ > 1) {
      cv::morphologyEx(combined_mask_, combined_mask_, cv::MORPH_CLOSE, close_kernel_);
    }
    if (open_kernel_size_ > 1) {
      cv::morphologyEx(combined_mask_, combined_mask_, cv::MORPH_OPEN, open_kernel_);
    }

    mask_out = combined_mask_;
    return true;
  }

private:
  int hsv_s_max_{60};
  int hsv_v_min_{200};
  int bgr_white_min_{150};
  bool use_clahe_{true};
  double clahe_clip_limit_{2.0};
  int clahe_grid_size_{8};
  bool use_white_mask_{true};
  bool use_sobel_x_{true};
  int sobel_thresh_min_{30};
  int sobel_thresh_max_{255};
  bool use_adaptive_threshold_{true};
  int adaptive_block_size_{21};
  double adaptive_c_{-5.0};
  int close_kernel_size_{5};
  int open_kernel_size_{3};
  int vertical_kernel_rows_{9};

  cv::Ptr<cv::CLAHE> clahe_;
  cv::Mat close_kernel_;
  cv::Mat open_kernel_;
  cv::Mat vertical_kernel_;

  cv::Mat gray_;
  cv::Mat gray_enhanced_;
  cv::Mat hsv_;
  cv::Mat mask_hsv_;
  cv::Mat mask_bgr_;
  cv::Mat white_mask_;
  cv::Mat grad_x_16s_;
  cv::Mat grad_x_abs_;
  cv::Mat grad_mask_;
  cv::Mat adaptive_mask_;
  cv::Mat edge_support_mask_;
  cv::Mat combined_mask_;
};

class SlidingWindowCenterlineExtractor
{
private:
  struct PixelTrackResult
  {
    bool base_valid{false};
    int base_col{0};
    int peak_value{0};
    int hit_windows{0};
    std::vector<cv::Point> pixel_points;
    std::vector<cv::Point2f> window_centers_px;
  };

  struct QuadraticFit
  {
    bool valid{false};
    double a{0.0};
    double b{0.0};
    double c{0.0};
    double min_x{0.0};
    double max_x{0.0};
    double rms{std::numeric_limits<double>::infinity()};
    std::size_t support_points{0U};

    double eval(double x) const
    {
      return a * x * x + b * x + c;
    }
  };

public:
  void set_params(const IpmLaneParams & cfg)
  {
    enabled_ = cfg.centerline_filter;
    cam_x_ = cfg.cam_x;
    lane_width_ = cfg.lane_width;
    lane_half_width_ = cfg.lane_width * 0.5;
    x_filter_min_ = cfg.x_filter_min;
    x_filter_max_ = cfg.x_filter_max;
    min_centerline_points_ = cfg.min_centerline_points;
    min_centerline_span_x_ = cfg.min_centerline_span_x;
    max_centerline_gap_x_ = cfg.max_centerline_gap_x;
    resample_ds_ = cfg.centerline_resample_ds;
    histogram_lower_ratio_ = cfg.histogram_lower_ratio;
    histogram_min_peak_value_ = cfg.histogram_min_peak_value;
    sliding_window_count_ = std::max(1, cfg.sliding_window_count);
    sliding_window_margin_px_ = std::max(1, cfg.sliding_window_margin_px);
    sliding_window_minpix_ = std::max(0, cfg.sliding_window_minpix);
    sliding_window_max_missed_ = std::max(0, cfg.sliding_window_max_missed);
    polyfit_min_points_ = std::max(3, cfg.polyfit_min_points);
    polyfit_min_span_x_ = cfg.polyfit_min_span_x;
    polyfit_max_rms_ = cfg.polyfit_max_rms;
    single_lane_fallback_enable_ = cfg.single_lane_fallback_enable;
  }

  bool extract(
    const cv::Mat & mask,
    const std::vector<float> & lut_x,
    const std::vector<float> & lut_y,
    std::vector<cv::Point2f> & centerline_out,
    LaneCenterlineMetrics & metrics,
    LaneCenterlineDebugInfo * debug_info = nullptr) const
  {
    centerline_out.clear();
    metrics = LaneCenterlineMetrics{};
    if (debug_info != nullptr) {
      *debug_info = LaneCenterlineDebugInfo{};
    }

    if (!enabled_) {
      metrics.invalid_reason = "centerline_filter disabled";
      return false;
    }
    if (mask.empty() || mask.type() != CV_8UC1) {
      metrics.invalid_reason = "invalid mask input";
      return false;
    }
    if (static_cast<int>(lut_x.size()) != mask.rows || static_cast<int>(lut_y.size()) != mask.cols) {
      metrics.invalid_reason = "lut size mismatch";
      return false;
    }

    const int image_center = mask.cols / 2;
    PixelTrackResult left_track;
    PixelTrackResult right_track;
    find_histogram_peaks(mask, image_center, left_track, right_track);

    if (!left_track.base_valid && !right_track.base_valid) {
      metrics.invalid_reason = "no histogram base peaks";
      return false;
    }

    run_sliding_window(mask, left_track);
    run_sliding_window(mask, right_track);

    std::vector<cv::Point2f> left_metric_points;
    std::vector<cv::Point2f> right_metric_points;
    convert_pixels_to_metric(left_track.pixel_points, lut_x, lut_y, left_metric_points);
    convert_pixels_to_metric(right_track.pixel_points, lut_x, lut_y, right_metric_points);

    QuadraticFit left_fit;
    QuadraticFit right_fit;
    fit_quadratic(left_metric_points, left_fit);
    fit_quadratic(right_metric_points, right_fit);

    std::vector<cv::Point2f> left_window_centers;
    std::vector<cv::Point2f> right_window_centers;
    convert_window_centers_to_metric(left_track.window_centers_px, lut_x, lut_y, left_window_centers);
    convert_window_centers_to_metric(right_track.window_centers_px, lut_x, lut_y, right_window_centers);

    if (debug_info != nullptr) {
      debug_info->component_polylines.clear();
      if (!left_window_centers.empty()) {
        debug_info->component_polylines.push_back(left_window_centers);
      }
      if (!right_window_centers.empty()) {
        debug_info->component_polylines.push_back(right_window_centers);
      }
      sample_fit_curve(left_fit, debug_info->left_candidates);
      sample_fit_curve(right_fit, debug_info->right_candidates);
    }

    std::vector<cv::Point2f> provisional_centerline;
    std::size_t both_edge_samples = 0U;
    build_centerline(left_fit, right_fit, provisional_centerline, both_edge_samples);

    if (debug_info != nullptr) {
      debug_info->provisional_centerline = provisional_centerline;
    }

    if (provisional_centerline.empty()) {
      metrics.invalid_reason = "failed to build centerline from fitted lanes";
      return false;
    }

    detail::resample_polyline(provisional_centerline, resample_ds_, centerline_out);
    if (centerline_out.empty()) {
      centerline_out = provisional_centerline;
    }

    if (debug_info != nullptr) {
      debug_info->final_centerline = centerline_out;
    }

    metrics.num_points = centerline_out.size();
    if (centerline_out.size() >= 2U) {
      metrics.span_x =
        static_cast<double>(centerline_out.back().x) -
        static_cast<double>(centerline_out.front().x);
      for (std::size_t i = 1U; i < centerline_out.size(); ++i) {
        const double gap_x =
          static_cast<double>(centerline_out[i].x) -
          static_cast<double>(centerline_out[i - 1U].x);
        metrics.max_gap_x = std::max(metrics.max_gap_x, gap_x);
      }
    }

    metrics.both_edge_ratio =
      centerline_out.empty() ? 0.0 :
      static_cast<double>(both_edge_samples) /
      static_cast<double>(centerline_out.size());

    const double left_window_ratio =
      static_cast<double>(left_track.hit_windows) / static_cast<double>(sliding_window_count_);
    const double right_window_ratio =
      static_cast<double>(right_track.hit_windows) / static_cast<double>(sliding_window_count_);
    metrics.continuity_score = 0.5 * (left_window_ratio + right_window_ratio);

    const double lane_valid_score =
      (left_fit.valid ? 0.5 : 0.0) + (right_fit.valid ? 0.5 : 0.0);
    const double support_score = detail::clamp_unit(
      static_cast<double>(left_metric_points.size() + right_metric_points.size()) / 180.0);
    double fit_score = 0.0;
    int valid_fit_count = 0;
    if (left_fit.valid) {
      fit_score += detail::clamp_unit(1.0 - (left_fit.rms / polyfit_max_rms_));
      ++valid_fit_count;
    }
    if (right_fit.valid) {
      fit_score += detail::clamp_unit(1.0 - (right_fit.rms / polyfit_max_rms_));
      ++valid_fit_count;
    }
    if (valid_fit_count > 0) {
      fit_score /= static_cast<double>(valid_fit_count);
    }
    const double span_score = detail::clamp_unit(metrics.span_x / 0.35);
    const double peak_score = detail::clamp_unit(
      static_cast<double>(std::max(left_track.peak_value, right_track.peak_value)) / 40.0);

    metrics.confidence =
      0.30 * lane_valid_score +
      0.20 * support_score +
      0.20 * fit_score +
      0.20 * span_score +
      0.10 * peak_score;

    if ((left_fit.valid ^ right_fit.valid) != 0) {
      metrics.confidence *= 0.85;
    }

    if (metrics.num_points < static_cast<std::size_t>(min_centerline_points_)) {
      metrics.invalid_reason = "too few centerline points";
      return false;
    }
    if (metrics.span_x < min_centerline_span_x_) {
      metrics.invalid_reason = "centerline span_x too short";
      return false;
    }
    if (metrics.max_gap_x > max_centerline_gap_x_) {
      metrics.invalid_reason = "centerline max_gap_x too large";
      return false;
    }

    metrics.valid = true;
    metrics.invalid_reason.clear();
    return true;
  }

private:
  void find_histogram_peaks(
    const cv::Mat & mask,
    int image_center,
    PixelTrackResult & left_track,
    PixelTrackResult & right_track) const
  {
    const int start_row = std::clamp(
      static_cast<int>(std::floor(
        static_cast<double>(mask.rows) * (1.0 - histogram_lower_ratio_))),
      0,
      mask.rows - 1);

    std::vector<int> histogram(static_cast<std::size_t>(mask.cols), 0);
    for (int r = start_row; r < mask.rows; ++r) {
      const uint8_t * row_ptr = mask.ptr<uint8_t>(r);
      for (int c = 0; c < mask.cols; ++c) {
        histogram[static_cast<std::size_t>(c)] += (row_ptr[c] != 0U) ? 1 : 0;
      }
    }

    auto find_peak = [&histogram](int begin, int end, int & best_col, int & best_value) {
        best_col = begin;
        best_value = -1;
        for (int c = begin; c < end; ++c) {
          const int value = histogram[static_cast<std::size_t>(c)];
          if (value > best_value) {
            best_value = value;
            best_col = c;
          }
        }
      };

    find_peak(0, image_center, left_track.base_col, left_track.peak_value);
    find_peak(image_center, mask.cols, right_track.base_col, right_track.peak_value);
    left_track.base_valid = left_track.peak_value >= histogram_min_peak_value_;
    right_track.base_valid = right_track.peak_value >= histogram_min_peak_value_;
  }

  void run_sliding_window(const cv::Mat & mask, PixelTrackResult & track) const
  {
    track.pixel_points.clear();
    track.window_centers_px.clear();
    track.hit_windows = 0;

    if (!track.base_valid) {
      return;
    }

    const int window_height = std::max(1, mask.rows / sliding_window_count_);
    int current_center = track.base_col;
    int missed_windows = 0;

    for (int win = 0; win < sliding_window_count_; ++win) {
      const int row_high = mask.rows - win * window_height;
      const int row_low = std::max(0, row_high - window_height);
      const int col_low = std::max(0, current_center - sliding_window_margin_px_);
      const int col_high = std::min(mask.cols, current_center + sliding_window_margin_px_ + 1);

      double sum_col = 0.0;
      double sum_row = 0.0;
      int count = 0;

      for (int r = row_low; r < row_high; ++r) {
        const uint8_t * row_ptr = mask.ptr<uint8_t>(r);
        for (int c = col_low; c < col_high; ++c) {
          if (row_ptr[c] == 0U) {
            continue;
          }
          track.pixel_points.emplace_back(c, r);
          sum_col += static_cast<double>(c);
          sum_row += static_cast<double>(r);
          ++count;
        }
      }

      if (count > 0) {
        track.window_centers_px.emplace_back(
          static_cast<float>(sum_col / static_cast<double>(count)),
          static_cast<float>(sum_row / static_cast<double>(count)));
      }

      if (count >= sliding_window_minpix_) {
        current_center = static_cast<int>(std::lround(sum_col / static_cast<double>(count)));
        missed_windows = 0;
        ++track.hit_windows;
      } else {
        ++missed_windows;
        if (missed_windows > sliding_window_max_missed_) {
          continue;
        }
      }
    }
  }

  void convert_pixels_to_metric(
    const std::vector<cv::Point> & pixel_points,
    const std::vector<float> & lut_x,
    const std::vector<float> & lut_y,
    std::vector<cv::Point2f> & metric_points) const
  {
    metric_points.clear();
    metric_points.reserve(pixel_points.size());

    for (const auto & pixel : pixel_points) {
      if (pixel.y < 0 || pixel.y >= static_cast<int>(lut_x.size()) ||
        pixel.x < 0 || pixel.x >= static_cast<int>(lut_y.size()))
      {
        continue;
      }

      const float base_x = lut_x[static_cast<std::size_t>(pixel.y)] + static_cast<float>(cam_x_);
      if (base_x < static_cast<float>(x_filter_min_) || base_x > static_cast<float>(x_filter_max_)) {
        continue;
      }

      metric_points.emplace_back(base_x, lut_y[static_cast<std::size_t>(pixel.x)]);
    }

    std::sort(
      metric_points.begin(),
      metric_points.end(),
      [](const cv::Point2f & a, const cv::Point2f & b) {
        return a.x < b.x;
      });
  }

  void convert_window_centers_to_metric(
    const std::vector<cv::Point2f> & pixel_centers,
    const std::vector<float> & lut_x,
    const std::vector<float> & lut_y,
    std::vector<cv::Point2f> & metric_points) const
  {
    metric_points.clear();
    metric_points.reserve(pixel_centers.size());

    for (const auto & pixel : pixel_centers) {
      const int row = static_cast<int>(std::lround(pixel.y));
      const int col = static_cast<int>(std::lround(pixel.x));
      if (row < 0 || row >= static_cast<int>(lut_x.size()) ||
        col < 0 || col >= static_cast<int>(lut_y.size()))
      {
        continue;
      }

      const float base_x = lut_x[static_cast<std::size_t>(row)] + static_cast<float>(cam_x_);
      if (base_x < static_cast<float>(x_filter_min_) || base_x > static_cast<float>(x_filter_max_)) {
        continue;
      }

      metric_points.emplace_back(base_x, lut_y[static_cast<std::size_t>(col)]);
    }

    std::sort(
      metric_points.begin(),
      metric_points.end(),
      [](const cv::Point2f & a, const cv::Point2f & b) {
        return a.x < b.x;
      });
  }

  void fit_quadratic(const std::vector<cv::Point2f> & points, QuadraticFit & fit) const
  {
    fit = QuadraticFit{};
    if (points.size() < static_cast<std::size_t>(polyfit_min_points_)) {
      return;
    }

    const double min_x = static_cast<double>(points.front().x);
    const double max_x = static_cast<double>(points.back().x);
    const double span_x = max_x - min_x;
    if (span_x < polyfit_min_span_x_) {
      return;
    }

    cv::Mat A(static_cast<int>(points.size()), 3, CV_64F);
    cv::Mat B(static_cast<int>(points.size()), 1, CV_64F);
    for (std::size_t i = 0U; i < points.size(); ++i) {
      const double x = static_cast<double>(points[i].x);
      const double y = static_cast<double>(points[i].y);
      A.at<double>(static_cast<int>(i), 0) = x * x;
      A.at<double>(static_cast<int>(i), 1) = x;
      A.at<double>(static_cast<int>(i), 2) = 1.0;
      B.at<double>(static_cast<int>(i), 0) = y;
    }

    cv::Mat coeffs;
    if (!cv::solve(A, B, coeffs, cv::DECOMP_SVD)) {
      return;
    }

    fit.a = coeffs.at<double>(0, 0);
    fit.b = coeffs.at<double>(1, 0);
    fit.c = coeffs.at<double>(2, 0);
    fit.min_x = min_x;
    fit.max_x = max_x;
    fit.support_points = points.size();

    double sq_error_sum = 0.0;
    for (const auto & point : points) {
      const double x = static_cast<double>(point.x);
      const double y_est = fit.eval(x);
      const double residual = static_cast<double>(point.y) - y_est;
      sq_error_sum += residual * residual;
    }

    fit.rms = std::sqrt(sq_error_sum / static_cast<double>(points.size()));
    fit.valid = fit.rms <= polyfit_max_rms_;
  }

  void sample_fit_curve(const QuadraticFit & fit, std::vector<cv::Point2f> & out_curve) const
  {
    out_curve.clear();
    if (!fit.valid || fit.max_x <= fit.min_x) {
      return;
    }

    const double ds = std::max(0.01, resample_ds_);
    for (double x = fit.min_x; x <= fit.max_x + 1e-6; x += ds) {
      out_curve.emplace_back(
        static_cast<float>(x),
        static_cast<float>(fit.eval(x)));
    }
  }

  void build_centerline(
    const QuadraticFit & left_fit,
    const QuadraticFit & right_fit,
    std::vector<cv::Point2f> & centerline,
    std::size_t & both_edge_samples) const
  {
    centerline.clear();
    both_edge_samples = 0U;

    const double ds = std::max(0.01, resample_ds_);
    if (left_fit.valid && right_fit.valid) {
      const double sample_start = std::max(left_fit.min_x, right_fit.min_x);
      const double sample_end = std::min(left_fit.max_x, right_fit.max_x);

      if (sample_end > sample_start) {
        for (double x = sample_start; x <= sample_end + 1e-6; x += ds) {
          const double y_center = 0.5 * (left_fit.eval(x) + right_fit.eval(x));
          centerline.emplace_back(static_cast<float>(x), static_cast<float>(y_center));
          ++both_edge_samples;
        }
      }
    }

    if (!centerline.empty()) {
      return;
    }
    if (!single_lane_fallback_enable_) {
      return;
    }

    if (left_fit.valid) {
      for (double x = left_fit.min_x; x <= left_fit.max_x + 1e-6; x += ds) {
        centerline.emplace_back(
          static_cast<float>(x),
          static_cast<float>(left_fit.eval(x) - lane_half_width_));
      }
      return;
    }

    if (right_fit.valid) {
      for (double x = right_fit.min_x; x <= right_fit.max_x + 1e-6; x += ds) {
        centerline.emplace_back(
          static_cast<float>(x),
          static_cast<float>(right_fit.eval(x) + lane_half_width_));
      }
    }
  }

  bool enabled_{true};
  double cam_x_{-0.032};
  double lane_width_{0.35};
  double lane_half_width_{0.175};
  double x_filter_min_{0.10};
  double x_filter_max_{0.80};
  int min_centerline_points_{6};
  double min_centerline_span_x_{0.12};
  double max_centerline_gap_x_{0.20};
  double resample_ds_{0.02};
  double histogram_lower_ratio_{0.5};
  int histogram_min_peak_value_{15};
  int sliding_window_count_{9};
  int sliding_window_margin_px_{18};
  int sliding_window_minpix_{12};
  int sliding_window_max_missed_{2};
  int polyfit_min_points_{20};
  double polyfit_min_span_x_{0.12};
  double polyfit_max_rms_{0.05};
  bool single_lane_fallback_enable_{true};
};

}  // namespace ipm_lane_detection
