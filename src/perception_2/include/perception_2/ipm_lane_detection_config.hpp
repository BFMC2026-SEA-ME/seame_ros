#pragma once

#include <string>

#include "rclcpp/rclcpp.hpp"

namespace ipm_lane_detection
{

struct IpmLaneParams
{
  double lane_width{0.35};
  double cam_height{0.24};
  double cam_pitch{0.421149};
  double cam_x{-0.032};
  double cam_y{0.0};
  double cam_z{0.24};

  double x_min{0.2};
  double x_max{0.8};
  double y_min{-0.25};
  double y_max{0.25};

  int bev_width{240};
  int bev_height{180};

  double x_filter_min{0.1};
  double x_filter_max{0.8};

  double hsv_s_max{60.0};
  double hsv_v_min{200.0};
  int bgr_white_min{125};
  bool binary_use_clahe{true};
  double binary_clahe_clip_limit{2.0};
  int binary_clahe_grid_size{8};
  bool binary_use_white_mask{true};
  bool binary_use_sobel_x{true};
  int binary_sobel_thresh_min{30};
  int binary_sobel_thresh_max{255};
  bool binary_use_adaptive_threshold{true};
  int binary_adaptive_block_size{21};
  double binary_adaptive_c{-5.0};
  int binary_morph_close_kernel{5};
  int binary_morph_open_kernel{3};
  int binary_vertical_emphasis_kernel_rows{9};

  int downsample_stride{4};
  int target_points{200};
  int morph_kernel_size{3};

  bool enable_pre_mask{true};
  double pre_mask_top_ratio{0.25};
  bool enable_ego_roi_mask{false};
  double ego_roi_x_min{0.17};
  double ego_roi_x_max{0.30};
  double ego_roi_y_min{-0.10};
  double ego_roi_y_max{0.10};

  bool publish_centerline{true};
  std::string centerline_topic{"/center_line_points"};
  std::string centerline_path_topic{"/center_line_path"};
  std::string centerline_meta_topic{"/center_line_meta"};
  bool centerline_filter{true};
  double lane_edge_min{0.08};
  double lane_edge_max{0.20};
  double x_bin_size{0.03};
  bool centerline_require_both{false};
  bool centerline_track{true};
  double centerline_track_y_window{0.18};
  bool centerline_use_lower_half{false};
  int min_centerline_points{6};
  double min_centerline_span_x{0.12};
  double max_centerline_gap_x{0.20};
  double centerline_resample_ds{0.02};
  int centerline_component_min_pixels{8};
  double centerline_component_min_span_x{0.02};
  double centerline_anchor_max_x{0.36};
  double centerline_anchor_min_span_x{0.02};
  double centerline_branch_link_max_gap_x{0.18};
  double centerline_branch_link_max_gap_y{0.16};
  double centerline_branch_link_max_heading_delta{1.00};
  double centerline_pair_width_tolerance{0.12};
  bool centerline_far_single_edge_allowed{false};
  bool centerline_reject_transverse_markings{true};
  double centerline_max_component_span_y{0.14};
  double centerline_max_abs_heading_deg{50.0};
  double centerline_transverse_min_span_y{0.18};
  double centerline_transverse_max_span_x{0.10};
  bool centerline_bridge_enable{true};
  int centerline_bridge_kernel_cols{3};
  int centerline_bridge_kernel_rows{13};
  int centerline_bridge_iterations{1};
  double histogram_lower_ratio{0.5};
  int histogram_min_peak_value{15};
  int sliding_window_count{9};
  int sliding_window_margin_px{18};
  int sliding_window_minpix{12};
  int sliding_window_max_missed{2};
  int polyfit_min_points{20};
  double polyfit_min_span_x{0.12};
  double polyfit_max_rms{0.05};
  bool single_lane_fallback_enable{true};

  bool publish_debug_image{true};
  // std::string camera_info_topic{"/d455f/d455f/color/camera_info"};
  // std::string image_topic{"/d455f/d455f/color/image_raw"};
  std::string camera_info_topic{"/camera/color/camera_info"};
  std::string image_topic{"/camera/color/image_raw"};
  std::string compressed_image_topic{"/camera/color/image_raw/compressed"};
  std::string lane_points_topic{"/lane_points_base"};
  std::string debug_bev_topic{"/debug/bev_image"};
  std::string output_frame{"base_link"};
};

bool validate_ipm_lane_params(const IpmLaneParams & cfg, std::string & reason);

IpmLaneParams load_ipm_lane_params(rclcpp::Node & node);

}  // namespace ipm_lane_detection
