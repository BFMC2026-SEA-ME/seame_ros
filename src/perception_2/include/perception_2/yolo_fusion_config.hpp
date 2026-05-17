#pragma once

#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"

struct YoloFusionConfig
{
  std::string engine_path{"model/object.engine"};
  double score_threshold{0.7};
  double nms_threshold{0.45};
  int top_k{100};

  // std::string rgb_topic{"/d455f/d455f/color/image_raw/compressed"};
  // std::string depth_topic{"/d455f/d455f/aligned_depth_to_color/image_raw"};
  // std::string camera_info_topic{"/d455f/d455f/color/camera_info"};
  std::string rgb_topic{"/camera/color/image_raw/compressed"};
  std::string depth_topic{"/camera/aligned_depth_to_color/image_raw"};
  std::string camera_info_topic{"/camera/color/camera_info"};
  std::string detections_info_topic{"/yolo/detections_info"};
  std::string detections_msg_topic{"/yolo/detections"};
  std::string detections_map_topic{"/yolo/detections_map"};
  std::string detections_map_xy_topic{"/yolo/detections_map_xy"};
  bool publish_detections_msg{true};
  bool publish_detections_json{false};
  bool publish_detections_map{false};
  bool publish_detections_map_xy{false};
  double sync_tolerance_sec{0.05};
  int frame_buffer_size{4};
  int process_every_n_frames{2};

  std::string base_frame{"base_link"};
  std::string map_frame{"map"};
  bool use_tf_latest{true};
  bool publish_markers{false};
  std::string marker_topic{"/yolo/obstacle_markers"};
  bool publish_debug_image{false};
  std::string debug_image_topic{"/yolo/roi_debug"};

  double roi_ratio{0.25};
  int min_samples{30};
  std::unordered_map<int, int> class_min_samples;
  double depth_scale{0.001};
  double min_depth_m{0.05};
  double max_depth_m{3.0};
  std::string depth_repr_mode{"median"};
  double base_x_eps_m{0.06};
  int base_x_min_count{6};
  double base_x_min_ratio{0.15};
  double repr_exclude_bottom_v_ratio{0.05};
  double repr_min_v_ratio{0.35};
  double repr_max_v_ratio{0.92};
  bool use_base_link_filter{true};
  bool use_base_link_z_filter{true};
  double min_base_x_m{0.0};
  double max_base_x_m{3.0};
  double min_base_y_m{-1.0};
  double max_base_y_m{1.0};
  double min_base_z_m{-0.5};
  double max_base_z_m{1.5};

  double cam_height{0.2742};
  double cam_pitch{0.35482648842062802785};
  double cam_x{-0.032};
  double cam_y{0.0};
  double cam_z{0.24};

  bool enable_occlusion_mask{false};
  double rough_depth_roi_ratio{0.5};
  double rough_depth_lower_percentile{0.30};
  double mask_depth_margin_m{0.0};

  // Traffic light color classification (HSV-based) published per processed frame.
  // Default off so non-target launches do not collide with the legacy selector.
  bool publish_traffic_color{false};
  std::string traffic_color_topic{"/traffic_color_perception"};
  int traffic_light_class_id{9};
  int traffic_color_min_box_px{15};
  double traffic_color_inner_crop_ratio{0.8};
  double traffic_color_score_threshold{12.0};
};

YoloFusionConfig load_yolo_fusion_config(rclcpp::Node & node);
