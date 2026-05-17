#include "perception_2/yolo_fusion_config.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <sstream>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace
{

std::string trim_copy(const std::string & s)
{
  size_t start = 0;
  while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
    ++start;
  }
  size_t end = s.size();
  while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
    --end;
  }
  return s.substr(start, end - start);
}

std::unordered_map<int, int> parse_min_samples_by_class(const std::string & raw)
{
  std::unordered_map<int, int> out;
  if (raw.empty()) {
    return out;
  }

  std::stringstream ss(raw);
  std::string token;
  while (std::getline(ss, token, ',')) {
    token = trim_copy(token);
    if (token.empty()) {
      continue;
    }
    const size_t sep = token.find(':');
    if (sep == std::string::npos) {
      continue;
    }
    try {
      int id = std::stoi(trim_copy(token.substr(0, sep)));
      int val = std::stoi(trim_copy(token.substr(sep + 1)));
      if (val > 0) {
        out[id] = val;
      }
    } catch (...) {
    }
  }

  return out;
}

std::string normalize_depth_repr_mode(std::string mode)
{
  std::transform(
    mode.begin(), mode.end(), mode.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});

  if (mode == "median" || mode == "repeated_min" || mode == "base_x_repeated_min") {
    return mode;
  }
  return "median";
}

std::string resolve_package_relative_path(const std::string & raw_path)
{
  const std::string path = trim_copy(raw_path);
  if (path.empty() || path.front() == '/') {
    return path;
  }
  return ament_index_cpp::get_package_share_directory("perception_2") + "/" + path;
}

}  // namespace

YoloFusionConfig load_yolo_fusion_config(rclcpp::Node & node)
{
  YoloFusionConfig cfg;

  cfg.engine_path = node.declare_parameter<std::string>("engine_path", cfg.engine_path);
  if (cfg.engine_path.empty()) {
    if (const char * engine_path_env = std::getenv("MODEL_ENGINE_PATH")) {
      cfg.engine_path = engine_path_env;
    }
  }
  cfg.engine_path = resolve_package_relative_path(cfg.engine_path);
  cfg.score_threshold = node.declare_parameter<double>("score_threshold", cfg.score_threshold);
  cfg.nms_threshold = node.declare_parameter<double>("nms_threshold", cfg.nms_threshold);
  cfg.top_k = node.declare_parameter<int>("top_k", cfg.top_k);

  cfg.rgb_topic = node.declare_parameter<std::string>("rgb_topic", cfg.rgb_topic);
  cfg.depth_topic = node.declare_parameter<std::string>("depth_topic", cfg.depth_topic);
  cfg.camera_info_topic =
    node.declare_parameter<std::string>("camera_info_topic", cfg.camera_info_topic);
  cfg.detections_info_topic =
    node.declare_parameter<std::string>("detections_info_topic", cfg.detections_info_topic);
  cfg.detections_msg_topic =
    node.declare_parameter<std::string>("detections_msg_topic", cfg.detections_msg_topic);
  cfg.detections_map_topic =
    node.declare_parameter<std::string>("detections_map_topic", cfg.detections_map_topic);
  cfg.detections_map_xy_topic =
    node.declare_parameter<std::string>("detections_map_xy_topic", cfg.detections_map_xy_topic);
  cfg.publish_detections_msg =
    node.declare_parameter<bool>("publish_detections_msg", cfg.publish_detections_msg);
  cfg.publish_detections_json =
    node.declare_parameter<bool>("publish_detections_json", cfg.publish_detections_json);
  cfg.publish_detections_map =
    node.declare_parameter<bool>("publish_detections_map", cfg.publish_detections_map);
  cfg.publish_detections_map_xy =
    node.declare_parameter<bool>("publish_detections_map_xy", cfg.publish_detections_map_xy);
  cfg.sync_tolerance_sec =
    node.declare_parameter<double>("sync_tolerance_sec", cfg.sync_tolerance_sec);
  cfg.frame_buffer_size =
    node.declare_parameter<int>("frame_buffer_size", cfg.frame_buffer_size);
  const auto process_every_n_frames =
    node.declare_parameter<int64_t>("process_every_n_frames", cfg.process_every_n_frames);
  cfg.process_every_n_frames = std::max(1, static_cast<int>(process_every_n_frames));

  cfg.base_frame = node.declare_parameter<std::string>("base_frame", cfg.base_frame);
  cfg.map_frame = node.declare_parameter<std::string>("map_frame", cfg.map_frame);
  cfg.use_tf_latest = node.declare_parameter<bool>("use_tf_latest", cfg.use_tf_latest);
  cfg.publish_markers = node.declare_parameter<bool>("publish_markers", cfg.publish_markers);
  cfg.marker_topic = node.declare_parameter<std::string>("marker_topic", cfg.marker_topic);
  cfg.publish_debug_image =
    node.declare_parameter<bool>("publish_debug_image", cfg.publish_debug_image);
  cfg.debug_image_topic =
    node.declare_parameter<std::string>("debug_image_topic", cfg.debug_image_topic);

  cfg.roi_ratio = node.declare_parameter<double>("roi_ratio", cfg.roi_ratio);
  cfg.min_samples = node.declare_parameter<int>("min_samples", cfg.min_samples);
  std::string min_samples_raw = node.declare_parameter<std::string>("min_samples_by_class", "");
  cfg.depth_scale = node.declare_parameter<double>("depth_scale", cfg.depth_scale);
  cfg.min_depth_m = node.declare_parameter<double>("min_depth_m", cfg.min_depth_m);
  cfg.max_depth_m = node.declare_parameter<double>("max_depth_m", cfg.max_depth_m);
  cfg.depth_repr_mode = node.declare_parameter<std::string>("depth_repr_mode", cfg.depth_repr_mode);
  cfg.base_x_eps_m = node.declare_parameter<double>("base_x_eps_m", cfg.base_x_eps_m);
  cfg.base_x_min_count = node.declare_parameter<int>("base_x_min_count", cfg.base_x_min_count);
  cfg.base_x_min_ratio = node.declare_parameter<double>("base_x_min_ratio", cfg.base_x_min_ratio);
  cfg.repr_exclude_bottom_v_ratio = node.declare_parameter<double>(
    "repr_exclude_bottom_v_ratio", cfg.repr_exclude_bottom_v_ratio);
  cfg.repr_min_v_ratio = node.declare_parameter<double>("repr_min_v_ratio", cfg.repr_min_v_ratio);
  cfg.repr_max_v_ratio = node.declare_parameter<double>("repr_max_v_ratio", cfg.repr_max_v_ratio);
  cfg.use_base_link_filter =
    node.declare_parameter<bool>("use_base_link_filter", cfg.use_base_link_filter);
  cfg.use_base_link_z_filter =
    node.declare_parameter<bool>("use_base_link_z_filter", cfg.use_base_link_z_filter);
  cfg.min_base_x_m = node.declare_parameter<double>("min_base_x_m", cfg.min_base_x_m);
  cfg.max_base_x_m = node.declare_parameter<double>("max_base_x_m", cfg.max_base_x_m);
  cfg.min_base_y_m = node.declare_parameter<double>("min_base_y_m", cfg.min_base_y_m);
  cfg.max_base_y_m = node.declare_parameter<double>("max_base_y_m", cfg.max_base_y_m);
  cfg.min_base_z_m = node.declare_parameter<double>("min_base_z_m", cfg.min_base_z_m);
  cfg.max_base_z_m = node.declare_parameter<double>("max_base_z_m", cfg.max_base_z_m);

  cfg.cam_height = node.declare_parameter<double>("cam_height", cfg.cam_height);
  cfg.cam_pitch = node.declare_parameter<double>("cam_pitch", cfg.cam_pitch);
  cfg.cam_x = node.declare_parameter<double>("cam_x", cfg.cam_x);
  cfg.cam_y = node.declare_parameter<double>("cam_y", cfg.cam_y);
  cfg.cam_z = node.declare_parameter<double>("cam_z", cfg.cam_z);

  cfg.enable_occlusion_mask = node.declare_parameter<bool>(
    "enable_occlusion_mask", cfg.enable_occlusion_mask);
  cfg.rough_depth_roi_ratio = node.declare_parameter<double>(
    "rough_depth_roi_ratio", cfg.rough_depth_roi_ratio);
  cfg.rough_depth_lower_percentile = node.declare_parameter<double>(
    "rough_depth_lower_percentile", cfg.rough_depth_lower_percentile);
  cfg.mask_depth_margin_m = node.declare_parameter<double>(
    "mask_depth_margin_m", cfg.mask_depth_margin_m);

  cfg.publish_traffic_color = node.declare_parameter<bool>(
    "publish_traffic_color", cfg.publish_traffic_color);
  cfg.traffic_color_topic = node.declare_parameter<std::string>(
    "traffic_color_topic", cfg.traffic_color_topic);
  cfg.traffic_light_class_id = node.declare_parameter<int>(
    "traffic_light_class_id", cfg.traffic_light_class_id);
  cfg.traffic_color_min_box_px = node.declare_parameter<int>(
    "traffic_color_min_box_px", cfg.traffic_color_min_box_px);
  cfg.traffic_color_inner_crop_ratio = node.declare_parameter<double>(
    "traffic_color_inner_crop_ratio", cfg.traffic_color_inner_crop_ratio);
  cfg.traffic_color_score_threshold = node.declare_parameter<double>(
    "traffic_color_score_threshold", cfg.traffic_color_score_threshold);

  cfg.class_min_samples = parse_min_samples_by_class(min_samples_raw);
  cfg.depth_repr_mode = normalize_depth_repr_mode(cfg.depth_repr_mode);
  cfg.base_x_eps_m = std::max(0.0, cfg.base_x_eps_m);
  cfg.base_x_min_count = std::max(1, cfg.base_x_min_count);
  cfg.base_x_min_ratio = std::clamp(cfg.base_x_min_ratio, 0.0, 1.0);
  cfg.repr_exclude_bottom_v_ratio = std::clamp(cfg.repr_exclude_bottom_v_ratio, 0.0, 0.99);
  cfg.repr_min_v_ratio = std::clamp(cfg.repr_min_v_ratio, 0.0, 1.0);
  cfg.repr_max_v_ratio = std::clamp(cfg.repr_max_v_ratio, 0.0, 1.0);
  if (cfg.repr_min_v_ratio >= cfg.repr_max_v_ratio) {
    cfg.repr_min_v_ratio = 0.0;
    cfg.repr_max_v_ratio = 1.0;
  }
  cfg.rough_depth_roi_ratio = std::clamp(cfg.rough_depth_roi_ratio, 0.1, 1.0);
  cfg.rough_depth_lower_percentile = std::clamp(cfg.rough_depth_lower_percentile, 0.05, 0.95);
  cfg.mask_depth_margin_m = std::max(0.0, cfg.mask_depth_margin_m);

  cfg.traffic_color_min_box_px = std::max(1, cfg.traffic_color_min_box_px);
  cfg.traffic_color_inner_crop_ratio =
    std::clamp(cfg.traffic_color_inner_crop_ratio, 0.1, 1.0);
  cfg.traffic_color_score_threshold = std::max(0.0, cfg.traffic_color_score_threshold);
  return cfg;
}
