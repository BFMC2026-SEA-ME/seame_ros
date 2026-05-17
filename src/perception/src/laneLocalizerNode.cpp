#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "yaml-cpp/yaml.h"
#include <opencv2/opencv.hpp>

using std::placeholders::_1;

// -----------------------------------------------------------------------------
// laneLocalizerNode.cpp (Particle Filter lane localizer)
//
// Subscriptions:
//  - /map (nav_msgs::msg::OccupancyGrid)
//  - odom_topic (nav_msgs::msg::Odometry)              [param: odom_topic]
//  - lane_center_topic (sensor_msgs::msg::PointCloud2) [param: lane_center_topic]
//  - global_path_topic (nav_msgs::msg::Path)           [param: global_path_topic]
//  - gps_topic (geometry_msgs::msg::PoseWithCovarianceStamped, optional)
//
// Publications:
//  - global_pose_stamped_topic (geometry_msgs::msg::PoseStamped)
//  - /lane_pf_particles (geometry_msgs::msg::PoseArray)
//  - map->odom TF (optional, publish_map_odom_tf=true)
//
// Main 기능:
//  - 차선 포인트와 odom을 사용한 PF 기반 map-odom 정렬 및 global pose 추정
//  - 경로 근접 필터/게이트로 파티클 가중치 보정 및 드리프트 억제

// cmh 추가 기능 --> lane detection 기반의 local path 주행 까지 고려해서,
// lane 너무 적으면 map->odom 점프로 판단하고 업데이트 안하게 막아둠
// -----------------------------------------------------------------------------

// pf localizer 

namespace
{
double normalize_angle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

double quat_to_yaw(const geometry_msgs::msg::Quaternion &q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

bool looks_like_lane_pf_config_node(const YAML::Node &node)
{
  return node && node.IsMap() && (
    node["num_particles"] || node["odom_topic"] || node["lane_center_topic"] ||
    node["global_path_topic"] || node["publish_map_odom_tf"]);
}

YAML::Node find_lane_pf_config_node(const YAML::Node &node)
{
  if (!node || !node.IsMap()) {
    return YAML::Node();
  }
  if (looks_like_lane_pf_config_node(node)) {
    return node;
  }

  constexpr std::array<const char *, 6> preferred_keys{{
    "ros__parameters",
    "LanePFLocalizer",
    "pf_localizer",
    "new_lane_pf_localizer_nomod",
    "lane_pf_localizer",
    "LanePF",
  }};

  for (const auto *key : preferred_keys) {
    const YAML::Node child = node[key];
    if (!child) {
      continue;
    }
    const YAML::Node found = find_lane_pf_config_node(child);
    if (found) {
      return found;
    }
  }

  for (const auto &entry : node) {
    const YAML::Node found = find_lane_pf_config_node(entry.second);
    if (found) {
      return found;
    }
  }

  return YAML::Node();
}

std::string default_lane_pf_config_file_path()
{
  namespace fs = std::filesystem;

  const fs::path source_path(__FILE__);
  const fs::path source_candidate =
    source_path.parent_path().parent_path().parent_path() / "Params" / "LanePF.yaml";
  std::ifstream source_stream(source_candidate);
  if (source_stream.good()) {
    return source_candidate.string();
  }

  const fs::path repo_candidate = fs::path("src") / "Params" / "LanePF.yaml";
  std::ifstream repo_stream(repo_candidate);
  if (repo_stream.good()) {
    return repo_candidate.string();
  }

  try {
    return ament_index_cpp::get_package_share_directory("perception") + "/config/LanePF.yaml";
  } catch (const std::exception &) {
    return repo_candidate.string();
  }
}

template<typename T>
void assign_yaml_if_present(const YAML::Node &node, const char *key, T &value)
{
  const YAML::Node yaml_value = node[key];
  if (yaml_value) {
    value = yaml_value.as<T>();
  }
}
}  // namespace

struct LanePFConfig
{
  int num_particles = 700;
  std::string odom_topic = "/odometry/filtered";
  std::string lane_center_topic = "/lane_points_base";
  std::string global_pose_stamped_topic = "/global_pose";
  bool publish_visual_debug_topics = true;
  bool use_gps = false;
  std::string gps_topic = "/gps";
  double gps_position_sigma_m = 0.25;
  double gps_position_mix = 0.45;
  double gps_future_tolerance_s = 0.10;
  double gps_replay_lag_s = 0.75;
  double gps_relocalize_dist_m = 0.80;
  int gps_relocalize_required_updates = 2;
  double gps_relocalize_cooldown_s = 1.0;
  double gps_drift_guard_dist_m = 0.60;
  int gps_drift_guard_required_updates = 2;
  double gps_drift_guard_cooldown_s = 0.25;
  double gps_lane_hop_lateral_dist_m = 0.22;
  double gps_lane_hop_longitudinal_gate_m = 0.55;
  int gps_lane_hop_required_updates = 1;
  double gps_lane_hop_cooldown_s = 0.20;
  double gps_lane_hop_soft_reseed_fraction = 0.10;
  double gps_lane_hop_soft_reseed_sigma_m = 0.12;
  double gps_lane_hop_soft_reseed_yaw_sigma_deg = 8.0;
  double gps_lane_hop_soft_reseed_prior_mix = 0.92;
  bool gps_lane_hop_reset_stabilized_pose = true;
  double gps_soft_reseed_fraction = 0.30;
  double gps_soft_reseed_sigma_m = 0.20;
  double gps_soft_reseed_yaw_sigma_deg = 12.0;
  double gps_soft_reseed_prior_mix = 0.85;
  double gps_recovery_hold_s = 1.00;
  double gps_recovery_prior_sigma_m = 0.18;
  double gps_recovery_prior_mix = 0.90;

  double motion_xy_noise = 0.0025;
  double motion_yaw_noise_deg = 0.6;
  double motion_xy_noise_base = 0.0025;
  double motion_xy_noise_per_meter = 0.010;
  double motion_xy_noise_per_rad = 0.008;
  double motion_yaw_noise_deg_base = 0.6;
  double motion_yaw_noise_deg_per_meter = 1.0;
  double motion_yaw_noise_deg_per_rad = 4.0;
  double init_sigma_xy = 0.05;
  double init_sigma_yaw_deg = 180.0;

  int max_lane_points = 80;
  double lane_point_min_forward_x = 0.15;
  double lane_point_max_forward_x = 1.80;
  double lane_point_max_abs_lateral_y = 0.80;

  // 정지선 분리 매칭 파라미터
  std::string stopline_mask_path = "";         // stopline_mask.png 경로
  double stopline_likelihood_sigma = 0.04;     // 정지선 map gaussian sigma [m]
  double stopline_likelihood_gain = 9.0;       // 정지선 weight gain
  int max_stopline_points = 30;
  double stopline_point_min_forward_x = 0.1;
  double stopline_point_max_forward_x = 1.5;
  double stopline_point_max_abs_lateral_y = 0.28;
  // 정지선 path corridor gate: path 밖 파티클은 stopline score 이득 미적용
  double stopline_path_corridor_m = 0.22;    // path 기준 허용 횡방향 거리 [m]
  double stopline_path_yaw_deg    = 30.0;    // path yaw 대비 허용 편차 [deg]
  // path 전방 정지선 기대 게이트: 내 경로 전방에 정지선이 없으면 stopline 업데이트 스킵
  // 옆차선 정지선이 보여도 내 경로에 없으면 PF에 영향 안 줌
  bool   stopline_use_path_lookahead  = false;
  double stopline_path_lookahead_m    = 1.5;

  // 부분 정지선 필터: x 방향으로 밀집된 클러스터 중
  // 한쪽 y방향만 있는 경우(부분 정지선)를 제거한다.
  bool filter_partial_stoplines = false;
  double stopline_x_bin_width = 0.08;      // x 클러스터 폭 [m]
  int stopline_min_cluster_points = 6;     // 정지선 클러스터 최소 포인트 수
  double stopline_symmetry_y_threshold = 0.05;  // 양쪽으로 인정할 최소 |y| [m]

  int occ_high = 70;
  int occ_mid = 30;
  int max_worker_threads = 4;
  double likelihood_sigma = 0.035;
  double likelihood_gain = 5.0;

  bool reset_on_weight_collapse = false;
  std::string init_mode = "odom";
  bool init_allow_unknown = true;

  std::string tf_parent_frame = "map";
  std::string tf_child_frame = "odom";
  bool publish_map_odom_tf = true;
  double map_odom_smoothing_gain = 0.22;
  double map_odom_xy_smoothing_gain = 0.22;
  double map_odom_yaw_smoothing_gain = 0.10;
  double max_map_odom_xy_rate_mps = 1.0;
  double max_map_odom_yaw_step_deg = 3.0;
  double map_odom_xy_coast_gain = 0.12;
  double map_odom_yaw_coast_gain = 0.18;

  // Dominant cluster pose estimation:
  // - Use particles near MAP (distance/yaw gate) and compute weighted mean.
  // - This avoids averaging across separated modes.
  double pose_gate_dist_m = 0.40;
  double pose_gate_yaw_deg = 25.0;
  double jump_dist_thresh_m = 0.8;
  double jump_yaw_thresh_deg = 45.0;
  double max_pose_speed_mps = 1.20;
  double max_pose_yaw_rate_deg_s = 100.0;
  int relocalize_required_frames = 5;
  double ema_alpha_min = 0.18;
  double ema_alpha_max = 0.55;

  // Keep estimated pose close to planned global path.
  bool use_path_proximity_filter = false;
  std::string global_path_topic = "/global_path";
  double path_soft_gate_dist_m = 0.45;
  double path_hard_gate_dist_m = 1.10;
  double path_pull_gain = 0.45;
  bool use_path_yaw_prior = false;
  double path_yaw_gain = 0.35;
  bool use_odom_yaw_prior = true;
  double odom_yaw_prior_sigma_deg = 8.0;
  double odom_yaw_prior_mix = 0.35;
  bool use_path_start_init_map_odom = true;
  double path_start_init_x_offset = 0.0; // 경로 시작점이 차량보다 앞에 있으면 초기화 실패할 수 있어서, 약간 뒤로 시작점 잡는 옵션
  double path_start_init_y_offset = 0.0; 
  double path_start_init_yaw_offset = 0.0;
  bool use_path_prior = false;
  double path_prior_sigma_m = 0.12;
  double path_prior_mix_base = 0.30;
  double path_prior_uncertainty_gain = 0.60;
  int path_downsample_stride = 3;
  int path_local_search_window = 220;
  double path_local_failover_dist_m = 1.00;
  double match_score_bad_thresh = 0.18;
  double match_score_good_thresh = 0.45;
  double match_inlier_score_thresh = 0.35;
  double match_inlier_ratio_bad_thresh = 0.25;
  double match_inlier_ratio_good_thresh = 0.55;
  int match_forward_bins = 4;
  double match_forward_weight_gain = 0.60;
  double match_forward_coverage_bad_thresh = 0.20;
  double match_forward_coverage_good_thresh = 0.75;
  bool reject_bad_lane_updates = false;
  double lane_update_reject_min_pre_match_confidence = 0.45;
  double lane_update_reject_match_confidence_thresh = 0.18;
  double lane_update_reject_required_drop = 0.18;
  double lane_update_reject_path_dist_increase_m = 0.12;
  double match_confidence_min_for_tf_update = 0.30;
  double match_confidence_min_for_jump_accept = 0.40;
  bool use_low_confidence_path_recovery = false;
  double low_confidence_path_recovery_match_confidence_max = 0.25;
  double low_confidence_path_recovery_min_path_dist_m = 0.18;
  int low_confidence_path_recovery_required_frames = 3;
  double low_confidence_path_recovery_prior_sigma_m = 0.18;
  double low_confidence_path_recovery_prior_mix = 0.12;

  // cmh -> 추가된 파라미터
  // --- Gate parameters for map->odom update ---
  double lane_fresh_timeout_s = 0.12;
  int    lane_min_points_for_update = 15;
  int    lane_min_points_for_yaw_update = 0;
  double dominance_thresh = 0.10;
  double cluster_mass_thresh = 0.65;
  double cluster_rms_thresh_m = 0.16;
  bool suppress_unreliable_pose_jumps = true;
  double stabilized_pose_jump_dist_m = 0.18;
  double stabilized_pose_jump_yaw_deg = 20.0;
  int pose_jump_accept_min_lane_points = 0;
  double pose_jump_accept_dominance_thresh = 0.18;
  double pose_jump_accept_cluster_mass_thresh = 0.72;
  bool block_backward_right_xy_update = true;
  double backward_right_block_min_backward_m = 0.035;
  double backward_right_block_min_right_m = 0.035;
  double backward_right_block_release_match_confidence = 0.82;
  double backward_right_block_release_score = 0.85;
  double backward_right_block_release_inlier = 0.90;
  bool debug = false;                     // 디버그 로그 출력 여부
};

LanePFConfig load_lane_pf_config(std::string &config_path)
{
  LanePFConfig cfg;
  config_path = default_lane_pf_config_file_path();
  YAML::Node node;
  bool has_motion_xy_noise = false;
  bool has_motion_xy_noise_base = false;
  bool has_motion_yaw_noise_deg = false;
  bool has_motion_yaw_noise_deg_base = false;
  bool has_map_odom_smoothing_gain = false;
  bool has_map_odom_xy_smoothing_gain = false;
  bool has_map_odom_yaw_smoothing_gain = false;

  try {
    const YAML::Node root = YAML::LoadFile(config_path);
    node = find_lane_pf_config_node(root);
    if (!node) {
      throw std::runtime_error("no LanePF config block found");
    }

    has_motion_xy_noise = static_cast<bool>(node["motion_xy_noise"]);
    has_motion_xy_noise_base = static_cast<bool>(node["motion_xy_noise_base"]);
    has_motion_yaw_noise_deg = static_cast<bool>(node["motion_yaw_noise_deg"]);
    has_motion_yaw_noise_deg_base = static_cast<bool>(node["motion_yaw_noise_deg_base"]);
    has_map_odom_smoothing_gain = static_cast<bool>(node["map_odom_smoothing_gain"]);
    has_map_odom_xy_smoothing_gain = static_cast<bool>(node["map_odom_xy_smoothing_gain"]);
    has_map_odom_yaw_smoothing_gain = static_cast<bool>(node["map_odom_yaw_smoothing_gain"]);

    assign_yaml_if_present(node, "num_particles", cfg.num_particles);
    assign_yaml_if_present(node, "odom_topic", cfg.odom_topic);
    assign_yaml_if_present(node, "lane_center_topic", cfg.lane_center_topic);
    assign_yaml_if_present(
      node, "global_pose_stamped_topic", cfg.global_pose_stamped_topic);
    assign_yaml_if_present(
      node, "publish_visual_debug_topics", cfg.publish_visual_debug_topics);
    assign_yaml_if_present(node, "use_gps", cfg.use_gps);
    assign_yaml_if_present(node, "gps_topic", cfg.gps_topic);
    assign_yaml_if_present(node, "gps_position_sigma_m", cfg.gps_position_sigma_m);
    assign_yaml_if_present(node, "gps_position_mix", cfg.gps_position_mix);
    assign_yaml_if_present(node, "gps_future_tolerance_s", cfg.gps_future_tolerance_s);
    assign_yaml_if_present(node, "gps_replay_lag_s", cfg.gps_replay_lag_s);
    assign_yaml_if_present(node, "gps_relocalize_dist_m", cfg.gps_relocalize_dist_m);
    assign_yaml_if_present(
      node, "gps_relocalize_required_updates", cfg.gps_relocalize_required_updates);
    assign_yaml_if_present(
      node, "gps_relocalize_cooldown_s", cfg.gps_relocalize_cooldown_s);
    assign_yaml_if_present(node, "gps_drift_guard_dist_m", cfg.gps_drift_guard_dist_m);
    assign_yaml_if_present(
      node, "gps_drift_guard_required_updates", cfg.gps_drift_guard_required_updates);
    assign_yaml_if_present(
      node, "gps_drift_guard_cooldown_s", cfg.gps_drift_guard_cooldown_s);
    assign_yaml_if_present(
      node, "gps_lane_hop_lateral_dist_m", cfg.gps_lane_hop_lateral_dist_m);
    assign_yaml_if_present(
      node, "gps_lane_hop_longitudinal_gate_m", cfg.gps_lane_hop_longitudinal_gate_m);
    assign_yaml_if_present(
      node, "gps_lane_hop_required_updates", cfg.gps_lane_hop_required_updates);
    assign_yaml_if_present(
      node, "gps_lane_hop_cooldown_s", cfg.gps_lane_hop_cooldown_s);
    assign_yaml_if_present(
      node, "gps_lane_hop_soft_reseed_fraction", cfg.gps_lane_hop_soft_reseed_fraction);
    assign_yaml_if_present(
      node, "gps_lane_hop_soft_reseed_sigma_m", cfg.gps_lane_hop_soft_reseed_sigma_m);
    assign_yaml_if_present(
      node, "gps_lane_hop_soft_reseed_yaw_sigma_deg", cfg.gps_lane_hop_soft_reseed_yaw_sigma_deg);
    assign_yaml_if_present(
      node, "gps_lane_hop_soft_reseed_prior_mix", cfg.gps_lane_hop_soft_reseed_prior_mix);
    assign_yaml_if_present(
      node, "gps_lane_hop_reset_stabilized_pose", cfg.gps_lane_hop_reset_stabilized_pose);
    assign_yaml_if_present(node, "gps_soft_reseed_fraction", cfg.gps_soft_reseed_fraction);
    assign_yaml_if_present(node, "gps_soft_reseed_sigma_m", cfg.gps_soft_reseed_sigma_m);
    assign_yaml_if_present(
      node, "gps_soft_reseed_yaw_sigma_deg", cfg.gps_soft_reseed_yaw_sigma_deg);
    assign_yaml_if_present(node, "gps_soft_reseed_prior_mix", cfg.gps_soft_reseed_prior_mix);
    assign_yaml_if_present(node, "gps_recovery_hold_s", cfg.gps_recovery_hold_s);
    assign_yaml_if_present(
      node, "gps_recovery_prior_sigma_m", cfg.gps_recovery_prior_sigma_m);
    assign_yaml_if_present(node, "gps_recovery_prior_mix", cfg.gps_recovery_prior_mix);
    assign_yaml_if_present(node, "motion_xy_noise", cfg.motion_xy_noise);
    assign_yaml_if_present(node, "motion_yaw_noise_deg", cfg.motion_yaw_noise_deg);
    assign_yaml_if_present(node, "motion_xy_noise_base", cfg.motion_xy_noise_base);
    assign_yaml_if_present(node, "motion_xy_noise_per_meter", cfg.motion_xy_noise_per_meter);
    assign_yaml_if_present(node, "motion_xy_noise_per_rad", cfg.motion_xy_noise_per_rad);
    assign_yaml_if_present(node, "motion_yaw_noise_deg_base", cfg.motion_yaw_noise_deg_base);
    assign_yaml_if_present(
      node, "motion_yaw_noise_deg_per_meter", cfg.motion_yaw_noise_deg_per_meter);
    assign_yaml_if_present(
      node, "motion_yaw_noise_deg_per_rad", cfg.motion_yaw_noise_deg_per_rad);
    assign_yaml_if_present(node, "init_sigma_xy", cfg.init_sigma_xy);
    assign_yaml_if_present(node, "init_sigma_yaw_deg", cfg.init_sigma_yaw_deg);
    assign_yaml_if_present(node, "max_lane_points", cfg.max_lane_points);
    assign_yaml_if_present(
      node, "lane_point_min_forward_x", cfg.lane_point_min_forward_x);
    assign_yaml_if_present(
      node, "lane_point_max_forward_x", cfg.lane_point_max_forward_x);
    assign_yaml_if_present(
      node, "lane_point_max_abs_lateral_y", cfg.lane_point_max_abs_lateral_y);
    assign_yaml_if_present(node, "stopline_mask_path", cfg.stopline_mask_path);
    assign_yaml_if_present(node, "stopline_likelihood_sigma", cfg.stopline_likelihood_sigma);
    assign_yaml_if_present(node, "stopline_likelihood_gain", cfg.stopline_likelihood_gain);
    assign_yaml_if_present(node, "max_stopline_points", cfg.max_stopline_points);
    assign_yaml_if_present(node, "stopline_point_min_forward_x", cfg.stopline_point_min_forward_x);
    assign_yaml_if_present(node, "stopline_point_max_forward_x", cfg.stopline_point_max_forward_x);
    assign_yaml_if_present(
      node, "stopline_point_max_abs_lateral_y", cfg.stopline_point_max_abs_lateral_y);
    assign_yaml_if_present(node, "stopline_path_corridor_m", cfg.stopline_path_corridor_m);
    assign_yaml_if_present(node, "stopline_path_yaw_deg",    cfg.stopline_path_yaw_deg);
    assign_yaml_if_present(node, "stopline_use_path_lookahead", cfg.stopline_use_path_lookahead);
    assign_yaml_if_present(node, "stopline_path_lookahead_m",   cfg.stopline_path_lookahead_m);
    assign_yaml_if_present(node, "filter_partial_stoplines", cfg.filter_partial_stoplines);
    assign_yaml_if_present(node, "stopline_x_bin_width", cfg.stopline_x_bin_width);
    assign_yaml_if_present(node, "stopline_min_cluster_points", cfg.stopline_min_cluster_points);
    assign_yaml_if_present(
      node, "stopline_symmetry_y_threshold", cfg.stopline_symmetry_y_threshold);
    assign_yaml_if_present(node, "occ_high", cfg.occ_high);
    assign_yaml_if_present(node, "occ_mid", cfg.occ_mid);
    assign_yaml_if_present(node, "max_worker_threads", cfg.max_worker_threads);
    assign_yaml_if_present(node, "likelihood_sigma", cfg.likelihood_sigma);
    assign_yaml_if_present(node, "likelihood_gain", cfg.likelihood_gain);
    assign_yaml_if_present(
      node, "reset_on_weight_collapse", cfg.reset_on_weight_collapse);
    assign_yaml_if_present(node, "init_mode", cfg.init_mode);
    assign_yaml_if_present(node, "init_allow_unknown", cfg.init_allow_unknown);
    assign_yaml_if_present(node, "tf_parent_frame", cfg.tf_parent_frame);
    assign_yaml_if_present(node, "tf_child_frame", cfg.tf_child_frame);
    assign_yaml_if_present(node, "publish_map_odom_tf", cfg.publish_map_odom_tf);
    assign_yaml_if_present(node, "map_odom_smoothing_gain", cfg.map_odom_smoothing_gain);
    assign_yaml_if_present(
      node, "map_odom_xy_smoothing_gain", cfg.map_odom_xy_smoothing_gain);
    assign_yaml_if_present(
      node, "map_odom_yaw_smoothing_gain", cfg.map_odom_yaw_smoothing_gain);
    assign_yaml_if_present(node, "max_map_odom_xy_rate_mps", cfg.max_map_odom_xy_rate_mps);
    assign_yaml_if_present(node, "max_map_odom_yaw_step_deg", cfg.max_map_odom_yaw_step_deg);
    assign_yaml_if_present(node, "map_odom_xy_coast_gain", cfg.map_odom_xy_coast_gain);
    assign_yaml_if_present(node, "map_odom_yaw_coast_gain", cfg.map_odom_yaw_coast_gain);
    assign_yaml_if_present(node, "pose_gate_dist_m", cfg.pose_gate_dist_m);
    assign_yaml_if_present(node, "pose_gate_yaw_deg", cfg.pose_gate_yaw_deg);
    assign_yaml_if_present(node, "jump_dist_thresh_m", cfg.jump_dist_thresh_m);
    assign_yaml_if_present(node, "jump_yaw_thresh_deg", cfg.jump_yaw_thresh_deg);
    assign_yaml_if_present(node, "max_pose_speed_mps", cfg.max_pose_speed_mps);
    assign_yaml_if_present(node, "max_pose_yaw_rate_deg_s", cfg.max_pose_yaw_rate_deg_s);
    assign_yaml_if_present(node, "relocalize_required_frames", cfg.relocalize_required_frames);
    assign_yaml_if_present(node, "ema_alpha_min", cfg.ema_alpha_min);
    assign_yaml_if_present(node, "ema_alpha_max", cfg.ema_alpha_max);
    assign_yaml_if_present(node, "use_path_proximity_filter", cfg.use_path_proximity_filter);
    assign_yaml_if_present(node, "global_path_topic", cfg.global_path_topic);
    assign_yaml_if_present(node, "path_soft_gate_dist_m", cfg.path_soft_gate_dist_m);
    assign_yaml_if_present(node, "path_hard_gate_dist_m", cfg.path_hard_gate_dist_m);
    assign_yaml_if_present(node, "path_pull_gain", cfg.path_pull_gain);
    assign_yaml_if_present(node, "use_path_yaw_prior", cfg.use_path_yaw_prior);
    assign_yaml_if_present(node, "path_yaw_gain", cfg.path_yaw_gain);
    assign_yaml_if_present(node, "use_odom_yaw_prior", cfg.use_odom_yaw_prior);
    assign_yaml_if_present(node, "odom_yaw_prior_sigma_deg", cfg.odom_yaw_prior_sigma_deg);
    assign_yaml_if_present(node, "odom_yaw_prior_mix", cfg.odom_yaw_prior_mix);
    assign_yaml_if_present(
      node, "use_path_start_init_map_odom", cfg.use_path_start_init_map_odom);
    assign_yaml_if_present(node, "path_start_init_x_offset", cfg.path_start_init_x_offset);
    assign_yaml_if_present(node, "path_start_init_y_offset", cfg.path_start_init_y_offset);
    assign_yaml_if_present(node, "path_start_init_yaw_offset", cfg.path_start_init_yaw_offset);
    assign_yaml_if_present(node, "use_path_prior", cfg.use_path_prior);
    assign_yaml_if_present(node, "path_prior_sigma_m", cfg.path_prior_sigma_m);
    assign_yaml_if_present(node, "path_prior_mix_base", cfg.path_prior_mix_base);
    assign_yaml_if_present(
      node, "path_prior_uncertainty_gain", cfg.path_prior_uncertainty_gain);
    assign_yaml_if_present(node, "path_downsample_stride", cfg.path_downsample_stride);
    assign_yaml_if_present(node, "path_local_search_window", cfg.path_local_search_window);
    assign_yaml_if_present(node, "path_local_failover_dist_m", cfg.path_local_failover_dist_m);
    assign_yaml_if_present(node, "match_score_bad_thresh", cfg.match_score_bad_thresh);
    assign_yaml_if_present(node, "match_score_good_thresh", cfg.match_score_good_thresh);
    assign_yaml_if_present(node, "match_inlier_score_thresh", cfg.match_inlier_score_thresh);
    assign_yaml_if_present(
      node, "match_inlier_ratio_bad_thresh", cfg.match_inlier_ratio_bad_thresh);
    assign_yaml_if_present(
      node, "match_inlier_ratio_good_thresh", cfg.match_inlier_ratio_good_thresh);
    assign_yaml_if_present(node, "match_forward_bins", cfg.match_forward_bins);
    assign_yaml_if_present(node, "match_forward_weight_gain", cfg.match_forward_weight_gain);
    assign_yaml_if_present(
      node, "match_forward_coverage_bad_thresh", cfg.match_forward_coverage_bad_thresh);
    assign_yaml_if_present(
      node, "match_forward_coverage_good_thresh", cfg.match_forward_coverage_good_thresh);
    assign_yaml_if_present(node, "reject_bad_lane_updates", cfg.reject_bad_lane_updates);
    assign_yaml_if_present(
      node,
      "lane_update_reject_min_pre_match_confidence",
      cfg.lane_update_reject_min_pre_match_confidence);
    assign_yaml_if_present(
      node,
      "lane_update_reject_match_confidence_thresh",
      cfg.lane_update_reject_match_confidence_thresh);
    assign_yaml_if_present(
      node,
      "lane_update_reject_required_drop",
      cfg.lane_update_reject_required_drop);
    assign_yaml_if_present(
      node,
      "lane_update_reject_path_dist_increase_m",
      cfg.lane_update_reject_path_dist_increase_m);
    assign_yaml_if_present(
      node, "match_confidence_min_for_tf_update", cfg.match_confidence_min_for_tf_update);
    assign_yaml_if_present(
      node, "match_confidence_min_for_jump_accept", cfg.match_confidence_min_for_jump_accept);
    assign_yaml_if_present(
      node, "use_low_confidence_path_recovery", cfg.use_low_confidence_path_recovery);
    assign_yaml_if_present(
      node,
      "low_confidence_path_recovery_match_confidence_max",
      cfg.low_confidence_path_recovery_match_confidence_max);
    assign_yaml_if_present(
      node,
      "low_confidence_path_recovery_min_path_dist_m",
      cfg.low_confidence_path_recovery_min_path_dist_m);
    assign_yaml_if_present(
      node,
      "low_confidence_path_recovery_required_frames",
      cfg.low_confidence_path_recovery_required_frames);
    assign_yaml_if_present(
      node,
      "low_confidence_path_recovery_prior_sigma_m",
      cfg.low_confidence_path_recovery_prior_sigma_m);
    assign_yaml_if_present(
      node,
      "low_confidence_path_recovery_prior_mix",
      cfg.low_confidence_path_recovery_prior_mix);
    assign_yaml_if_present(node, "lane_fresh_timeout_s", cfg.lane_fresh_timeout_s);
    assign_yaml_if_present(
      node, "lane_min_points_for_update", cfg.lane_min_points_for_update);
    assign_yaml_if_present(
      node, "lane_min_points_for_yaw_update", cfg.lane_min_points_for_yaw_update);
    assign_yaml_if_present(node, "dominance_thresh", cfg.dominance_thresh);
    assign_yaml_if_present(node, "cluster_mass_thresh", cfg.cluster_mass_thresh);
    assign_yaml_if_present(node, "cluster_rms_thresh_m", cfg.cluster_rms_thresh_m);
    assign_yaml_if_present(
      node, "suppress_unreliable_pose_jumps", cfg.suppress_unreliable_pose_jumps);
    assign_yaml_if_present(
      node, "stabilized_pose_jump_dist_m", cfg.stabilized_pose_jump_dist_m);
    assign_yaml_if_present(
      node, "stabilized_pose_jump_yaw_deg", cfg.stabilized_pose_jump_yaw_deg);
    assign_yaml_if_present(
      node, "pose_jump_accept_min_lane_points", cfg.pose_jump_accept_min_lane_points);
    assign_yaml_if_present(
      node, "pose_jump_accept_dominance_thresh", cfg.pose_jump_accept_dominance_thresh);
    assign_yaml_if_present(
      node, "pose_jump_accept_cluster_mass_thresh", cfg.pose_jump_accept_cluster_mass_thresh);
    assign_yaml_if_present(
      node, "block_backward_right_xy_update", cfg.block_backward_right_xy_update);
    assign_yaml_if_present(
      node, "backward_right_block_min_backward_m",
      cfg.backward_right_block_min_backward_m);
    assign_yaml_if_present(
      node, "backward_right_block_min_right_m",
      cfg.backward_right_block_min_right_m);
    assign_yaml_if_present(
      node, "backward_right_block_release_match_confidence",
      cfg.backward_right_block_release_match_confidence);
    assign_yaml_if_present(
      node, "backward_right_block_release_score",
      cfg.backward_right_block_release_score);
    assign_yaml_if_present(
      node, "backward_right_block_release_inlier",
      cfg.backward_right_block_release_inlier);
    assign_yaml_if_present(node, "debug", cfg.debug);
  } catch (const YAML::Exception &e) {
    throw std::runtime_error(
      "failed to load LanePF config '" + config_path + "': " + e.what());
  } catch (const std::exception &e) {
    throw std::runtime_error(
      "failed to load LanePF config '" + config_path + "': " + e.what());
  }

  if (has_motion_xy_noise && !has_motion_xy_noise_base) {
    cfg.motion_xy_noise_base = cfg.motion_xy_noise;
  }
  if (has_motion_yaw_noise_deg && !has_motion_yaw_noise_deg_base) {
    cfg.motion_yaw_noise_deg_base = cfg.motion_yaw_noise_deg;
  }
  if (has_map_odom_smoothing_gain) {
    if (!has_map_odom_xy_smoothing_gain) {
      cfg.map_odom_xy_smoothing_gain = cfg.map_odom_smoothing_gain;
    }
    if (!has_map_odom_yaw_smoothing_gain) {
      cfg.map_odom_yaw_smoothing_gain = cfg.map_odom_smoothing_gain;
    }
  }

  if (cfg.num_particles <= 0) cfg.num_particles = 700;
  if (cfg.max_lane_points <= 0) cfg.max_lane_points = 80;
  if (cfg.max_worker_threads <= 0) cfg.max_worker_threads = 1;
  if (cfg.likelihood_sigma <= 1e-6) cfg.likelihood_sigma = 0.035;
  if (cfg.likelihood_gain < 0.1) cfg.likelihood_gain = 0.1;
  cfg.motion_xy_noise_base = std::max(0.0, cfg.motion_xy_noise_base);
  cfg.motion_xy_noise_per_meter = std::max(0.0, cfg.motion_xy_noise_per_meter);
  cfg.motion_xy_noise_per_rad = std::max(0.0, cfg.motion_xy_noise_per_rad);
  cfg.motion_yaw_noise_deg_base = std::max(0.0, cfg.motion_yaw_noise_deg_base);
  cfg.motion_yaw_noise_deg_per_meter = std::max(0.0, cfg.motion_yaw_noise_deg_per_meter);
  cfg.motion_yaw_noise_deg_per_rad = std::max(0.0, cfg.motion_yaw_noise_deg_per_rad);
  if (cfg.gps_topic.empty()) cfg.gps_topic = "/gps";
  if (cfg.gps_position_sigma_m < 0.03) cfg.gps_position_sigma_m = 0.03;
  cfg.gps_position_mix = std::clamp(cfg.gps_position_mix, 0.0, 1.0);
  cfg.gps_future_tolerance_s = std::clamp(cfg.gps_future_tolerance_s, 0.0, 0.5);
  if (cfg.gps_replay_lag_s < 0.05) cfg.gps_replay_lag_s = 0.05;
  if (cfg.gps_relocalize_dist_m < 0.10) cfg.gps_relocalize_dist_m = 0.10;
  if (cfg.gps_relocalize_required_updates < 1) cfg.gps_relocalize_required_updates = 1;
  if (cfg.gps_relocalize_cooldown_s < 0.0) cfg.gps_relocalize_cooldown_s = 0.0;
  if (cfg.gps_drift_guard_dist_m < 0.10) cfg.gps_drift_guard_dist_m = 0.10;
  if (cfg.gps_drift_guard_required_updates < 1) cfg.gps_drift_guard_required_updates = 1;
  if (cfg.gps_drift_guard_cooldown_s < 0.0) cfg.gps_drift_guard_cooldown_s = 0.0;
  if (cfg.gps_lane_hop_lateral_dist_m < 0.05) cfg.gps_lane_hop_lateral_dist_m = 0.05;
  if (cfg.gps_lane_hop_longitudinal_gate_m < 0.05) cfg.gps_lane_hop_longitudinal_gate_m = 0.05;
  if (cfg.gps_lane_hop_required_updates < 1) cfg.gps_lane_hop_required_updates = 1;
  if (cfg.gps_lane_hop_cooldown_s < 0.0) cfg.gps_lane_hop_cooldown_s = 0.0;
  cfg.gps_lane_hop_soft_reseed_fraction = std::clamp(cfg.gps_lane_hop_soft_reseed_fraction, 0.0, 1.0);
  if (cfg.gps_lane_hop_soft_reseed_sigma_m < 0.03) cfg.gps_lane_hop_soft_reseed_sigma_m = 0.03;
  if (cfg.gps_lane_hop_soft_reseed_yaw_sigma_deg < 1.0) cfg.gps_lane_hop_soft_reseed_yaw_sigma_deg = 1.0;
  cfg.gps_lane_hop_soft_reseed_prior_mix = std::clamp(cfg.gps_lane_hop_soft_reseed_prior_mix, 0.0, 1.0);
  cfg.gps_soft_reseed_fraction = std::clamp(cfg.gps_soft_reseed_fraction, 0.0, 1.0);
  if (cfg.gps_soft_reseed_sigma_m < 0.03) cfg.gps_soft_reseed_sigma_m = 0.03;
  if (cfg.gps_soft_reseed_yaw_sigma_deg < 1.0) cfg.gps_soft_reseed_yaw_sigma_deg = 1.0;
  cfg.gps_soft_reseed_prior_mix = std::clamp(cfg.gps_soft_reseed_prior_mix, 0.0, 1.0);
  if (cfg.gps_recovery_hold_s < 0.0) cfg.gps_recovery_hold_s = 0.0;
  if (cfg.gps_recovery_prior_sigma_m < 0.03) cfg.gps_recovery_prior_sigma_m = 0.03;
  cfg.gps_recovery_prior_mix = std::clamp(cfg.gps_recovery_prior_mix, 0.0, 1.0);
  if (cfg.lane_point_min_forward_x < 0.0) cfg.lane_point_min_forward_x = 0.0;
  if (cfg.lane_point_max_forward_x < cfg.lane_point_min_forward_x + 0.05) {
    cfg.lane_point_max_forward_x = cfg.lane_point_min_forward_x + 0.05;
  }
  if (cfg.lane_point_max_abs_lateral_y < 0.10) {
    cfg.lane_point_max_abs_lateral_y = 0.10;
  }
  cfg.map_odom_smoothing_gain = std::clamp(cfg.map_odom_smoothing_gain, 0.0, 1.0);
  cfg.map_odom_xy_smoothing_gain = std::clamp(cfg.map_odom_xy_smoothing_gain, 0.0, 1.0);
  cfg.map_odom_yaw_smoothing_gain = std::clamp(cfg.map_odom_yaw_smoothing_gain, 0.0, 1.0);
  if (cfg.max_map_odom_xy_rate_mps < 0.05) cfg.max_map_odom_xy_rate_mps = 0.05;
  cfg.map_odom_xy_coast_gain = std::clamp(cfg.map_odom_xy_coast_gain, 0.0, 1.0);
  cfg.map_odom_yaw_coast_gain = std::clamp(cfg.map_odom_yaw_coast_gain, 0.0, 1.0);
  if (cfg.pose_gate_dist_m < 0.05) cfg.pose_gate_dist_m = 0.05;
  if (cfg.pose_gate_yaw_deg < 1.0) cfg.pose_gate_yaw_deg = 1.0;
  if (cfg.jump_dist_thresh_m < cfg.pose_gate_dist_m) cfg.jump_dist_thresh_m = cfg.pose_gate_dist_m;
  if (cfg.jump_yaw_thresh_deg < cfg.pose_gate_yaw_deg) cfg.jump_yaw_thresh_deg = cfg.pose_gate_yaw_deg;
  if (cfg.max_pose_speed_mps < 0.01) cfg.max_pose_speed_mps = 0.01;
  if (cfg.max_pose_yaw_rate_deg_s < 1.0) cfg.max_pose_yaw_rate_deg_s = 1.0;
  if (cfg.relocalize_required_frames < 1) cfg.relocalize_required_frames = 1;
  cfg.ema_alpha_min = std::clamp(cfg.ema_alpha_min, 0.01, 1.0);
  cfg.ema_alpha_max = std::clamp(cfg.ema_alpha_max, 0.01, 1.0);
  if (cfg.ema_alpha_max < cfg.ema_alpha_min) std::swap(cfg.ema_alpha_min, cfg.ema_alpha_max);
  if (cfg.path_soft_gate_dist_m < 0.05) cfg.path_soft_gate_dist_m = 0.05;
  if (cfg.path_hard_gate_dist_m < cfg.path_soft_gate_dist_m) {
    cfg.path_hard_gate_dist_m = cfg.path_soft_gate_dist_m;
  }
  cfg.path_pull_gain = std::clamp(cfg.path_pull_gain, 0.0, 1.0);
  cfg.path_yaw_gain = std::clamp(cfg.path_yaw_gain, 0.0, 1.0);
  if (cfg.odom_yaw_prior_sigma_deg < 0.5) cfg.odom_yaw_prior_sigma_deg = 0.5;
  cfg.odom_yaw_prior_mix = std::clamp(cfg.odom_yaw_prior_mix, 0.0, 1.0);
  if (cfg.path_prior_sigma_m < 0.03) cfg.path_prior_sigma_m = 0.03;
  cfg.path_prior_mix_base = std::clamp(cfg.path_prior_mix_base, 0.0, 1.0);
  cfg.path_prior_uncertainty_gain = std::clamp(cfg.path_prior_uncertainty_gain, 0.0, 1.0);
  if (cfg.path_downsample_stride < 1) cfg.path_downsample_stride = 1;
  if (cfg.path_local_search_window < 0) cfg.path_local_search_window = 0;
  if (cfg.path_local_failover_dist_m < 0.10) cfg.path_local_failover_dist_m = 0.10;
  cfg.match_score_bad_thresh = std::clamp(cfg.match_score_bad_thresh, 0.01, 0.99);
  cfg.match_score_good_thresh = std::clamp(cfg.match_score_good_thresh, 0.01, 1.0);
  if (cfg.match_score_good_thresh < cfg.match_score_bad_thresh) {
    std::swap(cfg.match_score_bad_thresh, cfg.match_score_good_thresh);
  }
  cfg.match_inlier_score_thresh = std::clamp(cfg.match_inlier_score_thresh, 0.01, 1.0);
  cfg.match_inlier_ratio_bad_thresh = std::clamp(cfg.match_inlier_ratio_bad_thresh, 0.0, 1.0);
  cfg.match_inlier_ratio_good_thresh = std::clamp(cfg.match_inlier_ratio_good_thresh, 0.0, 1.0);
  if (cfg.match_inlier_ratio_good_thresh < cfg.match_inlier_ratio_bad_thresh) {
    std::swap(cfg.match_inlier_ratio_bad_thresh, cfg.match_inlier_ratio_good_thresh);
  }
  if (cfg.match_forward_bins < 1) cfg.match_forward_bins = 1;
  cfg.match_forward_weight_gain = std::clamp(cfg.match_forward_weight_gain, 0.0, 3.0);
  cfg.match_forward_coverage_bad_thresh =
    std::clamp(cfg.match_forward_coverage_bad_thresh, 0.0, 1.0);
  cfg.match_forward_coverage_good_thresh =
    std::clamp(cfg.match_forward_coverage_good_thresh, 0.0, 1.0);
  if (cfg.match_forward_coverage_good_thresh < cfg.match_forward_coverage_bad_thresh) {
    std::swap(cfg.match_forward_coverage_bad_thresh, cfg.match_forward_coverage_good_thresh);
  }
  cfg.lane_update_reject_min_pre_match_confidence =
    std::clamp(cfg.lane_update_reject_min_pre_match_confidence, 0.0, 1.0);
  cfg.lane_update_reject_match_confidence_thresh =
    std::clamp(cfg.lane_update_reject_match_confidence_thresh, 0.0, 1.0);
  cfg.lane_update_reject_required_drop =
    std::clamp(cfg.lane_update_reject_required_drop, 0.0, 1.0);
  if (cfg.lane_update_reject_path_dist_increase_m < 0.0) {
    cfg.lane_update_reject_path_dist_increase_m = 0.0;
  }
  cfg.match_confidence_min_for_tf_update =
    std::clamp(cfg.match_confidence_min_for_tf_update, 0.0, 1.0);
  cfg.match_confidence_min_for_jump_accept =
    std::clamp(cfg.match_confidence_min_for_jump_accept, 0.0, 1.0);
  cfg.low_confidence_path_recovery_match_confidence_max =
    std::clamp(cfg.low_confidence_path_recovery_match_confidence_max, 0.0, 1.0);
  if (cfg.low_confidence_path_recovery_min_path_dist_m < 0.0) {
    cfg.low_confidence_path_recovery_min_path_dist_m = 0.0;
  }
  if (cfg.low_confidence_path_recovery_required_frames < 1) {
    cfg.low_confidence_path_recovery_required_frames = 1;
  }
  if (cfg.low_confidence_path_recovery_prior_sigma_m < 0.03) {
    cfg.low_confidence_path_recovery_prior_sigma_m = 0.03;
  }
  cfg.low_confidence_path_recovery_prior_mix =
    std::clamp(cfg.low_confidence_path_recovery_prior_mix, 0.0, 1.0);

  if (cfg.lane_fresh_timeout_s < 0.05) cfg.lane_fresh_timeout_s = 0.05;
  if (cfg.lane_min_points_for_update < 1) cfg.lane_min_points_for_update = 1;
  if (cfg.lane_min_points_for_yaw_update < 1) {
    cfg.lane_min_points_for_yaw_update =
      std::max(1, cfg.lane_min_points_for_update / 2);
  }
  cfg.lane_min_points_for_yaw_update = std::min(
    cfg.lane_min_points_for_yaw_update,
    cfg.lane_min_points_for_update);
  cfg.dominance_thresh = std::clamp(cfg.dominance_thresh, 0.0, 1.0);
  cfg.cluster_mass_thresh = std::clamp(cfg.cluster_mass_thresh, 0.0, 1.0);
  if (cfg.cluster_rms_thresh_m < 0.03) cfg.cluster_rms_thresh_m = 0.03;
  if (cfg.stabilized_pose_jump_dist_m < 0.03) cfg.stabilized_pose_jump_dist_m = 0.03;
  if (cfg.stabilized_pose_jump_yaw_deg < 1.0) cfg.stabilized_pose_jump_yaw_deg = 1.0;
  if (cfg.pose_jump_accept_min_lane_points < 1) {
    cfg.pose_jump_accept_min_lane_points =
      std::max(cfg.lane_min_points_for_update, cfg.lane_min_points_for_yaw_update);
  }
  cfg.pose_jump_accept_min_lane_points = std::max(1, cfg.pose_jump_accept_min_lane_points);
  cfg.pose_jump_accept_dominance_thresh =
    std::clamp(cfg.pose_jump_accept_dominance_thresh, 0.0, 1.0);
  cfg.pose_jump_accept_cluster_mass_thresh =
    std::clamp(cfg.pose_jump_accept_cluster_mass_thresh, 0.0, 1.0);
  if (cfg.backward_right_block_min_backward_m < 0.0) {
    cfg.backward_right_block_min_backward_m = 0.0;
  }
  if (cfg.backward_right_block_min_right_m < 0.0) {
    cfg.backward_right_block_min_right_m = 0.0;
  }
  cfg.backward_right_block_release_match_confidence =
    std::clamp(cfg.backward_right_block_release_match_confidence, 0.0, 1.0);
  cfg.backward_right_block_release_score =
    std::clamp(cfg.backward_right_block_release_score, 0.0, 1.0);
  cfg.backward_right_block_release_inlier =
    std::clamp(cfg.backward_right_block_release_inlier, 0.0, 1.0);

  return cfg;
}

class LanePFMapModel
{
public:
  void update(
    const nav_msgs::msg::OccupancyGrid &msg,
    int occ_high,
    int occ_mid,
    double likelihood_sigma,
    bool init_allow_unknown)
  {
    map_res_ = msg.info.resolution;
    map_origin_x_ = msg.info.origin.position.x;
    map_origin_y_ = msg.info.origin.position.y;
    map_width_ = msg.info.width;
    map_height_ = msg.info.height;

    if (map_res_ <= 0.0 || map_width_ == 0 || map_height_ == 0 || msg.data.empty()) {
      has_map_ = false;
      score_table_.clear();
      free_cells_.clear();
      return;
    }

    map_res_inv_ = 1.0 / map_res_;

    const std::size_t total_cells = msg.data.size();
    score_table_.assign(total_cells, 0.05);
    free_cells_.clear();
    free_cells_.reserve(total_cells / 10);
    std::vector<std::pair<int, double>> lane_seeds;
    lane_seeds.reserve(total_cells / 20);

    for (std::size_t i = 0; i < total_cells; ++i) {
      const int8_t val = msg.data[i];
      if (val == -1) {
        if (init_allow_unknown) {
          free_cells_.push_back(static_cast<int>(i));
        }
      } else if (val >= occ_high) {
        lane_seeds.emplace_back(static_cast<int>(i), 1.0);
      } else if (val >= occ_mid) {
        lane_seeds.emplace_back(static_cast<int>(i), 0.7);
        free_cells_.push_back(static_cast<int>(i));
      } else {
        free_cells_.push_back(static_cast<int>(i));
      }
    }

    if (lane_seeds.empty()) {
      for (std::size_t i = 0; i < total_cells; ++i) {
        const int8_t val = msg.data[i];
        if (val == -1) {
          score_table_[i] = 0.3;
        } else if (val >= occ_high) {
          score_table_[i] = 1.0;
        } else if (val >= occ_mid) {
          score_table_[i] = 0.5;
        } else {
          score_table_[i] = 0.1;
        }
      }
      has_map_ = true;
      return;
    }

    if (likelihood_sigma <= 1e-6) {
      likelihood_sigma = 0.035;
    }
    int kernel_radius = static_cast<int>(std::ceil((3.0 * likelihood_sigma) / map_res_));
    kernel_radius = std::max(1, kernel_radius);
    std::vector<double> kernel_val(static_cast<std::size_t>(kernel_radius) + 1, 0.0);
    for (int r = 0; r <= kernel_radius; ++r) {
      const double dist = static_cast<double>(r) * map_res_;
      kernel_val[r] = std::exp(-0.5 * (dist * dist) / (likelihood_sigma * likelihood_sigma));
    }

    for (const auto &seed : lane_seeds) {
      const int idx = seed.first;
      const double seed_gain = seed.second;
      const int u_c = idx % static_cast<int>(map_width_);
      const int v_c = idx / static_cast<int>(map_width_);

      for (int dv = -kernel_radius; dv <= kernel_radius; ++dv) {
        for (int du = -kernel_radius; du <= kernel_radius; ++du) {
          const int u = u_c + du;
          const int v = v_c + dv;
          if (u < 0 || v < 0 || u >= static_cast<int>(map_width_) || v >= static_cast<int>(map_height_)) {
            continue;
          }

          const int dist_pixel = static_cast<int>(std::sqrt(du * du + dv * dv));
          if (dist_pixel > kernel_radius) {
            continue;
          }

          const int nidx = v * static_cast<int>(map_width_) + u;
          const double score = seed_gain * kernel_val[dist_pixel];
          if (score > score_table_[nidx]) {
            score_table_[nidx] = score;
          }
        }
      }
    }

    has_map_ = true;
  }

  // 바이너리 PNG 마스크(흰색=정지선)로 score_table을 구성한다.
  // stoplines.yaml 로드 시 생성된 stopline_mask.png 에 적합하다.
  void update_from_mask(
    const cv::Mat &binary_mask,
    double res,
    double origin_x,
    double origin_y,
    double likelihood_sigma)
  {
    if (binary_mask.empty() || res <= 0.0) return;

    map_res_ = res;
    map_res_inv_ = 1.0 / res;
    map_origin_x_ = origin_x;
    map_origin_y_ = origin_y;
    map_width_ = static_cast<unsigned int>(binary_mask.cols);
    map_height_ = static_cast<unsigned int>(binary_mask.rows);

    const std::size_t total = static_cast<std::size_t>(map_width_) * map_height_;
    score_table_.assign(total, 0.05);
    free_cells_.clear();

    if (likelihood_sigma <= 1e-6) likelihood_sigma = 0.04;
    int kernel_radius = static_cast<int>(std::ceil((3.0 * likelihood_sigma) / map_res_));
    kernel_radius = std::max(1, kernel_radius);
    std::vector<double> kernel_val(static_cast<std::size_t>(kernel_radius) + 1, 0.0);
    for (int r = 0; r <= kernel_radius; ++r) {
      const double dist = static_cast<double>(r) * map_res_;
      kernel_val[r] = std::exp(-0.5 * (dist * dist) / (likelihood_sigma * likelihood_sigma));
    }

    // 흰색 픽셀을 seed로 gaussian 확산
    const cv::Mat gray = (binary_mask.channels() == 1) ? binary_mask :
      [&]() { cv::Mat g; cv::cvtColor(binary_mask, g, cv::COLOR_BGR2GRAY); return g; }();

    for (int v = 0; v < static_cast<int>(map_height_); ++v) {
      for (int u = 0; u < static_cast<int>(map_width_); ++u) {
        if (gray.at<uint8_t>(v, u) < 128) {
          free_cells_.push_back(v * static_cast<int>(map_width_) + u);
          continue;
        }
        // seed: gaussian 확산
        for (int dv = -kernel_radius; dv <= kernel_radius; ++dv) {
          const int nv = v + dv;
          if (nv < 0 || nv >= static_cast<int>(map_height_)) continue;
          for (int du = -kernel_radius; du <= kernel_radius; ++du) {
            const int nu = u + du;
            if (nu < 0 || nu >= static_cast<int>(map_width_)) continue;
            const int dist_px = static_cast<int>(std::sqrt(du * du + dv * dv));
            if (dist_px > kernel_radius) continue;
            const int nidx = nv * static_cast<int>(map_width_) + nu;
            const double s = kernel_val[dist_px];
            if (s > score_table_[nidx]) score_table_[nidx] = s;
          }
        }
      }
    }
    has_map_ = true;
  }

  bool has_map() const { return has_map_; }

  const std::vector<int> &free_cells() const { return free_cells_; }

  bool cell_to_world(int cell, double &x, double &y) const
  {
    if (!has_map_) return false;
    const int u = cell % static_cast<int>(map_width_);
    const int v = cell / static_cast<int>(map_width_);
    x = map_origin_x_ + (static_cast<double>(u) + 0.5) * map_res_;
    y = map_origin_y_ + (static_cast<double>(v) + 0.5) * map_res_;
    return true;
  }

  bool score_at_world(double x, double y, double &score) const
  {
    if (!has_map_) return false;

    const int u = static_cast<int>((x - map_origin_x_) * map_res_inv_);
    const int v = static_cast<int>((y - map_origin_y_) * map_res_inv_);

    if (u >= 0 && u < static_cast<int>(map_width_) &&
        v >= 0 && v < static_cast<int>(map_height_))
    {
      const int map_idx = v * static_cast<int>(map_width_) + u;
      score = score_table_[map_idx];
      return true;
    }

    return false;
  }

private:
  bool has_map_{false};
  double map_res_{0.0};
  double map_res_inv_{0.0};
  double map_origin_x_{0.0};
  double map_origin_y_{0.0};
  unsigned int map_width_{0};
  unsigned int map_height_{0};

  std::vector<double> score_table_;
  std::vector<int> free_cells_;
};

struct LanePointView
{
  struct Point
  {
    float x;
    float y;
    float distance_weight;
  };

  const std::vector<Point> *points{nullptr};
  int step{1};
  int points_to_use{0};
  int total{0};

  bool empty() const
  {
    return points == nullptr || points->empty() || points_to_use <= 0;
  }
};

class LanePFMeasurementBuffer
{
public:
  LanePFMeasurementBuffer()
  {
    points_.reserve(200);
  }

  bool update(
    const sensor_msgs::msg::PointCloud2 &msg,
    int max_lane_points,
    double min_forward_x,
    double max_forward_x,
    double max_abs_lateral_y,
    bool filter_partial_stoplines = false,
    double stopline_x_bin_width = 0.08,
    int stopline_min_cluster_points = 6,
    double stopline_symmetry_y_threshold = 0.05)
  {
    points_.clear();
    std::vector<LanePointView::Point> valid_points;
    valid_points.reserve(static_cast<std::size_t>(msg.width) * msg.height);

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
      const float x = *iter_x;
      const float y = *iter_y;
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      if (x < min_forward_x || x > max_forward_x) {
        continue;
      }
      if (std::abs(y) > max_abs_lateral_y) {
        continue;
      }

      const double range = std::hypot(static_cast<double>(x), static_cast<double>(y));
      const double distance_weight = 1.0 / (1.0 + 0.8 * range);
      valid_points.push_back(LanePointView::Point{
          x,
          y,
          static_cast<float>(std::clamp(distance_weight, 0.20, 1.0))});
    }

    if (valid_points.empty()) {
      view_ = LanePointView{};
      return false;
    }

    // 부분 정지선 필터:
    // x값이 밀집된 클러스터(정지선 후보)를 찾고,
    // 한쪽 y방향만 있는 부분 정지선은 제거한다.
    if (filter_partial_stoplines && stopline_x_bin_width > 0.0) {
      // x값 기준으로 bin 분류
      const double inv_bin = 1.0 / stopline_x_bin_width;
      std::unordered_map<int, std::vector<std::size_t>> x_bins;
      for (std::size_t i = 0; i < valid_points.size(); ++i) {
        const int bin = static_cast<int>(
          std::floor(static_cast<double>(valid_points[i].x) * inv_bin));
        x_bins[bin].push_back(i);
      }

      // 제거할 인덱스 집합
      std::unordered_set<std::size_t> remove_set;
      for (const auto &kv : x_bins) {
        const auto &indices = kv.second;
        if (static_cast<int>(indices.size()) < stopline_min_cluster_points) {
          continue;  // 포인트 수 부족 → 정지선 클러스터 아님, 건드리지 않음
        }
        // 양쪽 y 존재 여부 확인
        bool has_positive_y = false;
        bool has_negative_y = false;
        for (const std::size_t idx : indices) {
          if (valid_points[idx].y > static_cast<float>(stopline_symmetry_y_threshold)) {
            has_positive_y = true;
          }
          if (valid_points[idx].y < -static_cast<float>(stopline_symmetry_y_threshold)) {
            has_negative_y = true;
          }
        }
        // 한쪽만 있는 부분 정지선 → 제거
        if (has_positive_y != has_negative_y) {
          for (const std::size_t idx : indices) {
            remove_set.insert(idx);
          }
        }
      }

      if (!remove_set.empty()) {
        std::vector<LanePointView::Point> filtered;
        filtered.reserve(valid_points.size() - remove_set.size());
        for (std::size_t i = 0; i < valid_points.size(); ++i) {
          if (remove_set.find(i) == remove_set.end()) {
            filtered.push_back(valid_points[i]);
          }
        }
        valid_points = std::move(filtered);
      }
    }

    if (valid_points.empty()) {
      view_ = LanePointView{};
      return false;
    }

    std::sort(
      valid_points.begin(), valid_points.end(),
      [](const LanePointView::Point &a, const LanePointView::Point &b) {
        if (a.x == b.x) {
          return a.y < b.y;
        }
        return a.x < b.x;
      });

    const int total_valid = static_cast<int>(valid_points.size());
    const int points_to_use = std::min(std::max(1, max_lane_points), total_valid);

    if (total_valid <= points_to_use) {
      points_ = std::move(valid_points);
    } else if (points_to_use == 1) {
      points_.push_back(valid_points[static_cast<std::size_t>(total_valid / 2)]);
    } else {
      points_.reserve(static_cast<std::size_t>(points_to_use));
      int last_idx = -1;
      for (int i = 0; i < points_to_use; ++i) {
        const double ratio =
          static_cast<double>(i) / static_cast<double>(points_to_use - 1);
        int idx = static_cast<int>(std::lround(
          ratio * static_cast<double>(total_valid - 1)));
        const int slots_left = points_to_use - i - 1;
        idx = std::clamp(idx, last_idx + 1, total_valid - slots_left - 1);
        points_.push_back(valid_points[static_cast<std::size_t>(idx)]);
        last_idx = idx;
      }
    }

    view_.points = &points_;
    view_.step = 1;
    view_.points_to_use = static_cast<int>(points_.size());
    view_.total = total_valid;

    return true;
  }

  const LanePointView &view() const { return view_; }

private:
  std::vector<LanePointView::Point> points_;
  LanePointView view_{};
};

struct LanePFPoseEstimate
{
  double x;
  double y;
  double yaw;
};

class LaneParticleFilter
{
public:
  struct Particle
  {
    double x;
    double y;
    double yaw;
  };

  void configure(const LanePFConfig &cfg)
  {
    N_ = cfg.num_particles;
    motion_xy_noise_base_ = cfg.motion_xy_noise_base;
    motion_xy_noise_per_meter_ = cfg.motion_xy_noise_per_meter;
    motion_xy_noise_per_rad_ = cfg.motion_xy_noise_per_rad;
    motion_yaw_noise_base_ = cfg.motion_yaw_noise_deg_base * M_PI / 180.0;
    motion_yaw_noise_per_meter_ = cfg.motion_yaw_noise_deg_per_meter * M_PI / 180.0;
    motion_yaw_noise_per_rad_ = cfg.motion_yaw_noise_deg_per_rad * M_PI / 180.0;
    init_sigma_xy_ = cfg.init_sigma_xy;
    init_sigma_yaw_ = cfg.init_sigma_yaw_deg * M_PI / 180.0;
    likelihood_gain_ = cfg.likelihood_gain;
    max_worker_threads_ = cfg.max_worker_threads;
    // Reuse gate params as dominant-cluster bounds around MAP particle.
    cluster_dist_ = std::max(0.05, 0.85 * cfg.pose_gate_dist_m);
    cluster_yaw_ = std::max(5.0, 0.85 * cfg.pose_gate_yaw_deg) * M_PI / 180.0;

    particles_.resize(N_);
    weights_.assign(N_, 1.0 / static_cast<double>(N_));
    new_weights_.resize(N_);
    initialized_ = false;
  }

  bool initialized() const { return initialized_; }

  void initialize_from_odom(const nav_msgs::msg::Odometry &msg, std::mt19937 &rng)
  {
    const double x0 = msg.pose.pose.position.x;
    const double y0 = msg.pose.pose.position.y;
    const double yaw0 = quat_to_yaw(msg.pose.pose.orientation);

    std::normal_distribution<double> dist_xy(0.0, init_sigma_xy_);
    std::normal_distribution<double> dist_yaw(0.0, init_sigma_yaw_);

    for (int i = 0; i < N_; ++i) {
      particles_[i] = {
        x0 + dist_xy(rng),
        y0 + dist_xy(rng),
        normalize_angle(yaw0 + dist_yaw(rng))};
      weights_[i] = 1.0 / static_cast<double>(N_);
    }

    initialized_ = true;
  }

  void initialize_from_pose(double x0, double y0, double yaw0, std::mt19937 &rng)
  {
    std::normal_distribution<double> dist_xy(0.0, init_sigma_xy_);
    std::normal_distribution<double> dist_yaw(0.0, init_sigma_yaw_);

    for (int i = 0; i < N_; ++i) {
      particles_[i] = {
        x0 + dist_xy(rng),
        y0 + dist_xy(rng),
        normalize_angle(yaw0 + dist_yaw(rng))};
      weights_[i] = 1.0 / static_cast<double>(N_);
    }

    initialized_ = true;
  }

  void initialize_global(const LanePFMapModel &map_model, std::mt19937 &rng)
  {
    const auto &free_cells = map_model.free_cells();
    if (free_cells.empty()) return;

    std::uniform_int_distribution<int> dist_idx(0, static_cast<int>(free_cells.size()) - 1);
    std::uniform_real_distribution<double> dist_yaw(-M_PI, M_PI);

    for (int i = 0; i < N_; ++i) {
      const int cell = free_cells[dist_idx(rng)];
      double wx = 0.0;
      double wy = 0.0;
      if (!map_model.cell_to_world(cell, wx, wy)) {
        continue;
      }
      particles_[i] = {wx, wy, dist_yaw(rng)};
      weights_[i] = 1.0 / static_cast<double>(N_);
    }

    initialized_ = true;
  }

  void inject_pose_hypothesis(
    double x0,
    double y0,
    double yaw0,
    double fraction,
    double sigma_xy,
    double sigma_yaw,
    std::mt19937 &rng)
  {
    if (N_ <= 0 || particles_.size() < static_cast<std::size_t>(N_) ||
        weights_.size() < static_cast<std::size_t>(N_))
    {
      return;
    }

    const double clamped_fraction = std::clamp(fraction, 0.0, 1.0);
    int inject_count = static_cast<int>(std::lround(clamped_fraction * static_cast<double>(N_)));
    inject_count = std::clamp(inject_count, 1, N_);

    std::vector<int> indices(static_cast<std::size_t>(N_));
    std::iota(indices.begin(), indices.end(), 0);
    std::partial_sort(
      indices.begin(),
      indices.begin() + inject_count,
      indices.end(),
      [&](int a, int b) {
        return weights_[a] < weights_[b];
      });

    std::normal_distribution<double> dist_xy(0.0, std::max(0.0, sigma_xy));
    std::normal_distribution<double> dist_yaw(0.0, std::max(0.0, sigma_yaw));
    const double uniform = 1.0 / static_cast<double>(N_);

    for (int i = 0; i < inject_count; ++i) {
      const int idx = indices[static_cast<std::size_t>(i)];
      particles_[idx] = {
        x0 + dist_xy(rng),
        y0 + dist_xy(rng),
        normalize_angle(yaw0 + dist_yaw(rng))};
      weights_[idx] = uniform;
    }

    initialized_ = true;
  }

  void predict(double dx_local, double dy_local, double dyaw, std::mt19937 &rng)
  {
    const double translation = std::hypot(dx_local, dy_local);
    const double rotation = std::abs(dyaw);
    const double motion_xy_noise = motion_xy_noise_base_ +
      motion_xy_noise_per_meter_ * translation +
      motion_xy_noise_per_rad_ * rotation;
    const double motion_yaw_noise = motion_yaw_noise_base_ +
      motion_yaw_noise_per_meter_ * translation +
      motion_yaw_noise_per_rad_ * rotation;

    std::normal_distribution<double> dist_xy(0.0, std::max(0.0, motion_xy_noise));
    std::normal_distribution<double> dist_yaw(0.0, std::max(0.0, motion_yaw_noise));

    for (int i = 0; i < N_; ++i) {
      const double c = std::cos(particles_[i].yaw);
      const double s = std::sin(particles_[i].yaw);
      particles_[i].x += c * dx_local - s * dy_local + dist_xy(rng);
      particles_[i].y += s * dx_local + c * dy_local + dist_xy(rng);
      particles_[i].yaw = normalize_angle(particles_[i].yaw + dyaw + dist_yaw(rng));
    }
  }

  void update_weights(const LanePointView &lane, const LanePFMapModel &map_model)
  {
    const auto *pts = lane.points;
    if (pts == nullptr || pts->empty()) return;

    const int M = static_cast<int>(pts->size());
    const int step = lane.step;
    const int points_to_use = lane.points_to_use;

    const unsigned int hw = std::thread::hardware_concurrency();
    const unsigned int hw_threads = (hw == 0u) ? 1u : hw;
    const unsigned int thread_cap = static_cast<unsigned int>(std::max(1, max_worker_threads_));
    const unsigned int thread_count = std::max(
      1u, std::min({hw_threads, thread_cap, static_cast<unsigned int>(N_)}));
    const int chunk = (N_ + static_cast<int>(thread_count) - 1) / static_cast<int>(thread_count);

    auto worker = [&](int start, int end) {
      for (int i = start; i < end; ++i) {
        const double X_i = particles_[i].x;
        const double Y_i = particles_[i].y;
        const double yaw_i = particles_[i].yaw;

        const double cos_y = std::cos(yaw_i);
        const double sin_y = std::sin(yaw_i);

        constexpr double kEps = 1e-4;
        double ll = 0.0;
        double total_point_weight = 0.0;

        for (int k = 0; k < points_to_use; ++k) {
          const int idx = k * step;
          if (idx >= M) break;

          const double xb = (*pts)[idx].x;
          const double yb = (*pts)[idx].y;
          const double point_weight =
            std::max(1e-3, static_cast<double>((*pts)[idx].distance_weight));

          const double Xs_m = X_i + cos_y * xb - sin_y * yb;
          const double Ys_m = Y_i + sin_y * xb + cos_y * yb;

          double score = 0.0;
          if (map_model.score_at_world(Xs_m, Ys_m, score)) {
            ll += point_weight * std::log(std::max(score, kEps));
          } else {
            ll += point_weight * std::log(kEps);
          }
          total_point_weight += point_weight;
        }

        if (total_point_weight <= 1e-6) {
          new_weights_[i] = weights_[i] * kEps;
        } else {
          const double avg_ll = ll / total_point_weight;
          const double sharpened_ll =
            std::clamp(avg_ll * likelihood_gain_, std::log(kEps), 0.0);
          new_weights_[i] = weights_[i] * std::exp(sharpened_ll);
        }
      }
    };

    if (thread_count <= 1u) {
      worker(0, N_);
      return;
    }

    std::vector<std::thread> workers;
    workers.reserve(thread_count);
    for (unsigned int t = 0; t < thread_count; ++t) {
      const int start = static_cast<int>(t) * chunk;
      const int end = std::min(N_, start + chunk);
      if (start < end) {
        workers.emplace_back(worker, start, end);
      }
    }
    for (auto &th : workers) {
      th.join();
    }
  }

  // 정지선 포인트를 stopline_map 에만 매칭해 new_weights_ 에 곱셈 적용.
  // update_weights() 호출 후에 호출해야 한다.
  // stopline 포인트가 없으면 아무 것도 하지 않는다 (중립).
  // path_points 가 비어 있지 않으면 path corridor gate 를 적용한다:
  // path 에서 corridor_m 이상 멀거나 yaw 편차가 corridor_yaw_deg 이상인
  // 파티클은 stopline score 이득을 받지 않는다 (옆차선 수렴 차단).
  void update_weights_stopline(
    const LanePointView &stopline,
    const LanePFMapModel &stopline_map,
    double stopline_gain,
    const std::vector<LanePFPoseEstimate> &path_points,
    double corridor_m,
    double corridor_yaw_deg)
  {
    const auto *pts = stopline.points;
    if (pts == nullptr || pts->empty()) return;
    if (!stopline_map.has_map()) return;

    const int M = static_cast<int>(pts->size());
    const int step = stopline.step;
    const int points_to_use = stopline.points_to_use;
    const bool use_corridor = !path_points.empty();
    const double corridor_yaw_rad = corridor_yaw_deg * M_PI / 180.0;

    const unsigned int hw = std::thread::hardware_concurrency();
    const unsigned int hw_threads = (hw == 0u) ? 1u : hw;
    const unsigned int thread_cap = static_cast<unsigned int>(std::max(1, max_worker_threads_));
    const unsigned int thread_count = std::max(
      1u, std::min({hw_threads, thread_cap, static_cast<unsigned int>(N_)}));
    const int chunk = (N_ + static_cast<int>(thread_count) - 1) / static_cast<int>(thread_count);

    auto worker = [&](int start, int end) {
      for (int i = start; i < end; ++i) {
        // path corridor gate: path 밖 파티클은 stopline score 미적용
        if (use_corridor) {
          double min_dist = std::numeric_limits<double>::max();
          double nearest_yaw = particles_[i].yaw;
          for (const auto &pp : path_points) {
            const double dx = particles_[i].x - pp.x;
            const double dy = particles_[i].y - pp.y;
            const double d = std::sqrt(dx * dx + dy * dy);
            if (d < min_dist) {
              min_dist = d;
              nearest_yaw = pp.yaw;
            }
          }
          double dyaw = std::abs(particles_[i].yaw - nearest_yaw);
          while (dyaw > M_PI) dyaw = std::abs(dyaw - 2.0 * M_PI);
          if (min_dist > corridor_m || dyaw > corridor_yaw_rad) {
            continue;  // stopline score 미적용, weight 그대로 유지
          }
        }

        const double X_i = particles_[i].x;
        const double Y_i = particles_[i].y;
        const double cos_y = std::cos(particles_[i].yaw);
        const double sin_y = std::sin(particles_[i].yaw);

        constexpr double kEps = 1e-4;
        double ll = 0.0;
        double total_pw = 0.0;

        for (int k = 0; k < points_to_use; ++k) {
          const int idx = k * step;
          if (idx >= M) break;
          const double xb = (*pts)[idx].x;
          const double yb = (*pts)[idx].y;
          const double pw = std::max(1e-3, static_cast<double>((*pts)[idx].distance_weight));
          const double Xs = X_i + cos_y * xb - sin_y * yb;
          const double Ys = Y_i + sin_y * xb + cos_y * yb;
          double score = 0.0;
          if (stopline_map.score_at_world(Xs, Ys, score)) {
            ll += pw * std::log(std::max(score, kEps));
          } else {
            ll += pw * std::log(kEps);
          }
          total_pw += pw;
        }

        if (total_pw > 1e-6) {
          const double avg_ll = ll / total_pw;
          const double sharpened = std::clamp(avg_ll * stopline_gain, std::log(kEps), 0.0);
          new_weights_[i] *= std::exp(sharpened);
        }
      }
    };

    if (thread_count <= 1u) {
      worker(0, N_);
      return;
    }
    std::vector<std::thread> workers;
    workers.reserve(thread_count);
    for (unsigned int t = 0; t < thread_count; ++t) {
      const int start = static_cast<int>(t) * chunk;
      const int end = std::min(N_, start + chunk);
      if (start < end) workers.emplace_back(worker, start, end);
    }
    for (auto &th : workers) th.join();
  }

  void reset_new_weights_from_current()
  {
    new_weights_ = weights_;
  }

  void apply_position_prior(double ref_x, double ref_y, double sigma_xy, double mix)
  {
    if (N_ <= 0 || mix <= 1e-6 || sigma_xy <= 1e-6) {
      return;
    }
    if (new_weights_.size() < static_cast<std::size_t>(N_)) {
      return;
    }

    const double sigma_sq = sigma_xy * sigma_xy;
    for (int i = 0; i < N_; ++i) {
      const double dx = particles_[i].x - ref_x;
      const double dy = particles_[i].y - ref_y;
      const double prior = std::exp(-0.5 * (dx * dx + dy * dy) / sigma_sq);
      const double factor = (1.0 - mix) + mix * prior;
      new_weights_[i] *= std::max(1e-4, factor);
    }
  }
  // path에서 멀면 pose를 경로쪽으로 당김. hard gate 밖이면 clamp , yaw도 path yaw로 당겨줌
  void apply_path_prior(
    const std::vector<LanePFPoseEstimate> &path_points,
    bool path_ref_valid,
    int path_ref_idx,
    int path_local_search_window,
    double path_local_failover_dist_m,
    double sigma_m,
    double prior_mix_base,
    double prior_uncertainty_gain)
  {
    if (path_points.empty() || sigma_m <= 1e-6 || N_ <= 0) {
      return;
    }
    if (new_weights_.size() < static_cast<std::size_t>(N_)) {
      return;
    }

    // More uncertainty => stronger path prior.
    double best_w = new_weights_[0];
    double second_w = 0.0;
    for (int i = 1; i < N_; ++i) {
      const double w = new_weights_[i];
      if (w > best_w) {
        second_w = best_w;
        best_w = w;
      } else if (w > second_w) {
        second_w = w;
      }
    }
    // 신뢰도 게이트 
    const double dominance = (best_w > 1e-12) ?
      std::clamp((best_w - second_w) / best_w, 0.0, 1.0) : 0.0;
    const double uncertainty = 1.0 - dominance;
    const double mix = std::clamp(
      prior_mix_base + prior_uncertainty_gain * uncertainty, 0.0, 1.0);
    if (mix <= 1e-6) {
      return;
    }

    const int path_size = static_cast<int>(path_points.size());
    const int ref_idx = std::clamp(path_ref_idx, 0, path_size - 1);
    const bool use_local_window = path_ref_valid && path_local_search_window > 0;
    const double sigma_sq = sigma_m * sigma_m;
    const double failover_sq = path_local_failover_dist_m * path_local_failover_dist_m;

    auto nearest_dist_sq = [&](double x, double y) {
      auto scan = [&](int begin_idx, int end_idx, double &best_dist_sq) {
        for (int j = begin_idx; j < end_idx; ++j) {
          const auto &pt = path_points[static_cast<std::size_t>(j)];
          const double dx = pt.x - x;
          const double dy = pt.y - y;
          const double d2 = dx * dx + dy * dy;
          if (d2 < best_dist_sq) {
            best_dist_sq = d2;
          }
        }
      };

      double best_dist_sq = std::numeric_limits<double>::infinity();
      if (use_local_window) {
        const int begin_idx = std::max(0, ref_idx - path_local_search_window);
        const int end_idx = std::min(path_size, ref_idx + path_local_search_window + 1);
        scan(begin_idx, end_idx, best_dist_sq);
        if (best_dist_sq > failover_sq) {
          scan(0, path_size, best_dist_sq);
        }
      } else {
        scan(0, path_size, best_dist_sq);
      }
      return best_dist_sq;
    };

    for (int i = 0; i < N_; ++i) {
      const double d2 = nearest_dist_sq(particles_[i].x, particles_[i].y);
      const double prior = std::exp(-0.5 * d2 / sigma_sq);
      const double factor = (1.0 - mix) + mix * prior;
      new_weights_[i] *= std::max(1e-4, factor);
    }
  }

  void apply_yaw_prior(double ref_yaw, double sigma_yaw, double mix)
  {
    if (N_ <= 0 || mix <= 1e-6 || sigma_yaw <= 1e-6) {
      return;
    }
    if (weights_.empty() || new_weights_.size() < static_cast<std::size_t>(N_)) {
      return;
    }

    const double sigma_sq = sigma_yaw * sigma_yaw;
    for (int i = 0; i < N_; ++i) {
      const double yaw_err = normalize_angle(particles_[i].yaw - ref_yaw);
      const double prior = std::exp(-0.5 * (yaw_err * yaw_err) / sigma_sq);
      const double factor = (1.0 - mix) + mix * prior;
      new_weights_[i] *= std::max(1e-4, factor);
    }
  }

  void normalize_weights(
    bool reset_on_weight_collapse,
    bool last_odom_valid,
    const nav_msgs::msg::Odometry &last_odom,
    std::mt19937 &rng)
  {
    double sw = 0.0;
    for (int i = 0; i < N_; ++i) {
      sw += new_weights_[i];
    }

    if (sw < 1e-12) {
      if (reset_on_weight_collapse && last_odom_valid) {
        initialize_from_odom(last_odom, rng);
      } else {
        const double uniform = 1.0 / static_cast<double>(N_);
        std::fill(weights_.begin(), weights_.end(), uniform);
      }
    } else {
      const double sw_inv = 1.0 / sw;
      for (int i = 0; i < N_; ++i) {
        weights_[i] = new_weights_[i] * sw_inv;
      }
    }
  }

  void resample_if_needed(std::mt19937 &rng)
  {
    double sum_w2 = 0.0;
    for (double w : weights_) {
      sum_w2 += w * w;
    }

    if (sum_w2 > 0.0 && (1.0 / sum_w2) < (static_cast<double>(N_) / 2.0)) {
      systematic_resample(rng);
    }
  }

  bool best_particle_pose(
    LanePFPoseEstimate &pose,
    double &best_weight,
    double &second_weight) const
  {
    if (particles_.empty() || weights_.empty()) {
      return false;
    }

    int best_idx = 0;
    best_weight = weights_[0];
    second_weight = 0.0;
    for (int i = 1; i < N_; ++i) {
      const double w = weights_[i];
      if (w > best_weight) {
        second_weight = best_weight;
        best_weight = w;
        best_idx = i;
      } else if (w > second_weight) {
        second_weight = w;
      }
    }

    const auto &p = particles_[best_idx];
    pose = {p.x, p.y, p.yaw};
    return true;
  }

  bool best_particle_pose_near(
    double ref_x,
    double ref_y,
    double ref_yaw,
    double gate_dist,
    double gate_yaw,
    LanePFPoseEstimate &pose,
    double &best_weight) const
  {
    if (particles_.empty() || weights_.empty()) {
      return false;
    }

    const double gate_dist_sq = gate_dist * gate_dist;
    int best_idx = -1;
    best_weight = -std::numeric_limits<double>::infinity();

    for (int i = 0; i < N_; ++i) {
      const double dx = particles_[i].x - ref_x;
      const double dy = particles_[i].y - ref_y;
      if ((dx * dx + dy * dy) > gate_dist_sq) {
        continue;
      }

      const double dyaw = std::abs(normalize_angle(particles_[i].yaw - ref_yaw));
      if (dyaw > gate_yaw) {
        continue;
      }

      const double w = weights_[i];
      if (w > best_weight) {
        best_weight = w;
        best_idx = i;
      }
    }

    if (best_idx < 0) {
      return false;
    }

    const auto &p = particles_[best_idx];
    pose = {p.x, p.y, p.yaw};
    return true;
  }

  bool cluster_weight_stats(
    double ref_x,
    double ref_y,
    double ref_yaw,
    double gate_dist,
    double gate_yaw,
    double &cluster_mass,
    double &cluster_rms_xy) const
  {
    if (particles_.empty() || weights_.empty()) {
      return false;
    }

    const double gate_dist_sq = gate_dist * gate_dist;
    cluster_mass = 0.0;
    double sum_wd2 = 0.0;

    for (int i = 0; i < N_; ++i) {
      const double dx = particles_[i].x - ref_x;
      const double dy = particles_[i].y - ref_y;
      if ((dx * dx + dy * dy) > gate_dist_sq) {
        continue;
      }

      const double dyaw = std::abs(normalize_angle(particles_[i].yaw - ref_yaw));
      if (dyaw > gate_yaw) {
        continue;
      }

      const double w = weights_[i];
      cluster_mass += w;
      sum_wd2 += w * (dx * dx + dy * dy);
    }

    if (cluster_mass <= 1e-12) {
      cluster_rms_xy = std::numeric_limits<double>::infinity();
      return false;
    }

    cluster_rms_xy = std::sqrt(sum_wd2 / cluster_mass);
    return true;
  }

  LanePFPoseEstimate estimate_pose() const
  {
    if (particles_.empty() || weights_.empty()) {
      return {0.0, 0.0, 0.0};
    }

    int best_idx = 0;
    double best_w = weights_[0];
    for (int i = 1; i < N_; ++i) {
      if (weights_[i] > best_w) {
        best_w = weights_[i];
        best_idx = i;
      }
    }

    const auto &seed = particles_[best_idx];
    const double dist_sq_thresh = cluster_dist_ * cluster_dist_;

    double sum_w = 0.0;
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_c = 0.0;
    double sum_s = 0.0;

    for (int i = 0; i < N_; ++i) {
      const double dx = particles_[i].x - seed.x;
      const double dy = particles_[i].y - seed.y;
      if ((dx * dx + dy * dy) > dist_sq_thresh) {
        continue;
      }

      const double dyaw = std::abs(normalize_angle(particles_[i].yaw - seed.yaw));
      if (dyaw > cluster_yaw_) {
        continue;
      }

      const double w = weights_[i];
      sum_w += w;
      sum_x += w * particles_[i].x;
      sum_y += w * particles_[i].y;
      sum_c += w * std::cos(particles_[i].yaw);
      sum_s += w * std::sin(particles_[i].yaw);
    }

    if (sum_w <= 1e-12) {
      return {seed.x, seed.y, seed.yaw};
    }

    return {
      sum_x / sum_w,
      sum_y / sum_w,
      std::atan2(sum_s, sum_c)
    };
  }

  const std::vector<Particle> &particles() const { return particles_; }
  double cluster_dist() const { return cluster_dist_; }
  double cluster_yaw() const { return cluster_yaw_; }

private:
  void systematic_resample(std::mt19937 &rng)
  {
    std::vector<Particle> new_p(N_);
    std::uniform_real_distribution<double> dist_u(0.0, 1.0 / static_cast<double>(N_));
    const double start = dist_u(rng);
    double cumsum = weights_[0];
    int j = 0;

    for (int i = 0; i < N_; ++i) {
      const double u = start + static_cast<double>(i) / static_cast<double>(N_);
      while (u > cumsum && j < N_ - 1) {
        j++;
        cumsum += weights_[j];
      }
      new_p[i] = particles_[j];
    }

    particles_ = std::move(new_p);
    std::fill(weights_.begin(), weights_.end(), 1.0 / static_cast<double>(N_));
  }

  int N_{0};
  double motion_xy_noise_base_{0.0};
  double motion_xy_noise_per_meter_{0.0};
  double motion_xy_noise_per_rad_{0.0};
  double motion_yaw_noise_base_{0.0};
  double motion_yaw_noise_per_meter_{0.0};
  double motion_yaw_noise_per_rad_{0.0};
  double init_sigma_xy_{0.0};
  double init_sigma_yaw_{0.0};
  double likelihood_gain_{1.0};
  int max_worker_threads_{1};
  double cluster_dist_{0.60};
  double cluster_yaw_{40.0 * M_PI / 180.0};

  bool initialized_{false};

  std::vector<Particle> particles_;
  std::vector<double> weights_;
  std::vector<double> new_weights_;
};

class LanePFLocalizer : public rclcpp::Node
{
public:
  LanePFLocalizer()
  : Node("LanePFLocalizer"),
    rng_(std::random_device{}())
  {
    cfg_ = load_lane_pf_config(config_file_path_);
    cfg_.publish_visual_debug_topics =
      this->declare_parameter("publish_visual_debug_topics", cfg_.publish_visual_debug_topics);
    cfg_.use_gps = this->declare_parameter("use_gps", cfg_.use_gps);
    if (cfg_.use_gps) {
      cfg_.gps_topic = this->declare_parameter("gps_topic", cfg_.gps_topic);
      cfg_.gps_position_sigma_m =
        this->declare_parameter("gps_position_sigma_m", cfg_.gps_position_sigma_m);
      cfg_.gps_position_mix =
        this->declare_parameter("gps_position_mix", cfg_.gps_position_mix);
      cfg_.gps_future_tolerance_s =
        this->declare_parameter("gps_future_tolerance_s", cfg_.gps_future_tolerance_s);
      cfg_.gps_replay_lag_s =
        this->declare_parameter("gps_replay_lag_s", cfg_.gps_replay_lag_s);
      cfg_.gps_relocalize_dist_m =
        this->declare_parameter("gps_relocalize_dist_m", cfg_.gps_relocalize_dist_m);
      cfg_.gps_relocalize_required_updates = this->declare_parameter(
        "gps_relocalize_required_updates", cfg_.gps_relocalize_required_updates);
      cfg_.gps_relocalize_cooldown_s = this->declare_parameter(
        "gps_relocalize_cooldown_s", cfg_.gps_relocalize_cooldown_s);
      cfg_.gps_drift_guard_dist_m =
        this->declare_parameter("gps_drift_guard_dist_m", cfg_.gps_drift_guard_dist_m);
      cfg_.gps_drift_guard_required_updates = this->declare_parameter(
        "gps_drift_guard_required_updates", cfg_.gps_drift_guard_required_updates);
      cfg_.gps_drift_guard_cooldown_s = this->declare_parameter(
        "gps_drift_guard_cooldown_s", cfg_.gps_drift_guard_cooldown_s);
      cfg_.gps_lane_hop_lateral_dist_m = this->declare_parameter(
        "gps_lane_hop_lateral_dist_m", cfg_.gps_lane_hop_lateral_dist_m);
      cfg_.gps_lane_hop_longitudinal_gate_m = this->declare_parameter(
        "gps_lane_hop_longitudinal_gate_m", cfg_.gps_lane_hop_longitudinal_gate_m);
      cfg_.gps_lane_hop_required_updates = this->declare_parameter(
        "gps_lane_hop_required_updates", cfg_.gps_lane_hop_required_updates);
      cfg_.gps_lane_hop_cooldown_s = this->declare_parameter(
        "gps_lane_hop_cooldown_s", cfg_.gps_lane_hop_cooldown_s);
      cfg_.gps_lane_hop_soft_reseed_fraction = this->declare_parameter(
        "gps_lane_hop_soft_reseed_fraction", cfg_.gps_lane_hop_soft_reseed_fraction);
      cfg_.gps_lane_hop_soft_reseed_sigma_m = this->declare_parameter(
        "gps_lane_hop_soft_reseed_sigma_m", cfg_.gps_lane_hop_soft_reseed_sigma_m);
      cfg_.gps_lane_hop_soft_reseed_yaw_sigma_deg = this->declare_parameter(
        "gps_lane_hop_soft_reseed_yaw_sigma_deg", cfg_.gps_lane_hop_soft_reseed_yaw_sigma_deg);
      cfg_.gps_lane_hop_soft_reseed_prior_mix = this->declare_parameter(
        "gps_lane_hop_soft_reseed_prior_mix", cfg_.gps_lane_hop_soft_reseed_prior_mix);
      cfg_.gps_lane_hop_reset_stabilized_pose = this->declare_parameter(
        "gps_lane_hop_reset_stabilized_pose", cfg_.gps_lane_hop_reset_stabilized_pose);
      cfg_.gps_soft_reseed_fraction =
        this->declare_parameter("gps_soft_reseed_fraction", cfg_.gps_soft_reseed_fraction);
      cfg_.gps_soft_reseed_sigma_m =
        this->declare_parameter("gps_soft_reseed_sigma_m", cfg_.gps_soft_reseed_sigma_m);
      cfg_.gps_soft_reseed_yaw_sigma_deg = this->declare_parameter(
        "gps_soft_reseed_yaw_sigma_deg", cfg_.gps_soft_reseed_yaw_sigma_deg);
      cfg_.gps_soft_reseed_prior_mix =
        this->declare_parameter("gps_soft_reseed_prior_mix", cfg_.gps_soft_reseed_prior_mix);
      cfg_.gps_recovery_hold_s =
        this->declare_parameter("gps_recovery_hold_s", cfg_.gps_recovery_hold_s);
      cfg_.gps_recovery_prior_sigma_m = this->declare_parameter(
        "gps_recovery_prior_sigma_m", cfg_.gps_recovery_prior_sigma_m);
      cfg_.gps_recovery_prior_mix =
        this->declare_parameter("gps_recovery_prior_mix", cfg_.gps_recovery_prior_mix);
      if (cfg_.gps_topic.empty()) cfg_.gps_topic = "/gps";
      cfg_.gps_position_sigma_m = std::max(0.03, cfg_.gps_position_sigma_m);
      cfg_.gps_position_mix = std::clamp(cfg_.gps_position_mix, 0.0, 1.0);
      cfg_.gps_future_tolerance_s = std::clamp(cfg_.gps_future_tolerance_s, 0.0, 0.5);
      cfg_.gps_replay_lag_s = std::max(0.05, cfg_.gps_replay_lag_s);
      cfg_.gps_relocalize_dist_m = std::max(0.10, cfg_.gps_relocalize_dist_m);
      cfg_.gps_relocalize_required_updates = std::max(1, cfg_.gps_relocalize_required_updates);
      cfg_.gps_relocalize_cooldown_s = std::max(0.0, cfg_.gps_relocalize_cooldown_s);
      cfg_.gps_drift_guard_dist_m = std::max(0.10, cfg_.gps_drift_guard_dist_m);
      cfg_.gps_drift_guard_required_updates = std::max(1, cfg_.gps_drift_guard_required_updates);
      cfg_.gps_drift_guard_cooldown_s = std::max(0.0, cfg_.gps_drift_guard_cooldown_s);
      cfg_.gps_lane_hop_lateral_dist_m = std::max(0.05, cfg_.gps_lane_hop_lateral_dist_m);
      cfg_.gps_lane_hop_longitudinal_gate_m = std::max(0.05, cfg_.gps_lane_hop_longitudinal_gate_m);
      cfg_.gps_lane_hop_required_updates = std::max(1, cfg_.gps_lane_hop_required_updates);
      cfg_.gps_lane_hop_cooldown_s = std::max(0.0, cfg_.gps_lane_hop_cooldown_s);
      cfg_.gps_lane_hop_soft_reseed_fraction =
        std::clamp(cfg_.gps_lane_hop_soft_reseed_fraction, 0.0, 1.0);
      cfg_.gps_lane_hop_soft_reseed_sigma_m = std::max(0.03, cfg_.gps_lane_hop_soft_reseed_sigma_m);
      cfg_.gps_lane_hop_soft_reseed_yaw_sigma_deg =
        std::max(1.0, cfg_.gps_lane_hop_soft_reseed_yaw_sigma_deg);
      cfg_.gps_lane_hop_soft_reseed_prior_mix =
        std::clamp(cfg_.gps_lane_hop_soft_reseed_prior_mix, 0.0, 1.0);
      cfg_.gps_soft_reseed_fraction = std::clamp(cfg_.gps_soft_reseed_fraction, 0.0, 1.0);
      cfg_.gps_soft_reseed_sigma_m = std::max(0.03, cfg_.gps_soft_reseed_sigma_m);
      cfg_.gps_soft_reseed_yaw_sigma_deg = std::max(1.0, cfg_.gps_soft_reseed_yaw_sigma_deg);
      cfg_.gps_soft_reseed_prior_mix = std::clamp(cfg_.gps_soft_reseed_prior_mix, 0.0, 1.0);
      cfg_.gps_recovery_hold_s = std::max(0.0, cfg_.gps_recovery_hold_s);
      cfg_.gps_recovery_prior_sigma_m = std::max(0.03, cfg_.gps_recovery_prior_sigma_m);
      cfg_.gps_recovery_prior_mix = std::clamp(cfg_.gps_recovery_prior_mix, 0.0, 1.0);
    }
    map_odom_xy_smoothing_gain_ = std::clamp(cfg_.map_odom_xy_smoothing_gain, 0.0, 1.0);
    map_odom_yaw_smoothing_gain_ = std::clamp(cfg_.map_odom_yaw_smoothing_gain, 0.0, 1.0);
    max_map_odom_xy_rate_ = std::max(0.05, cfg_.max_map_odom_xy_rate_mps);
    max_map_odom_yaw_step_ =
      std::max(0.5, cfg_.max_map_odom_yaw_step_deg) * M_PI / 180.0;
    jump_yaw_thresh_rad_ = cfg_.jump_yaw_thresh_deg * M_PI / 180.0;
    max_pose_yaw_rate_rad_s_ = cfg_.max_pose_yaw_rate_deg_s * M_PI / 180.0;
    ema_alpha_min_ = cfg_.ema_alpha_min;
    ema_alpha_max_ = cfg_.ema_alpha_max;
    particle_filter_.configure(cfg_);
    publish_filter_ = particle_filter_;

    if (cfg_.debug) {
      if (cfg_.use_gps) {
        RCLCPP_INFO(
          this->get_logger(),
          "LanePFLocalizer: config=%s, N=%d, odom_topic=%s, use_gps=%d, gps_topic=%s",
          config_file_path_.c_str(),
          cfg_.num_particles,
          cfg_.odom_topic.c_str(),
          cfg_.use_gps ? 1 : 0,
          cfg_.gps_topic.c_str());
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "LanePFLocalizer: config=%s, N=%d, odom_topic=%s",
          config_file_path_.c_str(),
          cfg_.num_particles,
          cfg_.odom_topic.c_str());
      }
    }

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local(),
      std::bind(&LanePFLocalizer::map_callback, this, _1));

    odom_sub_ = this->create_subscription<OdomMsg>(
      cfg_.odom_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&LanePFLocalizer::odom_callback, this, _1));
    lane_sub_ = this->create_subscription<LaneMsg>(
      cfg_.lane_center_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&LanePFLocalizer::lane_callback, this, _1));
    stopline_sub_ = this->create_subscription<LaneMsg>(
      "/stopline_points_base",
      rclcpp::SensorDataQoS(),
      std::bind(&LanePFLocalizer::stopline_callback, this, _1));
    path_sub_ = this->create_subscription<PathMsg>(
      cfg_.global_path_topic,
      rclcpp::QoS(10),
      std::bind(&LanePFLocalizer::path_callback, this, _1));
    if (cfg_.use_gps && cfg_.publish_visual_debug_topics) {
      gps_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/global_pose_gps_raw", 10);
    }
    if (cfg_.use_gps) {
      gps_sub_ = this->create_subscription<GpsMsg>(
        cfg_.gps_topic,
        rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        std::bind(&LanePFLocalizer::gps_callback, this, _1));
    }

    global_pose_stamped_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      cfg_.global_pose_stamped_topic, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
    if (cfg_.publish_visual_debug_topics) {
      raw_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/global_pose_pf_raw", 10);
      path_filtered_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/global_pose_pf_path_filtered", 10);
      particles_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
        "/lane_pf_particles", 10);
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

private:
  using OdomMsg = nav_msgs::msg::Odometry;
  using LaneMsg = sensor_msgs::msg::PointCloud2;
  using PathMsg = nav_msgs::msg::Path;
  using GpsMsg = geometry_msgs::msg::PoseWithCovarianceStamped;

  // cmh -> 점프 방지 추가 
  rclcpp::Time last_lane_stamp_;
  bool last_lane_stamp_valid_{false};
  int last_lane_point_count_{0};

  int jump_consistent_count_{0}; // 연속 점프 확인(선택)
  int jump_release_count_{0};
  bool jump_hold_active_{false};

  // 긴 BLOCKED 구간 후 플래시 복구로 인한 잘못된 위치 고정 방지 (시간 기반)
  rclcpp::Time last_good_lane_stamp_;          // 마지막 good (non-blocked) 프레임 시각
  bool last_good_lane_stamp_valid_{false};
  int post_bad_recovery_count_{0};             // extended bad 이후 연속 Good 프레임 수
  bool in_post_bad_recovery_{false};           // extended bad 이후 stabilization 대기 중

  bool try_init_from_path_start(const OdomMsg &odom_msg)
  {
    if (!cfg_.use_path_start_init_map_odom || !path_start_valid_ || path_start_init_done_) {
      return false;
    }

    const double odom_x = odom_msg.pose.pose.position.x;
    const double odom_y = odom_msg.pose.pose.position.y;
    const double odom_yaw = quat_to_yaw(odom_msg.pose.pose.orientation);
    const double path_yaw = normalize_angle(path_start_.yaw + cfg_.path_start_init_yaw_offset);
    map_odom_yaw_ = normalize_angle(path_yaw - odom_yaw);
    const double c = std::cos(map_odom_yaw_);
    const double s = std::sin(map_odom_yaw_);
    map_odom_x_ = path_start_.x + cfg_.path_start_init_x_offset - (c * odom_x - s * odom_y);
    map_odom_y_ = path_start_.y + cfg_.path_start_init_y_offset - (s * odom_x + c * odom_y);
    map_odom_valid_ = true;
    if (cfg_.publish_map_odom_tf) {
      publish_map_to_odom_tf(odom_msg.header.stamp);
    }

    const double map_x = c * odom_x - s * odom_y + map_odom_x_;
    const double map_y = s * odom_x + c * odom_y + map_odom_y_;
    const double map_yaw = normalize_angle(odom_yaw + map_odom_yaw_);
    particle_filter_.initialize_from_pose(map_x, map_y, map_yaw, rng_);
    // estimate_pose()의 첫 파티클 랜덤 yaw에 의존하지 않고 정확한 초기화 pose로 설정.
    // map_yaw = path_yaw (connector 방향 또는 path 방향) 그대로 유지됨.
    stabilized_pose_ = {map_x, map_y, map_yaw};
    stabilized_pose_valid_ = true;
    last_pose_stamp_ = rclcpp::Time(odom_msg.header.stamp);
    pf_state_stamp_ = rclcpp::Time(odom_msg.header.stamp);
    pf_state_stamp_valid_ = true;
    push_pf_snapshot(pf_state_stamp_);
    publish_filter_ = particle_filter_;
    publish_state_stamp_ = pf_state_stamp_;
    publish_state_stamp_valid_ = true;
    path_start_init_done_ = true;
    return true;
  }

  struct OdomPoseSample
  {
    rclcpp::Time stamp;
    double x;
    double y;
    double yaw;
  };

  struct LaneMatchMetrics
  {
    double weighted_score{0.0};
    double inlier_ratio{0.0};
    double forward_coverage{0.0};
    double total_weight{0.0};
  };

  struct GpsMeasurement
  {
    rclcpp::Time stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
    double x{0.0};
    double y{0.0};
    double position_sigma{0.0};
  };

  struct PfSnapshot
  {
    rclcpp::Time stamp;
    LaneParticleFilter filter;
  };

  void push_odom_to_buffer(const OdomMsg &odom_msg)
  {
    odom_buffer_.push_back(odom_msg);
    const rclcpp::Time newest_stamp(odom_msg.header.stamp);
    const rclcpp::Duration horizon = rclcpp::Duration::from_seconds(odom_buffer_horizon_s_);
    while (!odom_buffer_.empty()) {
      const rclcpp::Time oldest_stamp(odom_buffer_.front().header.stamp);
      if ((newest_stamp - oldest_stamp) <= horizon) {
        break;
      }
      odom_buffer_.pop_front();
    }
  }

  bool lookup_odom_pose(const rclcpp::Time &stamp, OdomPoseSample &sample) const
  {
    if (odom_buffer_.empty()) {
      return false;
    }

    auto fill_from_msg = [&](const OdomMsg &msg, OdomPoseSample &out) {
      out.stamp = rclcpp::Time(msg.header.stamp);
      out.x = msg.pose.pose.position.x;
      out.y = msg.pose.pose.position.y;
      out.yaw = quat_to_yaw(msg.pose.pose.orientation);
    };

    const rclcpp::Time first_stamp(odom_buffer_.front().header.stamp);
    const rclcpp::Time last_stamp(odom_buffer_.back().header.stamp);
    if (stamp < first_stamp || stamp > last_stamp) {
      return false;
    }

    for (std::size_t i = 0; i < odom_buffer_.size(); ++i) {
      const OdomMsg &curr = odom_buffer_[i];
      const rclcpp::Time curr_stamp(curr.header.stamp);
      if (curr_stamp == stamp) {
        fill_from_msg(curr, sample);
        return true;
      }
      if (curr_stamp > stamp) {
        if (i == 0) {
          return false;
        }
        const OdomMsg &prev = odom_buffer_[i - 1];
        const rclcpp::Time prev_stamp(prev.header.stamp);
        const double span = (curr_stamp - prev_stamp).seconds();
        if (span <= 1e-9) {
          fill_from_msg(curr, sample);
          sample.stamp = stamp;
          return true;
        }

        const double ratio = std::clamp((stamp - prev_stamp).seconds() / span, 0.0, 1.0);
        const double prev_yaw = quat_to_yaw(prev.pose.pose.orientation);
        const double curr_yaw = quat_to_yaw(curr.pose.pose.orientation);
        sample.stamp = stamp;
        sample.x = prev.pose.pose.position.x +
          ratio * (curr.pose.pose.position.x - prev.pose.pose.position.x);
        sample.y = prev.pose.pose.position.y +
          ratio * (curr.pose.pose.position.y - prev.pose.pose.position.y);
        sample.yaw = normalize_angle(
          prev_yaw + ratio * normalize_angle(curr_yaw - prev_yaw));
        return true;
      }
    }

    fill_from_msg(odom_buffer_.back(), sample);
    sample.stamp = stamp;
    return true;
  }

  bool lookup_odom_pose_or_latest(const rclcpp::Time &stamp, OdomPoseSample &sample) const
  {
    if (lookup_odom_pose(stamp, sample)) {
      return true;
    }
    if (!last_odom_valid_) {
      return false;
    }

    sample.stamp = rclcpp::Time(last_odom_.header.stamp);
    sample.x = last_odom_.pose.pose.position.x;
    sample.y = last_odom_.pose.pose.position.y;
    sample.yaw = quat_to_yaw(last_odom_.pose.pose.orientation);
    return true;
  }

  double resolve_non_gps_global_yaw(
    const rclcpp::Time &stamp,
    const LanePFPoseEstimate *fallback_pose = nullptr) const
  {
    OdomPoseSample odom_pose;
    if (map_odom_valid_ && lookup_odom_pose_or_latest(stamp, odom_pose)) {
      return normalize_angle(odom_pose.yaw + map_odom_yaw_);
    }
    if (stabilized_pose_valid_) {
      return stabilized_pose_.yaw;
    }
    if (fallback_pose != nullptr) {
      return fallback_pose->yaw;
    }
    if (path_start_valid_) {
      return path_start_.yaw;
    }
    if (last_odom_valid_) {
      return quat_to_yaw(last_odom_.pose.pose.orientation);
    }
    return 0.0;
  }

  double resolve_startup_gps_yaw(const rclcpp::Time &stamp) const
  {
    if (cfg_.use_path_start_init_map_odom && path_start_valid_) {
      return normalize_angle(path_start_.yaw + cfg_.path_start_init_yaw_offset);
    }
    return resolve_non_gps_global_yaw(stamp);
  }

  double map_odom_xy_step_limit(const rclcpp::Time &stamp) const
  {
    double dt = 1.0 / 30.0;
    if (last_map_odom_update_stamp_.nanoseconds() > 0 && stamp > last_map_odom_update_stamp_) {
      const double measured_dt = (stamp - last_map_odom_update_stamp_).seconds();
      if (std::isfinite(measured_dt) && measured_dt > 1e-4) {
        dt = std::clamp(measured_dt, 1.0 / 60.0, 0.20);
      }
    }
    return std::max(0.005, max_map_odom_xy_rate_ * dt);
  }

  void apply_bounded_map_odom_xy_update(
    double target_x,
    double target_y,
    double gain,
    const rclcpp::Time &stamp)
  {
    const double applied_gain = std::clamp(gain, 0.0, 1.0);
    double step_x = applied_gain * (target_x - map_odom_x_);
    double step_y = applied_gain * (target_y - map_odom_y_);
    const double step_norm = std::hypot(step_x, step_y);
    const double max_step_norm = map_odom_xy_step_limit(stamp);
    if (step_norm > max_step_norm && step_norm > 1e-9) {
      const double scale = max_step_norm / step_norm;
      step_x *= scale;
      step_y *= scale;
    }
    map_odom_x_ += step_x;
    map_odom_y_ += step_y;
    last_map_odom_update_stamp_ = stamp;
  }

  bool update_map_odom_from_global_pose(
    const LanePFPoseEstimate &global_pose,
    const OdomPoseSample &odom_pose,
    bool force_init,
    double confidence_gain,
    const rclcpp::Time &stamp)
  {
    const double raw_map_odom_yaw = normalize_angle(global_pose.yaw - odom_pose.yaw);
    const double c = std::cos(raw_map_odom_yaw);
    const double s = std::sin(raw_map_odom_yaw);
    const double raw_map_odom_x = global_pose.x - (c * odom_pose.x - s * odom_pose.y);
    const double raw_map_odom_y = global_pose.y - (s * odom_pose.x + c * odom_pose.y);

    if (!map_odom_valid_) {
      if (!force_init) {
        return false;
      }
      map_odom_x_ = raw_map_odom_x;
      map_odom_y_ = raw_map_odom_y;
      map_odom_yaw_ = raw_map_odom_yaw;
      map_odom_valid_ = true;
      last_map_odom_update_stamp_ = stamp;
      return true;
    }

    const double gain = std::clamp(confidence_gain, 0.05, 1.0);
    const double yaw_err = normalize_angle(raw_map_odom_yaw - map_odom_yaw_);
    const double yaw_step = std::clamp(yaw_err, -max_map_odom_yaw_step_, max_map_odom_yaw_step_);
    map_odom_yaw_ = normalize_angle(
      map_odom_yaw_ + map_odom_yaw_smoothing_gain_ * gain * yaw_step);
    apply_bounded_map_odom_xy_update(
      raw_map_odom_x,
      raw_map_odom_y,
      map_odom_xy_smoothing_gain_ * gain,
      stamp);
    return true;
  }

  bool gps_lane_unstable(const rclcpp::Time &stamp) const
  {
    if (!last_lane_stamp_valid_) {
      return true;
    }
    const double age = (stamp - last_lane_stamp_).seconds();
    const bool lane_fresh = (age >= 0.0) && (age <= cfg_.lane_fresh_timeout_s);
    const bool lane_enough_points =
      (last_lane_point_count_ >= cfg_.lane_min_points_for_update);
    return (!lane_fresh) || (!lane_enough_points);
  }

  bool gps_recovery_hold_active(const rclcpp::Time &stamp) const
  {
    if (!cfg_.use_gps || !last_gps_valid_ || !last_gps_relocalize_stamp_valid_) {
      return false;
    }
    if (cfg_.gps_recovery_hold_s <= 1e-6) {
      return false;
    }

    const double since_recovery = (stamp - last_gps_relocalize_stamp_).seconds();
    if (since_recovery < 0.0 || since_recovery > cfg_.gps_recovery_hold_s) {
      return false;
    }

    const double gps_age = (stamp - last_gps_.stamp).seconds();
    if (gps_age < -cfg_.gps_future_tolerance_s || gps_age > cfg_.gps_replay_lag_s) {
      return false;
    }
    return true;
  }

  void apply_recent_gps_hold_prior(LaneParticleFilter &filter, const rclcpp::Time &stamp)
  {
    if (!gps_recovery_hold_active(stamp)) {
      return;
    }

    filter.apply_position_prior(
      last_gps_.x,
      last_gps_.y,
      std::min(last_gps_.position_sigma, cfg_.gps_recovery_prior_sigma_m),
      cfg_.gps_recovery_prior_mix);
  }

  void finalize_gps_reset(
    const GpsMeasurement &gps,
    const LanePFPoseEstimate &reset_pose,
    const char *reason)
  {
    particle_filter_.initialize_from_pose(reset_pose.x, reset_pose.y, reset_pose.yaw, rng_);
    pf_state_stamp_ = gps.stamp;
    pf_state_stamp_valid_ = true;
    pf_history_.clear();
    push_pf_snapshot(pf_state_stamp_);
    reset_publish_filter_to_pf_state();
    stabilized_pose_valid_ = false;
    prev_best_weight_valid_ = false;
    jump_consistent_count_ = 0;
    jump_release_count_ = 0;
    jump_hold_active_ = false;
    last_good_lane_stamp_valid_ = false;
    post_bad_recovery_count_ = 0;
    in_post_bad_recovery_ = false;
    gps_relocalize_count_ = 0;
    gps_drift_guard_count_ = 0;
    last_gps_relocalize_stamp_ = gps.stamp;
    last_gps_relocalize_stamp_valid_ = true;
    path_start_init_done_ = true;

    OdomPoseSample odom_pose;
    if (lookup_odom_pose_or_latest(gps.stamp, odom_pose) &&
        update_map_odom_from_global_pose(reset_pose, odom_pose, true, 1.0, gps.stamp) &&
        cfg_.publish_map_odom_tf)
    {
      publish_map_to_odom_tf(gps.stamp);
    }

    if (cfg_.debug) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "[gps] %s at (%.3f, %.3f) sigma=%.3f",
        reason,
        gps.x,
        gps.y,
        gps.position_sigma);
    }
  }

  bool apply_gps_soft_recovery(
    const GpsMeasurement &gps,
    LaneParticleFilter &filter,
    const LanePFPoseEstimate &recover_pose,
    const rclcpp::Time &measurement_stamp,
    const rclcpp::Time &target_pf_stamp,
    const char *reason,
    double reseed_fraction,
    double reseed_sigma_m,
    double reseed_yaw_sigma_deg,
    double reseed_prior_mix,
    bool reset_stabilized_pose)
  {
    filter.inject_pose_hypothesis(
      gps.x,
      gps.y,
      recover_pose.yaw,
      reseed_fraction,
      reseed_sigma_m,
      reseed_yaw_sigma_deg * M_PI / 180.0,
      rng_);
    filter.reset_new_weights_from_current();
    filter.apply_position_prior(
      gps.x,
      gps.y,
      std::min(gps.position_sigma, reseed_sigma_m),
      std::max(cfg_.gps_position_mix, reseed_prior_mix));
    filter.normalize_weights(
      cfg_.reset_on_weight_collapse,
      last_odom_valid_,
      last_odom_,
      rng_);
    filter.resample_if_needed(rng_);

    if (target_pf_stamp > measurement_stamp &&
        !predict_filter_to_stamp(filter, measurement_stamp, target_pf_stamp))
    {
      if (cfg_.debug) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          2000,
          "Skipping GPS soft recovery forward replay from %.3f to %.3f",
          measurement_stamp.seconds(),
          target_pf_stamp.seconds());
      }
      return false;
    }

    particle_filter_ = std::move(filter);
    pf_state_stamp_ = target_pf_stamp;
    pf_state_stamp_valid_ = true;
    pf_history_.clear();
    push_pf_snapshot(pf_state_stamp_);
    reset_publish_filter_to_pf_state();
    if (reset_stabilized_pose) {
      stabilized_pose_valid_ = false;
      prev_best_weight_valid_ = false;
    }

    gps_relocalize_count_ = 0;
    gps_drift_guard_count_ = 0;
    gps_lane_hop_count_ = 0;
    jump_consistent_count_ = 0;
    jump_release_count_ = 0;
    jump_hold_active_ = false;
    last_good_lane_stamp_valid_ = false;
    post_bad_recovery_count_ = 0;
    in_post_bad_recovery_ = false;
    last_gps_relocalize_stamp_ = gps.stamp;
    last_gps_relocalize_stamp_valid_ = true;

    OdomPoseSample odom_pose;
    if (lookup_odom_pose_or_latest(target_pf_stamp, odom_pose) &&
        update_map_odom_from_global_pose(
          LanePFPoseEstimate{gps.x, gps.y, recover_pose.yaw},
          odom_pose,
          true,
          0.70,
          target_pf_stamp) &&
        cfg_.publish_map_odom_tf)
    {
      publish_map_to_odom_tf(target_pf_stamp);
    }

    if (cfg_.debug) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "[gps] %s via soft recovery at (%.3f, %.3f) without PF hard reset",
        reason,
        gps.x,
        gps.y);
    }
    return true;
  }

  bool predict_filter_to_stamp(
    LaneParticleFilter &filter,
    const rclcpp::Time &from_stamp,
    const rclcpp::Time &to_stamp)
  {
    if (to_stamp <= from_stamp) {
      return true;
    }

    OdomPoseSample prev_pose;
    OdomPoseSample next_pose;
    if (!lookup_odom_pose(from_stamp, prev_pose) || !lookup_odom_pose(to_stamp, next_pose)) {
      return false;
    }

    std::vector<OdomPoseSample> poses;
    poses.reserve(odom_buffer_.size() + 2);
    poses.push_back(prev_pose);
    for (const auto &odom_msg : odom_buffer_) {
      const rclcpp::Time stamp(odom_msg.header.stamp);
      if (stamp <= from_stamp || stamp >= to_stamp) {
        continue;
      }
      poses.push_back(OdomPoseSample{
          stamp,
          odom_msg.pose.pose.position.x,
          odom_msg.pose.pose.position.y,
          quat_to_yaw(odom_msg.pose.pose.orientation)});
    }
    poses.push_back(next_pose);

    for (std::size_t i = 1; i < poses.size(); ++i) {
      const auto &prev = poses[i - 1];
      const auto &curr = poses[i];
      if (curr.stamp <= prev.stamp) {
        continue;
      }

      const double dx_world = curr.x - prev.x;
      const double dy_world = curr.y - prev.y;
      const double dyaw = normalize_angle(curr.yaw - prev.yaw);
      const double c_prev = std::cos(prev.yaw);
      const double s_prev = std::sin(prev.yaw);
      const double dx_local = c_prev * dx_world + s_prev * dy_world;
      const double dy_local = -s_prev * dx_world + c_prev * dy_world;
      filter.predict(dx_local, dy_local, dyaw, rng_);
    }

    return true;
  }

  bool propagate_pose_with_odom(
    LanePFPoseEstimate &pose,
    const rclcpp::Time &from_stamp,
    const rclcpp::Time &to_stamp) const
  {
    if (to_stamp <= from_stamp) {
      return true;
    }

    OdomPoseSample prev_pose;
    OdomPoseSample next_pose;
    if (!lookup_odom_pose(from_stamp, prev_pose) || !lookup_odom_pose(to_stamp, next_pose)) {
      return false;
    }

    std::vector<OdomPoseSample> poses;
    poses.reserve(odom_buffer_.size() + 2);
    poses.push_back(prev_pose);
    for (const auto &odom_msg : odom_buffer_) {
      const rclcpp::Time stamp(odom_msg.header.stamp);
      if (stamp <= from_stamp || stamp >= to_stamp) {
        continue;
      }
      poses.push_back(OdomPoseSample{
          stamp,
          odom_msg.pose.pose.position.x,
          odom_msg.pose.pose.position.y,
          quat_to_yaw(odom_msg.pose.pose.orientation)});
    }
    poses.push_back(next_pose);

    for (std::size_t i = 1; i < poses.size(); ++i) {
      const auto &prev = poses[i - 1];
      const auto &curr = poses[i];
      if (curr.stamp <= prev.stamp) {
        continue;
      }

      const double dx_world = curr.x - prev.x;
      const double dy_world = curr.y - prev.y;
      const double dyaw = normalize_angle(curr.yaw - prev.yaw);
      const double c_prev = std::cos(prev.yaw);
      const double s_prev = std::sin(prev.yaw);
      const double dx_local = c_prev * dx_world + s_prev * dy_world;
      const double dy_local = -s_prev * dx_world + c_prev * dy_world;

      const double c_pose = std::cos(pose.yaw);
      const double s_pose = std::sin(pose.yaw);
      pose.x += c_pose * dx_local - s_pose * dy_local;
      pose.y += s_pose * dx_local + c_pose * dy_local;
      pose.yaw = normalize_angle(pose.yaw + dyaw);
    }

    return true;
  }

  void reset_publish_filter_to_pf_state()
  {
    publish_filter_ = particle_filter_;
    publish_state_stamp_ = pf_state_stamp_;
    publish_state_stamp_valid_ = pf_state_stamp_valid_;
  }

  void prune_pf_history(const rclcpp::Time &newest_stamp)
  {
    const rclcpp::Duration horizon = rclcpp::Duration::from_seconds(pf_history_horizon_s_);
    while (!pf_history_.empty()) {
      if ((newest_stamp - pf_history_.front().stamp) <= horizon) {
        break;
      }
      pf_history_.pop_front();
    }
  }

  void push_pf_snapshot(const rclcpp::Time &stamp)
  {
    if (!particle_filter_.initialized()) {
      return;
    }

    if (!pf_history_.empty()) {
      const double dt = (stamp - pf_history_.back().stamp).seconds();
      if (dt >= 0.0 && dt < pf_snapshot_period_s_) {
        pf_history_.back().stamp = stamp;
        pf_history_.back().filter = particle_filter_;
        prune_pf_history(stamp);
        return;
      }
    }

    pf_history_.push_back(PfSnapshot{stamp, particle_filter_});
    prune_pf_history(stamp);
  }

  bool lookup_pf_snapshot(
    const rclcpp::Time &stamp,
    LaneParticleFilter &filter,
    rclcpp::Time &snapshot_stamp) const
  {
    for (auto it = pf_history_.rbegin(); it != pf_history_.rend(); ++it) {
      if (it->stamp <= stamp) {
        filter = it->filter;
        snapshot_stamp = it->stamp;
        return true;
      }
    }
    return false;
  }

  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(pf_mutex_);

    if (map_lut_ready_) {
      if (cfg_.debug && !warned_map_republish_) {
        RCLCPP_INFO(
          this->get_logger(),
          "[map] static map re-published, skip LUT rebuild");
        warned_map_republish_ = true;
      }
      return;
    }

    map_model_.update(
      *msg, cfg_.occ_high, cfg_.occ_mid, cfg_.likelihood_sigma, cfg_.init_allow_unknown);
    if (map_model_.has_map()) {
      map_lut_ready_ = true;
      if (cfg_.debug) {
        RCLCPP_INFO(
          this->get_logger(),
          "[map] lut built once, cells=%zu", msg->data.size());
      }
    } else {
      RCLCPP_WARN(this->get_logger(), "[map] invalid map, LUT build skipped");
    }

    // stopline 맵 로드: stopline_mask.png → stopline_map_model_
    if (!cfg_.stopline_mask_path.empty()) {
      // 절대 경로가 아니면 perception 패키지 share/maps/ 기준으로 해석
      std::string resolved_path = cfg_.stopline_mask_path;
      if (resolved_path[0] != '/') {
        resolved_path = ament_index_cpp::get_package_share_directory("perception")
          + "/maps/" + resolved_path;
      }
      cv::Mat mask = cv::imread(resolved_path, cv::IMREAD_GRAYSCALE);
      if (mask.empty()) {
        RCLCPP_WARN(this->get_logger(),
          "[map] stopline mask '%s' 로드 실패. 정지선 분리 매칭 비활성화.",
          resolved_path.c_str());
      } else {
        cv::flip(mask, mask, 0);   // align with OccupancyGrid y-axis (flipped at publish)
        stopline_map_model_.update_from_mask(
          mask,
          msg->info.resolution,
          msg->info.origin.position.x,
          msg->info.origin.position.y,
          cfg_.stopline_likelihood_sigma);
        RCLCPP_INFO(this->get_logger(),
          "[map] stopline mask 로드 완료: %s  (%dx%d px)",
          resolved_path.c_str(), mask.cols, mask.rows);
      }
    }
  }

  void odom_callback(const OdomMsg::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(pf_mutex_);
    push_odom_to_buffer(*msg);
    process_odometry(*msg);

    if (!particle_filter_.initialized()) {
      return;
    }

    // Publish continuously at odometry rate, even when lane updates are missing.
    publish_estimated_pose(msg->header.stamp);
  }

  void gps_callback(const GpsMsg::SharedPtr gps_msg)
  {
    if (!cfg_.use_gps || !gps_msg) {
      return;
    }

    std::lock_guard<std::mutex> lock(pf_mutex_);

    if (!warned_gps_frame_ &&
        !gps_msg->header.frame_id.empty() &&
        gps_msg->header.frame_id != cfg_.tf_parent_frame)
    {
      RCLCPP_WARN(
        this->get_logger(),
        "gps pose frame is '%s' (expected '%s')",
        gps_msg->header.frame_id.c_str(),
        cfg_.tf_parent_frame.c_str());
      warned_gps_frame_ = true;
    }
    if (!gps_msg->header.frame_id.empty() &&
        gps_msg->header.frame_id != cfg_.tf_parent_frame)
    {
      return;
    }

    geometry_msgs::msg::PoseStamped gps_pose_msg;
    gps_pose_msg.header = gps_msg->header;
    gps_pose_msg.pose = gps_msg->pose.pose;
    if (gps_pose_pub_) {
      gps_pose_pub_->publish(gps_pose_msg);
    }

    GpsMeasurement gps;
    gps.stamp = rclcpp::Time(gps_msg->header.stamp);
    gps.x = gps_msg->pose.pose.position.x;
    gps.y = gps_msg->pose.pose.position.y;
    gps.position_sigma = cfg_.gps_position_sigma_m;

    const double cov_x = gps_msg->pose.covariance[0];
    const double cov_y = gps_msg->pose.covariance[7];
    double position_cov = 0.0;
    if (std::isfinite(cov_x) && cov_x > 0.0) {
      position_cov = std::max(position_cov, cov_x);
    }
    if (std::isfinite(cov_y) && cov_y > 0.0) {
      position_cov = std::max(position_cov, cov_y);
    }
    if (position_cov > 0.0) {
      gps.position_sigma = std::max(gps.position_sigma, std::sqrt(position_cov));
    }

    if (last_odom_valid_) {
      const rclcpp::Time latest_odom_stamp(last_odom_.header.stamp);
      const double future_dt = (gps.stamp - latest_odom_stamp).seconds();
      if (future_dt > cfg_.gps_future_tolerance_s) {
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Skipping GPS update: stamp is %.1f ms ahead of latest odom",
            future_dt * 1000.0);
        }
        return;
      }
      if (future_dt > 0.0) {
        gps.stamp = latest_odom_stamp;
      }
    }

    last_gps_ = gps;
    last_gps_valid_ = true;

    if (!particle_filter_.initialized()) {
      if (cfg_.use_path_start_init_map_odom && !path_start_valid_) {
        if (cfg_.debug) {
          RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "[gps] delaying startup GPS init until global path start yaw is available");
        }
        return;
      }
      return;
    }

    LaneParticleFilter measurement_filter = particle_filter_;
    rclcpp::Time measurement_stamp = pf_state_stamp_;
    rclcpp::Time target_pf_stamp = pf_state_stamp_;

    if (pf_state_stamp_valid_ && gps.stamp < pf_state_stamp_) {
      const double late_dt = (pf_state_stamp_ - gps.stamp).seconds();
      if (late_dt > cfg_.gps_replay_lag_s) {
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Skipping stale GPS update: lag=%.3f s exceeds replay limit %.3f s",
            late_dt,
            cfg_.gps_replay_lag_s);
        }
        return;
      }

      if (!lookup_pf_snapshot(gps.stamp, measurement_filter, measurement_stamp)) {
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Skipping late GPS update: no PF snapshot for gps_stamp=%.3f",
            gps.stamp.seconds());
        }
        return;
      }

      if (gps.stamp > measurement_stamp &&
          !predict_filter_to_stamp(measurement_filter, measurement_stamp, gps.stamp))
      {
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Skipping late GPS update: missing odom replay from %.3f to %.3f",
            measurement_stamp.seconds(),
            gps.stamp.seconds());
        }
        return;
      }
      measurement_stamp = gps.stamp;
    } else if (pf_state_stamp_valid_ && gps.stamp > pf_state_stamp_) {
      if (!predict_filter_to_stamp(measurement_filter, pf_state_stamp_, gps.stamp)) {
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Skipping GPS update: missing odom replay from %.3f to %.3f",
            pf_state_stamp_.seconds(),
            gps.stamp.seconds());
        }
        return;
      }
      measurement_stamp = gps.stamp;
      target_pf_stamp = gps.stamp;
    }

    const LanePFPoseEstimate pose_before_update = measurement_filter.estimate_pose();
    const double residual_x = gps.x - pose_before_update.x;
    const double residual_y = gps.y - pose_before_update.y;
    const double residual_dist = std::hypot(residual_x, residual_y);
    const double residual_yaw = resolve_non_gps_global_yaw(gps.stamp, &pose_before_update);
    const double cos_yaw = std::cos(residual_yaw);
    const double sin_yaw = std::sin(residual_yaw);
    const double residual_longitudinal = cos_yaw * residual_x + sin_yaw * residual_y;
    const double residual_lateral = -sin_yaw * residual_x + cos_yaw * residual_y;
    const bool lane_unstable = gps_lane_unstable(gps.stamp);
    bool relocalize_candidate =
      lane_unstable && (residual_dist >= cfg_.gps_relocalize_dist_m);
    bool drift_guard_candidate = (residual_dist >= cfg_.gps_drift_guard_dist_m);
    bool lane_hop_candidate =
      (std::abs(residual_lateral) >= cfg_.gps_lane_hop_lateral_dist_m) &&
      (std::abs(residual_longitudinal) <= cfg_.gps_lane_hop_longitudinal_gate_m);
    bool drift_guard_blocked_by_cooldown = false;
    bool lane_hop_blocked_by_cooldown = false;

    if (last_gps_relocalize_stamp_valid_) {
      const double cooldown_dt = (gps.stamp - last_gps_relocalize_stamp_).seconds();
      if (cooldown_dt >= 0.0 && cooldown_dt < cfg_.gps_relocalize_cooldown_s) {
        relocalize_candidate = false;
      }
      if (cooldown_dt >= 0.0 && cooldown_dt < cfg_.gps_drift_guard_cooldown_s) {
        drift_guard_candidate = false;
        drift_guard_blocked_by_cooldown = true;
      }
      if (cooldown_dt >= 0.0 && cooldown_dt < cfg_.gps_lane_hop_cooldown_s) {
        lane_hop_candidate = false;
        lane_hop_blocked_by_cooldown = true;
      }
    }

    if (relocalize_candidate) {
      gps_relocalize_count_++;
    } else {
      gps_relocalize_count_ = 0;
    }
    if (drift_guard_candidate) {
      gps_drift_guard_count_++;
    } else {
      gps_drift_guard_count_ = 0;
    }
    if (lane_hop_candidate) {
      gps_lane_hop_count_++;
    } else {
      gps_lane_hop_count_ = 0;
    }

    const bool lane_hop_confirmed =
      lane_hop_candidate &&
      (gps_lane_hop_count_ >= cfg_.gps_lane_hop_required_updates);

    if (lane_hop_confirmed)
    {
      if (apply_gps_soft_recovery(
            gps,
            measurement_filter,
            LanePFPoseEstimate{gps.x, gps.y, residual_yaw},
            measurement_stamp,
            target_pf_stamp,
            "lane-hop corrected PF from GPS",
            cfg_.gps_lane_hop_soft_reseed_fraction,
            cfg_.gps_lane_hop_soft_reseed_sigma_m,
            cfg_.gps_lane_hop_soft_reseed_yaw_sigma_deg,
            cfg_.gps_lane_hop_soft_reseed_prior_mix,
            cfg_.gps_lane_hop_reset_stabilized_pose))
      {
        return;
      }
    }

    if (drift_guard_candidate &&
        gps_drift_guard_count_ >= cfg_.gps_drift_guard_required_updates)
    {
      if (apply_gps_soft_recovery(
            gps,
            measurement_filter,
            LanePFPoseEstimate{gps.x, gps.y, residual_yaw},
            measurement_stamp,
            target_pf_stamp,
            "drift-corrected PF from GPS",
            cfg_.gps_soft_reseed_fraction,
            cfg_.gps_soft_reseed_sigma_m,
            cfg_.gps_soft_reseed_yaw_sigma_deg,
            cfg_.gps_soft_reseed_prior_mix,
            false))
      {
        return;
      }
    }

    if (relocalize_candidate &&
        gps_relocalize_count_ >= cfg_.gps_relocalize_required_updates)
    {
      if (apply_gps_soft_recovery(
            gps,
            measurement_filter,
            LanePFPoseEstimate{gps.x, gps.y, residual_yaw},
            measurement_stamp,
            target_pf_stamp,
            "recovered PF from GPS",
            cfg_.gps_soft_reseed_fraction,
            cfg_.gps_soft_reseed_sigma_m,
            cfg_.gps_soft_reseed_yaw_sigma_deg,
            cfg_.gps_soft_reseed_prior_mix,
            false))
      {
        return;
      }
    }

    measurement_filter.reset_new_weights_from_current();
    double gps_sigma_for_prior = gps.position_sigma;
    double gps_mix_for_prior = cfg_.gps_position_mix;
    if (drift_guard_blocked_by_cooldown || lane_hop_blocked_by_cooldown ||
        gps_recovery_hold_active(gps.stamp) || lane_hop_confirmed)
    {
      gps_sigma_for_prior = std::min(gps_sigma_for_prior, cfg_.gps_recovery_prior_sigma_m);
      gps_mix_for_prior = std::max(gps_mix_for_prior, cfg_.gps_recovery_prior_mix);
    }
    measurement_filter.apply_position_prior(
      gps.x,
      gps.y,
      gps_sigma_for_prior,
      gps_mix_for_prior);
    measurement_filter.normalize_weights(
      cfg_.reset_on_weight_collapse,
      last_odom_valid_,
      last_odom_,
      rng_);
    measurement_filter.resample_if_needed(rng_);

    if (target_pf_stamp > measurement_stamp &&
        !predict_filter_to_stamp(measurement_filter, measurement_stamp, target_pf_stamp))
    {
      if (cfg_.debug) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          2000,
          "Skipping GPS update forward replay from %.3f to %.3f",
          measurement_stamp.seconds(),
          target_pf_stamp.seconds());
      }
      return;
    }

    particle_filter_ = std::move(measurement_filter);
    pf_state_stamp_ = target_pf_stamp;
    pf_state_stamp_valid_ = true;
    pf_history_.clear();
    push_pf_snapshot(pf_state_stamp_);
    reset_publish_filter_to_pf_state();

    if (cfg_.debug) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "[gps] prior residual=(%.3f, %.3f) dist=%.3f lat=%.3f lon=%.3f sigma=%.3f mix=%.2f lane_unstable=%d relocalize=%d/%d drift_guard=%d/%d lane_hop=%d/%d confirmed=%d",
        residual_x,
        residual_y,
        residual_dist,
        residual_lateral,
        residual_longitudinal,
        gps_sigma_for_prior,
        gps_mix_for_prior,
        lane_unstable ? 1 : 0,
        gps_relocalize_count_,
        cfg_.gps_relocalize_required_updates,
        gps_drift_guard_count_,
        cfg_.gps_drift_guard_required_updates,
        gps_lane_hop_count_,
        cfg_.gps_lane_hop_required_updates,
        lane_hop_confirmed ? 1 : 0);
    }
  }

  // /stopline_points_base 수신 → stopline_buffer_ 업데이트만 수행.
  // PF 업데이트는 lane_callback 내에서 수행된다.
  void stopline_callback(const LaneMsg::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(pf_mutex_);
    stopline_buffer_.update(
      *msg,
      cfg_.max_stopline_points,
      cfg_.stopline_point_min_forward_x,
      cfg_.stopline_point_max_forward_x,
      cfg_.stopline_point_max_abs_lateral_y,
      true,
      cfg_.stopline_x_bin_width,
      cfg_.stopline_min_cluster_points,
      cfg_.stopline_symmetry_y_threshold);
    last_stopline_stamp_ = rclcpp::Time(msg->header.stamp);
    last_stopline_stamp_valid_ = true;
  }

  // lane_points_base 처리 및 particle filter 업데이트

  void lane_callback(const LaneMsg::SharedPtr lane_msg)
  {
    const rclcpp::Time lane_stamp(lane_msg->header.stamp);
    rclcpp::Time effective_lane_stamp = lane_stamp;
    LaneParticleFilter measurement_filter;
    rclcpp::Time measurement_stamp;
    rclcpp::Time target_pf_stamp;
    LanePFMapModel local_map_model;
    LanePFMapModel local_stopline_map_model;
    std::vector<LanePointView::Point> local_lane_points;
    LanePointView local_lane_view;
    std::vector<LanePointView::Point> local_stopline_points;
    LanePointView local_stopline_view;
    std::vector<LanePFPoseEstimate> local_path_points;
    int local_last_path_nearest_idx = 0;
    bool local_last_path_nearest_idx_valid = false;
    LanePFPoseEstimate local_last_good_pose{0.0, 0.0, 0.0};
    bool local_last_good_pose_valid = false;
    bool local_last_odom_valid = false;
    OdomMsg local_last_odom;
    std::deque<OdomMsg> local_odom_buffer;
    bool local_map_odom_valid = false;
    double local_map_odom_yaw = 0.0;
    bool local_last_gps_valid = false;
    GpsMeasurement local_last_gps;
    rclcpp::Time local_last_gps_relocalize_stamp;
    bool local_last_gps_relocalize_stamp_valid = false;
    int local_low_confidence_path_recovery_count = 0;
    std::mt19937 local_rng;

    {
      std::lock_guard<std::mutex> lock(pf_mutex_);

      if (!particle_filter_.initialized() || !map_model_.has_map()) {
        return;
      }

      if (!warned_lane_frame_ &&
          !lane_msg->header.frame_id.empty() &&
          lane_msg->header.frame_id != "base_link")
      {
        RCLCPP_WARN(
          this->get_logger(),
          "[PF] 차선 포인트 프레임 오류: '%s' (base_link 필요)",
          lane_msg->header.frame_id.c_str());
        warned_lane_frame_ = true;
      }

      if (!lane_buffer_.update(
            *lane_msg,
            cfg_.max_lane_points,
            cfg_.lane_point_min_forward_x,
            cfg_.lane_point_max_forward_x,
            cfg_.lane_point_max_abs_lateral_y,
            cfg_.filter_partial_stoplines,
            cfg_.stopline_x_bin_width,
            cfg_.stopline_min_cluster_points,
            cfg_.stopline_symmetry_y_threshold))
      {
        return;
      }

      if (last_odom_valid_) {
        const rclcpp::Time latest_odom_stamp(last_odom_.header.stamp);
        const double future_dt = (lane_stamp - latest_odom_stamp).seconds();
        if (future_dt > 0.0 && future_dt <= lane_future_tolerance_s_) {
          effective_lane_stamp = latest_odom_stamp;
          if (cfg_.debug) {
            RCLCPP_WARN_THROTTLE(
              this->get_logger(),
              *this->get_clock(),
              2000,
              "Lane stamp is %.1f ms ahead of latest odom; clamping to odom time",
              future_dt * 1000.0);
          }
        }
      }

      measurement_filter = particle_filter_;
      measurement_stamp = pf_state_stamp_;
      target_pf_stamp = pf_state_stamp_;

      if (pf_state_stamp_valid_ && effective_lane_stamp < pf_state_stamp_) {
        const double late_dt = (pf_state_stamp_ - effective_lane_stamp).seconds();
        if (late_dt > max_lane_replay_lag_s_) {
          if (cfg_.debug) {
            RCLCPP_WARN_THROTTLE(
              this->get_logger(),
              *this->get_clock(),
              2000,
              "Skipping stale lane update: lag=%.3f s exceeds replay limit %.3f s",
              late_dt,
              max_lane_replay_lag_s_);
          }
          return;
        }

        if (!lookup_pf_snapshot(effective_lane_stamp, measurement_filter, measurement_stamp)) {
          if (cfg_.debug) {
            RCLCPP_WARN_THROTTLE(
              this->get_logger(),
              *this->get_clock(),
              2000,
              "Skipping late lane update: no PF snapshot for lane_stamp=%.3f (pf_stamp=%.3f)",
              effective_lane_stamp.seconds(),
              pf_state_stamp_.seconds());
          }
          return;
        }
      } else if (pf_state_stamp_valid_ && effective_lane_stamp > pf_state_stamp_) {
        target_pf_stamp = effective_lane_stamp;
      }

      const auto &lane_view = lane_buffer_.view();
      if (lane_view.points == nullptr || lane_view.points->empty()) {
        return;
      }
      local_lane_points = *lane_view.points;
      local_lane_view.points = &local_lane_points;
      local_lane_view.step = lane_view.step;
      local_lane_view.points_to_use = lane_view.points_to_use;
      local_lane_view.total = lane_view.total;

      local_map_model = map_model_;
      local_stopline_map_model = stopline_map_model_;

      // stopline buffer 복사 (최신 stopline points)
      const double stopline_max_age_s = 0.5;
      const bool stopline_fresh = last_stopline_stamp_valid_ &&
        (rclcpp::Time(lane_msg->header.stamp) - last_stopline_stamp_).seconds()
          < stopline_max_age_s;
      if (stopline_fresh) {
        const LanePointView &sl_view = stopline_buffer_.view();
        if (!sl_view.empty() && sl_view.points != nullptr) {
          local_stopline_points = *sl_view.points;
          local_stopline_view.points = &local_stopline_points;
          local_stopline_view.step = sl_view.step;
          local_stopline_view.points_to_use = sl_view.points_to_use;
          local_stopline_view.total = sl_view.total;
        }
      }

      local_path_points = path_points_;
      local_last_path_nearest_idx = last_path_nearest_idx_;
      local_last_path_nearest_idx_valid = last_path_nearest_idx_valid_;
      local_last_good_pose = last_good_stabilized_pose_;
      local_last_good_pose_valid = last_good_stabilized_pose_valid_;
      local_last_odom_valid = last_odom_valid_;
      local_last_odom = last_odom_;
      local_odom_buffer = odom_buffer_;
      local_map_odom_valid = map_odom_valid_;
      local_map_odom_yaw = map_odom_yaw_;
      local_last_gps_valid = last_gps_valid_;
      local_last_gps = last_gps_;
      local_last_gps_relocalize_stamp = last_gps_relocalize_stamp_;
      local_last_gps_relocalize_stamp_valid = last_gps_relocalize_stamp_valid_;
      local_low_confidence_path_recovery_count = low_confidence_path_recovery_count_;
      local_rng = rng_;
    }

    auto lookup_local_odom_pose =
      [&](const rclcpp::Time &stamp, OdomPoseSample &sample) -> bool {
        if (local_odom_buffer.empty()) {
          return false;
        }

        auto fill_from_msg = [&](const OdomMsg &msg, OdomPoseSample &out) {
          out.stamp = rclcpp::Time(msg.header.stamp);
          out.x = msg.pose.pose.position.x;
          out.y = msg.pose.pose.position.y;
          out.yaw = quat_to_yaw(msg.pose.pose.orientation);
        };

        const rclcpp::Time first_stamp(local_odom_buffer.front().header.stamp);
        const rclcpp::Time last_stamp(local_odom_buffer.back().header.stamp);
        if (stamp < first_stamp || stamp > last_stamp) {
          return false;
        }

        for (std::size_t i = 0; i < local_odom_buffer.size(); ++i) {
          const OdomMsg &curr = local_odom_buffer[i];
          const rclcpp::Time curr_stamp(curr.header.stamp);
          if (curr_stamp == stamp) {
            fill_from_msg(curr, sample);
            return true;
          }
          if (curr_stamp > stamp) {
            if (i == 0) {
              return false;
            }
            const OdomMsg &prev = local_odom_buffer[i - 1];
            const rclcpp::Time prev_stamp(prev.header.stamp);
            const double span = (curr_stamp - prev_stamp).seconds();
            if (span <= 1e-9) {
              fill_from_msg(curr, sample);
              sample.stamp = stamp;
              return true;
            }

            const double ratio = std::clamp((stamp - prev_stamp).seconds() / span, 0.0, 1.0);
            const double prev_yaw = quat_to_yaw(prev.pose.pose.orientation);
            const double curr_yaw = quat_to_yaw(curr.pose.pose.orientation);
            sample.stamp = stamp;
            sample.x = prev.pose.pose.position.x +
              ratio * (curr.pose.pose.position.x - prev.pose.pose.position.x);
            sample.y = prev.pose.pose.position.y +
              ratio * (curr.pose.pose.position.y - prev.pose.pose.position.y);
            sample.yaw = normalize_angle(
              prev_yaw + ratio * normalize_angle(curr_yaw - prev_yaw));
            return true;
          }
        }

        fill_from_msg(local_odom_buffer.back(), sample);
        sample.stamp = stamp;
        return true;
      };

    auto predict_local_filter_to_stamp =
      [&](LaneParticleFilter &filter,
          const rclcpp::Time &from_stamp,
          const rclcpp::Time &to_stamp) -> bool {
        if (to_stamp <= from_stamp) {
          return true;
        }

        OdomPoseSample prev_pose;
        OdomPoseSample next_pose;
        if (!lookup_local_odom_pose(from_stamp, prev_pose) ||
            !lookup_local_odom_pose(to_stamp, next_pose))
        {
          return false;
        }

        std::vector<OdomPoseSample> poses;
        poses.reserve(local_odom_buffer.size() + 2);
        poses.push_back(prev_pose);
        for (const auto &odom_msg : local_odom_buffer) {
          const rclcpp::Time stamp(odom_msg.header.stamp);
          if (stamp <= from_stamp || stamp >= to_stamp) {
            continue;
          }
          poses.push_back(OdomPoseSample{
              stamp,
              odom_msg.pose.pose.position.x,
              odom_msg.pose.pose.position.y,
              quat_to_yaw(odom_msg.pose.pose.orientation)});
        }
        poses.push_back(next_pose);

        for (std::size_t i = 1; i < poses.size(); ++i) {
          const auto &prev = poses[i - 1];
          const auto &curr = poses[i];
          if (curr.stamp <= prev.stamp) {
            continue;
          }

          const double dx_world = curr.x - prev.x;
          const double dy_world = curr.y - prev.y;
          const double dyaw = normalize_angle(curr.yaw - prev.yaw);
          const double c_prev = std::cos(prev.yaw);
          const double s_prev = std::sin(prev.yaw);
          const double dx_local = c_prev * dx_world + s_prev * dy_world;
          const double dy_local = -s_prev * dx_world + c_prev * dy_world;
          filter.predict(dx_local, dy_local, dyaw, local_rng);
        }

        return true;
      };

    if (measurement_stamp < effective_lane_stamp) {
      if (!predict_local_filter_to_stamp(
            measurement_filter, measurement_stamp, effective_lane_stamp))
      {
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Skipping late lane update: missing odom replay from %.3f to %.3f",
            measurement_stamp.seconds(),
            effective_lane_stamp.seconds());
        }
        return;
      }
      measurement_stamp = effective_lane_stamp;
    }

    {
      std::lock_guard<std::mutex> lock(pf_mutex_);
      last_lane_stamp_ = effective_lane_stamp;
      last_lane_stamp_valid_ = true;
      last_lane_point_count_ = local_lane_view.points_to_use; // 실제 사용된 포인트 개수
    }

    auto scan_local_path_range =
      [&](int begin_idx,
          int end_idx,
          double x,
          double y,
          int &best_idx,
          double &best_dist_sq) -> bool {
        if (begin_idx >= end_idx) {
          return false;
        }

        bool found = false;
        for (int i = begin_idx; i < end_idx; ++i) {
          const auto &pt = local_path_points[static_cast<std::size_t>(i)];
          const double dx = pt.x - x;
          const double dy = pt.y - y;
          const double d2 = dx * dx + dy * dy;
          if (d2 < best_dist_sq) {
            best_dist_sq = d2;
            best_idx = i;
            found = true;
          }
        }
        return found;
      };

    auto compute_local_path_distance_for_pose =
      [&](double x, double y, double &dist) -> bool {
        if (local_path_points.empty()) {
          return false;
        }

        int best_idx = -1;
        double best_dist_sq = std::numeric_limits<double>::infinity();
        const int path_size = static_cast<int>(local_path_points.size());
        bool found = false;

        if (local_last_path_nearest_idx_valid && cfg_.path_local_search_window > 0) {
          const int window = cfg_.path_local_search_window;
          const int begin_idx = std::max(0, local_last_path_nearest_idx - window);
          const int end_idx = std::min(path_size, local_last_path_nearest_idx + window + 1);
          found = scan_local_path_range(begin_idx, end_idx, x, y, best_idx, best_dist_sq);

          const double local_failover_sq =
            cfg_.path_local_failover_dist_m * cfg_.path_local_failover_dist_m;
          if (!found || best_dist_sq > local_failover_sq) {
            found = scan_local_path_range(0, path_size, x, y, best_idx, best_dist_sq);
          }
        } else {
          found = scan_local_path_range(0, path_size, x, y, best_idx, best_dist_sq);
        }

        if (!found || !std::isfinite(best_dist_sq)) {
          return false;
        }

        dist = std::sqrt(std::max(0.0, best_dist_sq));
        return true;
      };

    auto compute_local_lane_match_metrics_for_pose =
      [&](const LanePFPoseEstimate &pose, LaneMatchMetrics &metrics) -> bool {
        metrics = LaneMatchMetrics{};

        if (!local_map_model.has_map()) {
          return false;
        }

        const auto *pts = local_lane_view.points;
        if (pts == nullptr || pts->empty() || local_lane_view.points_to_use <= 0) {
          return false;
        }

        const double c = std::cos(pose.yaw);
        const double s = std::sin(pose.yaw);
        double weighted_score_sum = 0.0;
        double weighted_inlier_sum = 0.0;
        const int forward_bins = std::max(1, cfg_.match_forward_bins);
        std::vector<double> bin_weight(static_cast<std::size_t>(forward_bins), 0.0);
        std::vector<double> bin_score_sum(static_cast<std::size_t>(forward_bins), 0.0);
        const double forward_min_x = std::max(0.0, cfg_.lane_point_min_forward_x);
        const double configured_forward_span = std::max(
          0.10,
          cfg_.lane_point_max_forward_x - forward_min_x);
        double observed_max_x = forward_min_x;

        for (int k = 0; k < local_lane_view.points_to_use; ++k) {
          const int idx = k * local_lane_view.step;
          if (idx >= static_cast<int>(pts->size())) {
            break;
          }

          const auto &pt = (*pts)[static_cast<std::size_t>(idx)];
          observed_max_x = std::max(observed_max_x, static_cast<double>(pt.x));
          const double forward_ratio = std::clamp(
            (static_cast<double>(pt.x) - forward_min_x) / configured_forward_span,
            0.0,
            1.0);
          const double directional_weight = 1.0 + cfg_.match_forward_weight_gain * forward_ratio;
          const double point_weight =
            std::max(1e-3, static_cast<double>(pt.distance_weight) * directional_weight);
          const double world_x =
            pose.x + c * static_cast<double>(pt.x) - s * static_cast<double>(pt.y);
          const double world_y =
            pose.y + s * static_cast<double>(pt.x) + c * static_cast<double>(pt.y);

          double score = 0.0;
          if (!local_map_model.score_at_world(world_x, world_y, score)) {
            score = 0.0;
          }

          weighted_score_sum += point_weight * score;
          if (score >= cfg_.match_inlier_score_thresh) {
            weighted_inlier_sum += point_weight;
          }
          metrics.total_weight += point_weight;

          const int bin_idx = std::clamp(
            static_cast<int>(std::floor(forward_ratio * static_cast<double>(forward_bins))),
            0,
            forward_bins - 1);
          bin_weight[static_cast<std::size_t>(bin_idx)] += point_weight;
          bin_score_sum[static_cast<std::size_t>(bin_idx)] += point_weight * score;
        }

        if (metrics.total_weight <= 1e-6) {
          return false;
        }

        metrics.weighted_score = weighted_score_sum / metrics.total_weight;
        metrics.inlier_ratio = weighted_inlier_sum / metrics.total_weight;
        int good_bins = 0;
        for (int i = 0; i < forward_bins; ++i) {
          const double w = bin_weight[static_cast<std::size_t>(i)];
          if (w <= 1e-6) {
            continue;
          }
          const double bin_score = bin_score_sum[static_cast<std::size_t>(i)] / w;
          if (bin_score >= cfg_.match_inlier_score_thresh) {
            ++good_bins;
          }
        }
        const double span_ratio = std::clamp(
          (observed_max_x - forward_min_x) / configured_forward_span,
          0.0,
          1.0);
        metrics.forward_coverage =
          (static_cast<double>(good_bins) / static_cast<double>(forward_bins)) * span_ratio;
        return true;
      };

    auto local_gps_recovery_hold_active =
      [&](const rclcpp::Time &stamp) -> bool {
        if (!cfg_.use_gps || !local_last_gps_valid || !local_last_gps_relocalize_stamp_valid) {
          return false;
        }
        if (cfg_.gps_recovery_hold_s <= 1e-6) {
          return false;
        }

        const double since_recovery = (stamp - local_last_gps_relocalize_stamp).seconds();
        if (since_recovery < 0.0 || since_recovery > cfg_.gps_recovery_hold_s) {
          return false;
        }
        const double gps_age = (stamp - local_last_gps.stamp).seconds();
        if (gps_age < -cfg_.gps_future_tolerance_s || gps_age > cfg_.gps_replay_lag_s) {
          return false;
        }
        return true;
      };

    auto apply_local_recent_gps_hold_prior =
      [&](LaneParticleFilter &filter, const rclcpp::Time &stamp) {
        if (!local_gps_recovery_hold_active(stamp)) {
          return;
        }

        filter.apply_position_prior(
          local_last_gps.x,
          local_last_gps.y,
          std::min(local_last_gps.position_sigma, cfg_.gps_recovery_prior_sigma_m),
          cfg_.gps_recovery_prior_mix);
      };

    const LaneParticleFilter predicted_filter = measurement_filter;

    const LanePFPoseEstimate pre_update_pose = measurement_filter.estimate_pose();
    LaneMatchMetrics pre_update_match_metrics;
    const bool has_pre_update_match =
      compute_local_lane_match_metrics_for_pose(pre_update_pose, pre_update_match_metrics);
    const double pre_update_match_confidence =
      has_pre_update_match ? lane_match_confidence(pre_update_match_metrics) : 0.0;
    double pre_update_path_dist = std::numeric_limits<double>::infinity();
    const bool has_pre_update_path_dist =
      compute_local_path_distance_for_pose(pre_update_pose.x, pre_update_pose.y, pre_update_path_dist);

    measurement_filter.update_weights(local_lane_view, local_map_model);

    // 정지선 분리 매칭: stopline points를 stopline 전용 맵에 매칭해 weight에 곱함
    // path_points 가 있을 때만 실행 (corridor gate 동작 보장)
    //
    // path-ahead stopline gate: stopline_use_path_lookahead=true 이면
    // 현재 PF 추정 위치에서 전방 stopline_path_lookahead_m 내에 stopline 이 없으면
    // update_weights_stopline 을 완전히 스킵한다.
    // → 옆차선 정지선이 보여도 내 경로에 없으면 PF 에 영향 안 줌.
    bool stopline_on_path_ahead = true;  // gate 비활성화 시 항상 허용
    if (cfg_.stopline_use_path_lookahead
        && !local_path_points.empty()
        && local_stopline_map_model.has_map()) {
      stopline_on_path_ahead = false;
      const int path_size = static_cast<int>(local_path_points.size());
      // 현재 PF pose 에서 가장 가까운 path point 탐색 (local window 우선)
      int nearest_idx = 0;
      {
        double best_d2 = std::numeric_limits<double>::max();
        const int window = cfg_.path_local_search_window;
        const int begin_idx = local_last_path_nearest_idx_valid
          ? std::max(0, local_last_path_nearest_idx - window) : 0;
        const int end_idx   = local_last_path_nearest_idx_valid
          ? std::min(path_size, local_last_path_nearest_idx + window + 1) : path_size;
        for (int pi = begin_idx; pi < end_idx; ++pi) {
          const double dx = pre_update_pose.x - local_path_points[pi].x;
          const double dy = pre_update_pose.y - local_path_points[pi].y;
          const double d2 = dx * dx + dy * dy;
          if (d2 < best_d2) { best_d2 = d2; nearest_idx = pi; }
        }
      }
      // nearest_idx 부터 전방 lookahead_m 까지 stopline map 조회
      double dist_acc = 0.0;
      for (int pi = nearest_idx; pi < path_size; ++pi) {
        double sl_score = 0.0;
        if (local_stopline_map_model.score_at_world(
              local_path_points[pi].x, local_path_points[pi].y, sl_score)
            && sl_score > 0.3) {
          stopline_on_path_ahead = true;
          break;
        }
        if (pi > nearest_idx) {
          const double dx = local_path_points[pi].x - local_path_points[pi - 1].x;
          const double dy = local_path_points[pi].y - local_path_points[pi - 1].y;
          dist_acc += std::sqrt(dx * dx + dy * dy);
          if (dist_acc >= cfg_.stopline_path_lookahead_m) break;
        }
      }
    }

    const bool stopline_lane_healthy =
      has_pre_update_match &&
      pre_update_match_metrics.weighted_score >= 0.40 &&
      pre_update_match_metrics.inlier_ratio >= 0.45;
    if (stopline_lane_healthy
        && !local_stopline_view.empty() && local_stopline_map_model.has_map()
        && !local_path_points.empty()
        && stopline_on_path_ahead) {
      measurement_filter.update_weights_stopline(
        local_stopline_view, local_stopline_map_model, cfg_.stopline_likelihood_gain,
        local_path_points, cfg_.stopline_path_corridor_m, cfg_.stopline_path_yaw_deg);
    }

    if (cfg_.use_path_prior && !local_path_points.empty()) {
      measurement_filter.apply_path_prior(
        local_path_points,
        local_last_path_nearest_idx_valid,
        local_last_path_nearest_idx,
        cfg_.path_local_search_window,
        cfg_.path_local_failover_dist_m,
        cfg_.path_prior_sigma_m,
        cfg_.path_prior_mix_base,
        cfg_.path_prior_uncertainty_gain);
    }
    if (cfg_.use_gps) {
      apply_local_recent_gps_hold_prior(measurement_filter, measurement_stamp);
    }
    if (cfg_.use_odom_yaw_prior && local_map_odom_valid) {
      OdomPoseSample odom_pose;
      double odom_yaw = 0.0;
      bool has_odom_pose = lookup_local_odom_pose(measurement_stamp, odom_pose);
      if (has_odom_pose) {
        odom_yaw = odom_pose.yaw;
      } else if (local_last_odom_valid) {
        odom_yaw = quat_to_yaw(local_last_odom.pose.pose.orientation);
        has_odom_pose = true;
      }

      if (has_odom_pose) {
        const double map_yaw_prior = normalize_angle(odom_yaw + local_map_odom_yaw);
        const double sigma = cfg_.odom_yaw_prior_sigma_deg * M_PI / 180.0;
        measurement_filter.apply_yaw_prior(map_yaw_prior, sigma, cfg_.odom_yaw_prior_mix);
      }
    }
    // recovery 주입 기준점: 장시간 실패 후 PF 추정 위치가 틀릴 수 있으므로
    // last good frame의 pose 기준으로 nearest path idx를 찾아 사용한다.
    int recovery_path_idx = local_last_path_nearest_idx;
    bool recovery_path_idx_valid = local_last_path_nearest_idx_valid;
    if (local_last_good_pose_valid && !local_path_points.empty()) {
      double best_dist_sq = std::numeric_limits<double>::infinity();
      int best_idx = -1;
      const int path_size = static_cast<int>(local_path_points.size());
      for (int i = 0; i < path_size; ++i) {
        const double dx = local_path_points[i].x - local_last_good_pose.x;
        const double dy = local_path_points[i].y - local_last_good_pose.y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_dist_sq) {
          best_dist_sq = d2;
          best_idx = i;
        }
      }
      if (best_idx >= 0) {
        recovery_path_idx = best_idx;
        recovery_path_idx_valid = true;
      }
    }

    bool low_confidence_path_recovery_active = false;
    if (cfg_.use_low_confidence_path_recovery &&
        local_map_odom_valid &&
        !local_path_points.empty() &&
        has_pre_update_match &&
        has_pre_update_path_dist &&
        pre_update_match_confidence <= cfg_.low_confidence_path_recovery_match_confidence_max &&
        pre_update_path_dist >= cfg_.low_confidence_path_recovery_min_path_dist_m)
    {
      // mconf 나쁨: counter 누적.
      // map_odom_valid 조건: 초기화 시점엔 recovery 비활성 (자연 수렴 보호)
      local_low_confidence_path_recovery_count = std::min(
        local_low_confidence_path_recovery_count + 1,
        cfg_.low_confidence_path_recovery_required_frames);
      if (local_low_confidence_path_recovery_count >=
          cfg_.low_confidence_path_recovery_required_frames)
      {
        measurement_filter.apply_path_prior(
          local_path_points,
          recovery_path_idx_valid,
          recovery_path_idx,
          cfg_.path_local_search_window,
          cfg_.path_local_failover_dist_m,
          cfg_.low_confidence_path_recovery_prior_sigma_m,
          cfg_.low_confidence_path_recovery_prior_mix,
          0.0);
        low_confidence_path_recovery_active = true;
      }
    } else if (cfg_.use_low_confidence_path_recovery &&
               has_pre_update_match &&
               pre_update_match_confidence >= 0.65 &&
               pre_update_match_metrics.weighted_score >= 0.40 &&
               pre_update_match_metrics.inlier_ratio >= 0.45) {
      // PF가 건강하게 회복됨: counter reset.
      // inlier/score도 함께 확인 — mconf만 0.65인 borderline 프레임에서 잘못 리셋되는 것 방지.
      local_low_confidence_path_recovery_count = 0;
    } else if (!cfg_.use_low_confidence_path_recovery) {
      local_low_confidence_path_recovery_count = 0;
    }
    // 그 외 (pts<7이어서 has_pre_update_match=false, 또는 mconf 중간값):
    // counter를 유지한다 — 리셋하지 않음.

    // pts < lane_min_points_for_update (has_pre_update_match=false)이더라도
    // counter가 이미 충분히 쌓였으면 path prior 주입 발동.
    // map_odom_valid 조건: 초기화 시점엔 발동하지 않음.
    if (!low_confidence_path_recovery_active &&
        cfg_.use_low_confidence_path_recovery &&
        local_map_odom_valid &&
        !local_path_points.empty() &&
        !has_pre_update_match &&
        has_pre_update_path_dist &&
        pre_update_path_dist >= cfg_.low_confidence_path_recovery_min_path_dist_m &&
        local_low_confidence_path_recovery_count >=
          cfg_.low_confidence_path_recovery_required_frames)
    {
      measurement_filter.apply_path_prior(
        local_path_points,
        recovery_path_idx_valid,
        recovery_path_idx,
        cfg_.path_local_search_window,
        cfg_.path_local_failover_dist_m,
        cfg_.low_confidence_path_recovery_prior_sigma_m,
        cfg_.low_confidence_path_recovery_prior_mix,
        0.0);
      low_confidence_path_recovery_active = true;
    }

    if (cfg_.debug && low_confidence_path_recovery_active) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "[path_recovery] mconf=%.2f(th=%.2f) pscore=%.2f pinlier=%.2f pcov=%.2f pdist=%.3f(th=%.3f) frames=%d/%d mix=%.2f sigma=%.2f",
        pre_update_match_confidence,
        cfg_.low_confidence_path_recovery_match_confidence_max,
        has_pre_update_match ? pre_update_match_metrics.weighted_score : -1.0,
        has_pre_update_match ? pre_update_match_metrics.inlier_ratio : -1.0,
        has_pre_update_match ? pre_update_match_metrics.forward_coverage : -1.0,
        has_pre_update_path_dist ? pre_update_path_dist : -1.0,
        cfg_.low_confidence_path_recovery_min_path_dist_m,
        local_low_confidence_path_recovery_count,
        cfg_.low_confidence_path_recovery_required_frames,
        cfg_.low_confidence_path_recovery_prior_mix,
        cfg_.low_confidence_path_recovery_prior_sigma_m);
    }
    measurement_filter.normalize_weights(
      cfg_.reset_on_weight_collapse,
      local_last_odom_valid,
      local_last_odom,
      local_rng);

    bool reject_lane_update = false;
    LaneMatchMetrics post_update_match_metrics;
    LanePFPoseEstimate post_update_pose{0.0, 0.0, 0.0};
    double post_update_match_confidence = 0.0;
    double post_update_path_dist = std::numeric_limits<double>::infinity();
    bool has_post_update_match = false;
    bool has_post_update_path_dist = false;
    if (cfg_.reject_bad_lane_updates) {
      post_update_pose = measurement_filter.estimate_pose();
      has_post_update_match =
        compute_local_lane_match_metrics_for_pose(post_update_pose, post_update_match_metrics);
      post_update_match_confidence =
        has_post_update_match ? lane_match_confidence(post_update_match_metrics) : 0.0;
      has_post_update_path_dist = compute_local_path_distance_for_pose(
        post_update_pose.x,
        post_update_pose.y,
        post_update_path_dist);

      const bool pre_match_good =
        has_pre_update_match &&
        (pre_update_match_confidence >= cfg_.lane_update_reject_min_pre_match_confidence);
      const bool post_match_bad =
        !has_post_update_match ||
        (post_update_match_confidence <= cfg_.lane_update_reject_match_confidence_thresh);
      const bool match_dropped =
        has_pre_update_match &&
        ((pre_update_match_confidence - post_update_match_confidence) >=
          cfg_.lane_update_reject_required_drop);
      const bool path_got_worse =
        has_pre_update_path_dist &&
        has_post_update_path_dist &&
        ((post_update_path_dist - pre_update_path_dist) >=
          cfg_.lane_update_reject_path_dist_increase_m);

      reject_lane_update = pre_match_good && post_match_bad &&
        (match_dropped || path_got_worse);

      if (reject_lane_update) {
        measurement_filter = predicted_filter;
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "[lane_reject] pre_mconf=%.2f post_mconf=%.2f pre_score=%.2f post_score=%.2f pre_cov=%.2f post_cov=%.2f pre_pdist=%.3f post_pdist=%.3f",
            pre_update_match_confidence,
            post_update_match_confidence,
            has_pre_update_match ? pre_update_match_metrics.weighted_score : -1.0,
            has_post_update_match ? post_update_match_metrics.weighted_score : -1.0,
            has_pre_update_match ? pre_update_match_metrics.forward_coverage : -1.0,
            has_post_update_match ? post_update_match_metrics.forward_coverage : -1.0,
            has_pre_update_path_dist ? pre_update_path_dist : -1.0,
            has_post_update_path_dist ? post_update_path_dist : -1.0);
        }
      }
    }

    if (!reject_lane_update) {
      measurement_filter.resample_if_needed(local_rng);
    }

    if (target_pf_stamp > measurement_stamp) {
      if (!predict_local_filter_to_stamp(measurement_filter, measurement_stamp, target_pf_stamp)) {
        {
          std::lock_guard<std::mutex> lock(pf_mutex_);
          low_confidence_path_recovery_count_ = local_low_confidence_path_recovery_count;
          rng_ = local_rng;
        }
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Skipping lane update forward replay from %.3f to %.3f",
            measurement_stamp.seconds(),
            target_pf_stamp.seconds());
        }
        return;
      }
    }

    {
      std::lock_guard<std::mutex> lock(pf_mutex_);
      rng_ = local_rng;
      if (pf_state_stamp_valid_ && pf_state_stamp_ > target_pf_stamp) {
        const rclcpp::Time current_pf_stamp = pf_state_stamp_;
        if (!predict_filter_to_stamp(measurement_filter, target_pf_stamp, current_pf_stamp)) {
          low_confidence_path_recovery_count_ = local_low_confidence_path_recovery_count;
          if (cfg_.debug) {
            RCLCPP_WARN_THROTTLE(
              this->get_logger(),
              *this->get_clock(),
              2000,
              "Skipping lane update commit replay from %.3f to %.3f",
              target_pf_stamp.seconds(),
              current_pf_stamp.seconds());
          }
          return;
        }
        target_pf_stamp = current_pf_stamp;
      }
      particle_filter_ = std::move(measurement_filter);
      pf_state_stamp_ = target_pf_stamp;
      pf_state_stamp_valid_ = true;
      pf_history_.clear();
      low_confidence_path_recovery_count_ = local_low_confidence_path_recovery_count;
      push_pf_snapshot(pf_state_stamp_);
      reset_publish_filter_to_pf_state();
    }
  }

  void path_callback(const PathMsg::SharedPtr path_msg)
  {
    std::lock_guard<std::mutex> lock(pf_mutex_);

    if (!warned_path_frame_ &&
        !path_msg->header.frame_id.empty() &&
        path_msg->header.frame_id != cfg_.tf_parent_frame)
    {
      RCLCPP_WARN(
        this->get_logger(),
        "[PF] 경로 프레임 오류: '%s' ('%s' 필요)",
        path_msg->header.frame_id.c_str(),
        cfg_.tf_parent_frame.c_str());
      warned_path_frame_ = true;
    }

    path_points_.clear();

    if (path_msg->poses.empty()) {
      last_path_nearest_idx_valid_ = false;
      return;
    }

    const int stride = std::max(1, cfg_.path_downsample_stride);
    path_points_.reserve((path_msg->poses.size() + static_cast<std::size_t>(stride) - 1) /
      static_cast<std::size_t>(stride));

    for (std::size_t i = 0; i < path_msg->poses.size(); i += static_cast<std::size_t>(stride)) {
      const auto &pose = path_msg->poses[i].pose;
      path_points_.push_back({
          pose.position.x,
          pose.position.y,
          0.0});
    }

    const std::size_t last_idx = path_msg->poses.size() - 1;
    if ((last_idx % static_cast<std::size_t>(stride)) != 0) {
      const auto &pose = path_msg->poses[last_idx].pose;
      path_points_.push_back({
          pose.position.x,
          pose.position.y,
          0.0});
    }

    if (path_points_.empty()) {
      last_path_nearest_idx_valid_ = false;
      return;
    }

    // Derive path yaw from positions (robust even when orientation is empty).
    if (path_points_.size() == 1) {
      path_points_[0].yaw = 0.0;
    } else {
      auto compute_yaw = [&](std::size_t idx) -> double {
        constexpr double kEps = 1e-6;
        const std::size_t n = path_points_.size();
        auto dir_yaw = [&](std::size_t a, std::size_t b, double &yaw_out) -> bool {
          const double dx = path_points_[b].x - path_points_[a].x;
          const double dy = path_points_[b].y - path_points_[a].y;
          if (std::hypot(dx, dy) <= kEps) {
            return false;
          }
          yaw_out = std::atan2(dy, dx);
          return true;
        };

        double yaw = 0.0;
        if (idx + 1 < n && dir_yaw(idx, idx + 1, yaw)) {
          return yaw;
        }
        if (idx > 0 && dir_yaw(idx - 1, idx, yaw)) {
          return yaw;
        }
        for (std::size_t j = idx + 1; j < n; ++j) {
          if (dir_yaw(idx, j, yaw)) return yaw;
        }
        for (std::size_t j = idx; j > 0; --j) {
          if (dir_yaw(j - 1, idx, yaw)) return yaw;
        }
        return yaw;
      };

      for (std::size_t i = 0; i < path_points_.size(); ++i) {
        path_points_[i].yaw = compute_yaw(i);
      }
    }

    path_start_ = path_points_.front();
    path_start_valid_ = true;

    // 진단: path_callback에서 path_start 상태 확인. manual_start 회귀 디버깅용.
    static bool path_cb_first_log = false;
    if (!path_cb_first_log) {
      RCLCPP_INFO(
        this->get_logger(),
        "[PF] 첫 경로 수신: 시작점=(%.3f,%.3f,yaw=%.3f) 크기=%zu pf초기화=%d odom유효=%d path초기화완료=%d map_odom유효=%d",
        path_start_.x, path_start_.y, path_start_.yaw, path_points_.size(),
        int(particle_filter_.initialized()), int(last_odom_valid_),
        int(path_start_init_done_), int(map_odom_valid_));
      path_cb_first_log = true;
    }

    if (!particle_filter_.initialized() && last_odom_valid_) {
      const bool ok = try_init_from_path_start(last_odom_);
      RCLCPP_INFO(
        this->get_logger(),
        "[PF] 경로 시작점으로 초기화: %s map_odom=(%.3f,%.3f,yaw=%.3f)",
        ok ? "성공" : "실패", map_odom_x_, map_odom_y_, map_odom_yaw_);
    } else {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        3000,
        "[PF] 초기화 스킵 — pf초기화=%d odom유효=%d path초기화완료=%d map_odom유효=%d (경로 시작점으로 리셋 안 함)",
        int(particle_filter_.initialized()), int(last_odom_valid_),
        int(path_start_init_done_), int(map_odom_valid_));
    }
    if (last_path_nearest_idx_ < 0) {
      last_path_nearest_idx_ = 0;
      last_path_nearest_idx_valid_ = false;
      return;
    }
    const int max_idx = static_cast<int>(path_points_.size()) - 1;
    if (last_path_nearest_idx_ > max_idx) {
      last_path_nearest_idx_ = max_idx;
    }
  }

  bool scan_path_range(
    int begin_idx,
    int end_idx,
    double x,
    double y,
    int &best_idx,
    double &best_dist_sq) const
  {
    if (begin_idx >= end_idx) {
      return false;
    }

    bool found = false;
    for (int i = begin_idx; i < end_idx; ++i) {
      const auto &pt = path_points_[static_cast<std::size_t>(i)];
      const double dx = pt.x - x;
      const double dy = pt.y - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_dist_sq) {
        best_dist_sq = d2;
        best_idx = i;
        found = true;
      }
    }
    return found;
  }

  bool find_nearest_path_index(
    double x,
    double y,
    int &best_idx,
    double &best_dist_sq)
  {
    if (path_points_.empty()) {
      return false;
    }

    best_idx = -1;
    best_dist_sq = std::numeric_limits<double>::infinity();
    const int path_size = static_cast<int>(path_points_.size());

    bool found = false;
    if (last_path_nearest_idx_valid_ && cfg_.path_local_search_window > 0) {
      const int window = cfg_.path_local_search_window;
      const int begin_idx = std::max(0, last_path_nearest_idx_ - window);
      const int end_idx = std::min(path_size, last_path_nearest_idx_ + window + 1);
      found = scan_path_range(begin_idx, end_idx, x, y, best_idx, best_dist_sq);

      const double local_failover_sq =
        cfg_.path_local_failover_dist_m * cfg_.path_local_failover_dist_m;
      if (!found || best_dist_sq > local_failover_sq) {
        found = scan_path_range(0, path_size, x, y, best_idx, best_dist_sq);
      }
    } else {
      found = scan_path_range(0, path_size, x, y, best_idx, best_dist_sq);
    }

    if (found) {
      last_path_nearest_idx_ = best_idx;
      last_path_nearest_idx_valid_ = true;
    }

    return found;
  }

  bool compute_path_distance_for_pose(double x, double y, double &dist) const
  {
    if (path_points_.empty()) {
      return false;
    }

    int best_idx = -1;
    double best_dist_sq = std::numeric_limits<double>::infinity();
    const int path_size = static_cast<int>(path_points_.size());
    bool found = false;

    if (last_path_nearest_idx_valid_ && cfg_.path_local_search_window > 0) {
      const int window = cfg_.path_local_search_window;
      const int begin_idx = std::max(0, last_path_nearest_idx_ - window);
      const int end_idx = std::min(path_size, last_path_nearest_idx_ + window + 1);
      found = scan_path_range(begin_idx, end_idx, x, y, best_idx, best_dist_sq);

      const double local_failover_sq =
        cfg_.path_local_failover_dist_m * cfg_.path_local_failover_dist_m;
      if (!found || best_dist_sq > local_failover_sq) {
        found = scan_path_range(0, path_size, x, y, best_idx, best_dist_sq);
      }
    } else {
      found = scan_path_range(0, path_size, x, y, best_idx, best_dist_sq);
    }

    if (!found || !std::isfinite(best_dist_sq)) {
      return false;
    }

    dist = std::sqrt(std::max(0.0, best_dist_sq));
    return true;
  }

  bool compute_lane_match_metrics_for_pose(
    const LanePFPoseEstimate &pose,
    LaneMatchMetrics &metrics) const
  {
    metrics = LaneMatchMetrics{};

    if (!map_model_.has_map()) {
      return false;
    }

    const auto &lane = lane_buffer_.view();
    const auto *pts = lane.points;
    if (pts == nullptr || pts->empty() || lane.points_to_use <= 0) {
      return false;
    }

    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    double weighted_score_sum = 0.0;
    double weighted_inlier_sum = 0.0;
    const int forward_bins = std::max(1, cfg_.match_forward_bins);
    std::vector<double> bin_weight(static_cast<std::size_t>(forward_bins), 0.0);
    std::vector<double> bin_score_sum(static_cast<std::size_t>(forward_bins), 0.0);
    const double forward_min_x = std::max(0.0, cfg_.lane_point_min_forward_x);
    const double configured_forward_span = std::max(
      0.10,
      cfg_.lane_point_max_forward_x - forward_min_x);
    double observed_max_x = forward_min_x;

    for (int k = 0; k < lane.points_to_use; ++k) {
      const int idx = k * lane.step;
      if (idx >= static_cast<int>(pts->size())) {
        break;
      }

      const auto &pt = (*pts)[static_cast<std::size_t>(idx)];
      observed_max_x = std::max(observed_max_x, static_cast<double>(pt.x));
      const double forward_ratio = std::clamp(
        (static_cast<double>(pt.x) - forward_min_x) / configured_forward_span,
        0.0,
        1.0);
      const double directional_weight = 1.0 + cfg_.match_forward_weight_gain * forward_ratio;
      const double point_weight =
        std::max(1e-3, static_cast<double>(pt.distance_weight) * directional_weight);
      const double world_x = pose.x + c * static_cast<double>(pt.x) - s * static_cast<double>(pt.y);
      const double world_y = pose.y + s * static_cast<double>(pt.x) + c * static_cast<double>(pt.y);

      double score = 0.0;
      if (!map_model_.score_at_world(world_x, world_y, score)) {
        score = 0.0;
      }

      weighted_score_sum += point_weight * score;
      if (score >= cfg_.match_inlier_score_thresh) {
        weighted_inlier_sum += point_weight;
      }
      metrics.total_weight += point_weight;

      const int bin_idx = std::clamp(
        static_cast<int>(std::floor(forward_ratio * static_cast<double>(forward_bins))),
        0,
        forward_bins - 1);
      bin_weight[static_cast<std::size_t>(bin_idx)] += point_weight;
      bin_score_sum[static_cast<std::size_t>(bin_idx)] += point_weight * score;
    }

    if (metrics.total_weight <= 1e-6) {
      return false;
    }

    metrics.weighted_score = weighted_score_sum / metrics.total_weight;
    metrics.inlier_ratio = weighted_inlier_sum / metrics.total_weight;
    int good_bins = 0;
    for (int i = 0; i < forward_bins; ++i) {
      const double w = bin_weight[static_cast<std::size_t>(i)];
      if (w <= 1e-6) {
        continue;
      }
      const double bin_score = bin_score_sum[static_cast<std::size_t>(i)] / w;
      if (bin_score >= cfg_.match_inlier_score_thresh) {
        ++good_bins;
      }
    }
    const double span_ratio = std::clamp(
      (observed_max_x - forward_min_x) / configured_forward_span,
      0.0,
      1.0);
    metrics.forward_coverage =
      (static_cast<double>(good_bins) / static_cast<double>(forward_bins)) * span_ratio;
    return true;
  }

  double lane_match_confidence(const LaneMatchMetrics &metrics) const
  {
    const double score_span =
      std::max(1e-6, cfg_.match_score_good_thresh - cfg_.match_score_bad_thresh);
    const double inlier_span = std::max(
      1e-6,
      cfg_.match_inlier_ratio_good_thresh - cfg_.match_inlier_ratio_bad_thresh);

    const double score_norm = std::clamp(
      (metrics.weighted_score - cfg_.match_score_bad_thresh) / score_span,
      0.0,
      1.0);
    const double inlier_norm = std::clamp(
      (metrics.inlier_ratio - cfg_.match_inlier_ratio_bad_thresh) / inlier_span,
      0.0,
      1.0);
    const double coverage_span = std::max(
      1e-6,
      cfg_.match_forward_coverage_good_thresh - cfg_.match_forward_coverage_bad_thresh);
    const double coverage_norm = std::clamp(
      (metrics.forward_coverage - cfg_.match_forward_coverage_bad_thresh) / coverage_span,
      0.0,
      1.0);

    return std::clamp(
      0.50 * score_norm + 0.25 * inlier_norm + 0.25 * coverage_norm,
      0.0,
      1.0);
  }

  void apply_path_proximity_filter(LanePFPoseEstimate &pose)
  {
    if (!cfg_.use_path_proximity_filter || path_points_.empty()) {
      return;
    }

    int nearest_idx = -1;
    double nearest_dist_sq = 0.0;
    if (!find_nearest_path_index(pose.x, pose.y, nearest_idx, nearest_dist_sq)) {
      return;
    }

    const auto &nearest = path_points_[static_cast<std::size_t>(nearest_idx)];
    const double dist = std::sqrt(std::max(0.0, nearest_dist_sq));

    if (dist > cfg_.path_soft_gate_dist_m) {
      const double span = std::max(1e-3, cfg_.path_hard_gate_dist_m - cfg_.path_soft_gate_dist_m);
      const double soft_ratio =
        std::clamp((dist - cfg_.path_soft_gate_dist_m) / span, 0.0, 1.0);
      const double pull_ratio = std::clamp(cfg_.path_pull_gain * soft_ratio, 0.0, 1.0);

      pose.x += pull_ratio * (nearest.x - pose.x);
      pose.y += pull_ratio * (nearest.y - pose.y);
    }

    const double dx = pose.x - nearest.x;
    const double dy = pose.y - nearest.y;
    const double dist_after_pull = std::hypot(dx, dy);
    if (dist_after_pull > cfg_.path_hard_gate_dist_m && dist_after_pull > 1e-9) {
      const double scale = cfg_.path_hard_gate_dist_m / dist_after_pull;
      pose.x = nearest.x + dx * scale;
      pose.y = nearest.y + dy * scale;
    }

    if (cfg_.use_path_yaw_prior) {
      const double yaw_err = normalize_angle(nearest.yaw - pose.yaw);
      pose.yaw = normalize_angle(pose.yaw + cfg_.path_yaw_gain * yaw_err);
    }
  }

  // 예측하는 부분 --> yaw가 크게 튀지 않는 보장, motion noise가 현실적인지 검토 
  void process_odometry(const OdomMsg &odom_msg)
  {
    if (!warned_odom_frame_ && odom_msg.header.frame_id != "odom") {
      RCLCPP_WARN(
        this->get_logger(),
        "[PF] odom 프레임 오류: '%s' ('odom' 필요)",
        odom_msg.header.frame_id.c_str());
      warned_odom_frame_ = true;
    }

    if (!particle_filter_.initialized()) {
      if (cfg_.use_path_start_init_map_odom && !path_start_valid_) {
        // Wait for path to arrive so we can align map->odom to path start.
        last_odom_ = odom_msg;
        last_odom_valid_ = true;
        return;
      }

      if (try_init_from_path_start(odom_msg)) {
        last_odom_ = odom_msg;
        last_odom_valid_ = true;
        return;
      } else if (cfg_.init_mode == "global") {
        if (map_model_.has_map() && !map_model_.free_cells().empty()) {
          particle_filter_.initialize_global(map_model_, rng_);
        }
      } else {
        particle_filter_.initialize_from_odom(odom_msg, rng_);
      }

      if (particle_filter_.initialized()) {
        pf_state_stamp_ = rclcpp::Time(odom_msg.header.stamp);
        pf_state_stamp_valid_ = true;
        pf_history_.clear();
        push_pf_snapshot(pf_state_stamp_);
        reset_publish_filter_to_pf_state();
      }
      last_odom_ = odom_msg;
      last_odom_valid_ = true;
      return;
    }

    if (!last_odom_valid_) {
      last_odom_ = odom_msg;
      last_odom_valid_ = true;
      return;
    }
    const rclcpp::Time odom_stamp(odom_msg.header.stamp);
    if (pf_state_stamp_valid_ && odom_stamp > pf_state_stamp_) {
      if (predict_filter_to_stamp(particle_filter_, pf_state_stamp_, odom_stamp)) {
        pf_state_stamp_ = odom_stamp;
        pf_state_stamp_valid_ = true;
        push_pf_snapshot(pf_state_stamp_);
      }
    }
    reset_publish_filter_to_pf_state();
    last_odom_ = odom_msg;

    if (cfg_.use_gps && !map_odom_valid_ && last_gps_valid_) {
      OdomPoseSample odom_pose;
      if (lookup_odom_pose_or_latest(rclcpp::Time(odom_msg.header.stamp), odom_pose)) {
        LanePFPoseEstimate gps_anchor{
          last_gps_.x,
          last_gps_.y,
          resolve_non_gps_global_yaw(rclcpp::Time(odom_msg.header.stamp))};
        if (update_map_odom_from_global_pose(
              gps_anchor,
              odom_pose,
              true,
              1.0,
              rclcpp::Time(odom_msg.header.stamp)) &&
            cfg_.publish_map_odom_tf)
        {
          publish_map_to_odom_tf(odom_msg.header.stamp);
        }
      }
    }

    if (cfg_.publish_map_odom_tf && map_odom_valid_) {
      publish_map_to_odom_tf(odom_msg.header.stamp);
    }
  }

  void publish_estimated_pose(const rclcpp::Time &stamp)
  {
    const LaneParticleFilter &active_filter =
      publish_state_stamp_valid_ ? publish_filter_ : particle_filter_;
    const LanePFPoseEstimate pf_raw_est = active_filter.estimate_pose();
    LanePFPoseEstimate path_filtered_est = pf_raw_est;
    apply_path_proximity_filter(path_filtered_est);
    LanePFPoseEstimate est = path_filtered_est;
    LaneMatchMetrics pose_match_metrics;
    const bool has_pose_match =
      compute_lane_match_metrics_for_pose(path_filtered_est, pose_match_metrics);
    const double pose_match_confidence =
      has_pose_match ? lane_match_confidence(pose_match_metrics) : 0.0;

    LanePFPoseEstimate map_seed{0.0, 0.0, 0.0};
    double best_weight = 0.0;
    double second_weight = 0.0;
    const bool has_seed =
      active_filter.best_particle_pose(map_seed, best_weight, second_weight);
    double cluster_mass = 0.0;
    double cluster_rms_xy = std::numeric_limits<double>::infinity();
    const bool has_cluster_stats = has_seed &&
      active_filter.cluster_weight_stats(
        map_seed.x,
        map_seed.y,
        map_seed.yaw,
        active_filter.cluster_dist(),
        active_filter.cluster_yaw(),
        cluster_mass,
        cluster_rms_xy);
    const bool cluster_compact =
      !has_cluster_stats ||
      (std::isfinite(cluster_rms_xy) && cluster_rms_xy <= cfg_.cluster_rms_thresh_m);
    const bool cluster_bootstrap_compact =
      !has_cluster_stats ||
      (std::isfinite(cluster_rms_xy) && cluster_rms_xy <= (cfg_.cluster_rms_thresh_m * 1.35));

    if (!stabilized_pose_valid_) {
      stabilized_pose_ = path_filtered_est;
      stabilized_pose_valid_ = true;
      last_pose_stamp_ = stamp;
      prev_best_weight_ = best_weight;
      prev_best_weight_valid_ = has_seed;
    } else {
      LanePFPoseEstimate predicted_stabilized = stabilized_pose_;
      if (last_pose_stamp_.nanoseconds() > 0 && stamp > last_pose_stamp_) {
        if (!propagate_pose_with_odom(predicted_stabilized, last_pose_stamp_, stamp)) {
          predicted_stabilized = stabilized_pose_;
        }
      }

      double dt = 1.0 / 30.0;
      if (last_pose_stamp_.nanoseconds() > 0) {
        const double measured_dt = (stamp - last_pose_stamp_).seconds();
        if (measured_dt > 1e-4 && std::isfinite(measured_dt)) {
          dt = std::clamp(measured_dt, 1.0 / 60.0, 0.10);
        }
      }

      LanePFPoseEstimate candidate = path_filtered_est;
      const double raw_dx = candidate.x - predicted_stabilized.x;
      const double raw_dy = candidate.y - predicted_stabilized.y;
      const double raw_dist = std::hypot(raw_dx, raw_dy);
      const double raw_dyaw = normalize_angle(candidate.yaw - predicted_stabilized.yaw);
      const bool large_jump =
        (raw_dist > cfg_.jump_dist_thresh_m) || (std::abs(raw_dyaw) > jump_yaw_thresh_rad_);

      const double max_step_dist = std::max(0.01, cfg_.max_pose_speed_mps * dt);
      if (raw_dist > max_step_dist && raw_dist > 1e-9) {
        const double scale = max_step_dist / raw_dist;
        candidate.x = predicted_stabilized.x + raw_dx * scale;
        candidate.y = predicted_stabilized.y + raw_dy * scale;
      }

      const double max_step_yaw =
        std::max(0.5 * M_PI / 180.0, max_pose_yaw_rate_rad_s_ * dt);
      candidate.yaw = normalize_angle(
        predicted_stabilized.yaw + std::clamp(raw_dyaw, -max_step_yaw, max_step_yaw));

      double dominance = 0.5;
      if (has_seed && best_weight > 1e-12) {
        dominance = std::clamp((best_weight - second_weight) / best_weight, 0.0, 1.0);
      }

      double lane_age = std::numeric_limits<double>::infinity();
      bool lane_fresh_for_jump_accept = false;
      if (last_lane_stamp_valid_) {
        lane_age = (stamp - last_lane_stamp_).seconds();
        lane_fresh_for_jump_accept =
          std::isfinite(lane_age) &&
          lane_age >= 0.0 &&
          lane_age <= cfg_.lane_fresh_timeout_s;
      }
      const bool lane_points_ready_for_jump_accept =
        last_lane_point_count_ >= cfg_.pose_jump_accept_min_lane_points;
      const bool pf_confident_for_jump_accept = cluster_compact &&
        (dominance >= cfg_.pose_jump_accept_dominance_thresh) &&
        (has_cluster_stats &&
        cluster_mass >= cfg_.pose_jump_accept_cluster_mass_thresh) &&
        (!has_pose_match ||
        pose_match_confidence >= cfg_.match_confidence_min_for_jump_accept);
      const bool allow_large_pose_jump =
        lane_fresh_for_jump_accept &&
        lane_points_ready_for_jump_accept &&
        pf_confident_for_jump_accept;
      if (cfg_.suppress_unreliable_pose_jumps && large_jump && !allow_large_pose_jump) {
        candidate = predicted_stabilized;
        if (cfg_.debug) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "[pose_jump_hold] raw_dist=%.3f raw_yaw_deg=%.1f lane_age=%.3f pts=%d(min=%d) dom=%.2f(th=%.2f) mass=%.2f(th=%.2f)",
            raw_dist,
            std::abs(raw_dyaw) * 180.0 / M_PI,
            std::isfinite(lane_age) ? lane_age : -1.0,
            last_lane_point_count_,
            cfg_.pose_jump_accept_min_lane_points,
            dominance,
            cfg_.pose_jump_accept_dominance_thresh,
            has_cluster_stats ? cluster_mass : 0.0,
            cfg_.pose_jump_accept_cluster_mass_thresh);
        }
      }

      double weight_stability = 1.0;
      if (has_seed && prev_best_weight_valid_ && prev_best_weight_ > 1e-12) {
        const double rel_change = std::abs(best_weight - prev_best_weight_) / prev_best_weight_;
        weight_stability = 1.0 / (1.0 + rel_change);
      }

      double confidence = 0.5 * dominance + 0.5 * weight_stability;
      if (has_cluster_stats) {
        confidence = 0.35 * dominance + 0.35 * weight_stability + 0.30 * cluster_mass;
      }
      if (has_pose_match) {
        confidence = 0.30 * confidence +
          0.70 * (0.55 * pose_match_confidence + 0.45 * confidence);
      }
      if (large_jump) {
        confidence *= 0.6;
      }

      const double alpha = ema_alpha_min_ +
        (ema_alpha_max_ - ema_alpha_min_) * std::clamp(confidence, 0.0, 1.0);

      stabilized_pose_ = predicted_stabilized;
      stabilized_pose_.x += alpha * (candidate.x - stabilized_pose_.x);
      stabilized_pose_.y += alpha * (candidate.y - stabilized_pose_.y);
      stabilized_pose_.yaw = normalize_angle(
        stabilized_pose_.yaw +
        alpha * normalize_angle(candidate.yaw - stabilized_pose_.yaw));

      last_pose_stamp_ = stamp;
      if (has_seed) {
        prev_best_weight_ = best_weight;
        prev_best_weight_valid_ = true;
      }
    }

    est = stabilized_pose_;

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = cfg_.tf_parent_frame;
    msg.pose.pose.position.x = est.x;
    msg.pose.pose.position.y = est.y;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, est.yaw);
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();

    msg.pose.covariance[0] = 0.05;
    msg.pose.covariance[7] = 0.05;
    msg.pose.covariance[35] = 0.01;

    auto publish_debug_pose =
      [&](const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr &pub,
          const LanePFPoseEstimate &pose) {
        if (!pub) {
          return;
        }
        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header = msg.header;
        pose_msg.pose.position.x = pose.x;
        pose_msg.pose.position.y = pose.y;
        pose_msg.pose.position.z = 0.0;

        tf2::Quaternion pose_q;
        pose_q.setRPY(0.0, 0.0, pose.yaw);
        pose_msg.pose.orientation.x = pose_q.x();
        pose_msg.pose.orientation.y = pose_q.y();
        pose_msg.pose.orientation.z = pose_q.z();
        pose_msg.pose.orientation.w = pose_q.w();
        pub->publish(pose_msg);
      };

    publish_debug_pose(raw_pose_pub_, pf_raw_est);
    publish_debug_pose(path_filtered_pose_pub_, path_filtered_est);

    geometry_msgs::msg::PoseStamped global_pose_stamped_msg;
    global_pose_stamped_msg.header = msg.header;
    global_pose_stamped_msg.pose = msg.pose.pose;
    global_pose_stamped_pub_->publish(global_pose_stamped_msg);

    // 기존 dm 버전
    // if (cfg_.publish_map_odom_tf && last_odom_valid_) {
    //   const double odom_x = last_odom_.pose.pose.position.x;
    //   const double odom_y = last_odom_.pose.pose.position.y;
    //   const double odom_yaw = quat_to_yaw(last_odom_.pose.pose.orientation);

    //   const double raw_map_odom_yaw = normalize_angle(est.yaw - odom_yaw);
    //   const double c = std::cos(raw_map_odom_yaw);
    //   const double s = std::sin(raw_map_odom_yaw);

    //   const double raw_map_odom_x = est.x - (c * odom_x - s * odom_y);
    //   const double raw_map_odom_y = est.y - (s * odom_x + c * odom_y);

    //   if (!map_odom_valid_) {
    //     map_odom_x_ = raw_map_odom_x;
    //     map_odom_y_ = raw_map_odom_y;
    //     map_odom_yaw_ = raw_map_odom_yaw;
    //   } else {
    //     const double yaw_err = normalize_angle(raw_map_odom_yaw - map_odom_yaw_);
    //     const double yaw_step = std::clamp(yaw_err, -max_map_odom_yaw_step_, max_map_odom_yaw_step_);
    //     map_odom_yaw_ = normalize_angle(map_odom_yaw_ + map_odom_smoothing_gain_ * yaw_step);
    //     map_odom_x_ += map_odom_smoothing_gain_ * (raw_map_odom_x - map_odom_x_);
    //     map_odom_y_ += map_odom_smoothing_gain_ * (raw_map_odom_y - map_odom_y_);
    //   }
    //   map_odom_valid_ = true;
    //   publish_map_to_odom_tf(stamp);
    // }

    // cmh 추가 --> 점프 게이트 포함 버전 
    if (cfg_.publish_map_odom_tf && last_odom_valid_) {
      const double odom_x = last_odom_.pose.pose.position.x;
      const double odom_y = last_odom_.pose.pose.position.y;
      const double odom_yaw = quat_to_yaw(last_odom_.pose.pose.orientation);

      // raw map->odom from current PF estimate
      const double raw_map_odom_yaw = normalize_angle(est.yaw - odom_yaw);
      const double c = std::cos(raw_map_odom_yaw);
      const double s = std::sin(raw_map_odom_yaw);

      const double raw_map_odom_x = est.x - (c * odom_x - s * odom_y);
      const double raw_map_odom_y = est.y - (s * odom_x + c * odom_y);

      // ----------------------------
      // A) Update gate conditions
      // ----------------------------

      // (1) Lane fresh?
      double lane_age = -1.0;
      bool lane_fresh = false;
      bool lane_recent_xy = false;
      if (last_lane_stamp_valid_) {
        lane_age = (stamp - last_lane_stamp_).seconds();
        lane_fresh = (lane_age >= 0.0) && (lane_age <= cfg_.lane_fresh_timeout_s);
        lane_recent_xy =
          (lane_age >= 0.0) && (lane_age <= (cfg_.lane_fresh_timeout_s * 1.25));
      }

      // (2) Lane point count enough?
      const bool lane_enough_points_xy =
        (last_lane_point_count_ >= cfg_.lane_min_points_for_update);
      const bool lane_enough_points_yaw =
        (last_lane_point_count_ >= cfg_.lane_min_points_for_yaw_update);

      // (3) PF dominance (confidence)
      double dominance = 0.5;
      if (has_seed && best_weight > 1e-12) {
        dominance = std::clamp((best_weight - second_weight) / best_weight, 0.0, 1.0);
      }
      const bool pf_confident = cluster_compact &&
        ((dominance >= cfg_.dominance_thresh) ||
         (has_cluster_stats && cluster_mass >= cfg_.cluster_mass_thresh));
      const bool pf_bootstrap_ready = cluster_bootstrap_compact && (
        (dominance >= std::min(cfg_.dominance_thresh, 0.06)) ||
        (has_cluster_stats && cluster_mass >= std::min(cfg_.cluster_mass_thresh, 0.55)));
      const bool match_good_for_tf =
        !has_pose_match ||
        (pose_match_confidence >= cfg_.match_confidence_min_for_tf_update);

      // (4) Jump gate vs current map->odom (if already valid)
      bool is_jump = false;
      bool xy_jump = false;
      bool yaw_jump = false;
      if (map_odom_valid_) {
        const double dx = raw_map_odom_x - map_odom_x_;
        const double dy = raw_map_odom_y - map_odom_y_;
        const double dist = std::hypot(dx, dy);
        const double dyaw = std::abs(normalize_angle(raw_map_odom_yaw - map_odom_yaw_));
        xy_jump = (dist > cfg_.jump_dist_thresh_m);
        yaw_jump = (dyaw > jump_yaw_thresh_rad_);
        is_jump = xy_jump || yaw_jump;
      }

      // Yaw는 pose 일관성이 있으면 lane gate를 조금 느슨하게 두고,
      // XY는 기존처럼 최근 lane을 요구하되 freshness만 살짝 완화한다.
      const bool pf_update_ready =
        (map_odom_valid_ ? pf_confident : pf_bootstrap_ready) &&
        match_good_for_tf;
      const bool yaw_reference_ready =
        stabilized_pose_valid_ || path_start_valid_ || map_odom_valid_;
      bool allow_yaw_update = pf_update_ready &&
        (lane_fresh || yaw_reference_ready) &&
        (lane_enough_points_yaw || yaw_reference_ready);
      bool allow_xy_update = lane_recent_xy && lane_enough_points_xy && pf_update_ready;
      bool allow_yaw_coast =
        map_odom_valid_ && stabilized_pose_valid_ && !allow_yaw_update;
      bool allow_xy_coast =
        map_odom_valid_ && stabilized_pose_valid_ && !allow_xy_update;

      // 점프 판단 추가조건, 일단 0.7 이상일 때만 점프 판단로직 들어가도록 -> 점프 판단로직이 너무 민감해서 일단 강화
      const bool pf_confident_for_jump = cluster_compact && (
        (dominance >= std::max(cfg_.dominance_thresh, 0.70)) ||
        (has_cluster_stats && cluster_mass >= std::max(cfg_.cluster_mass_thresh, 0.75)));
      const bool jump_confirmation_ready =
        lane_recent_xy && lane_enough_points_yaw && pf_confident_for_jump;
      const bool weak_match_for_jump_hold =
        !has_pose_match ||
        (pose_match_confidence < 0.65) ||
        (has_pose_match && pose_match_metrics.weighted_score < 0.40) ||
        (has_pose_match && pose_match_metrics.inlier_ratio < 0.50);
      const bool strong_match_for_release =
        has_pose_match &&
        (pose_match_confidence >= 0.75) &&
        (pose_match_metrics.weighted_score >= 0.80) &&
        (pose_match_metrics.inlier_ratio >= 0.85);
      const bool jump_hold_candidate =
        jump_confirmation_ready && is_jump && weak_match_for_jump_hold;
      constexpr int kJumpReleaseRequiredFrames = 2;

      // weak match를 동반한 jump만 hold 상태로 들어가고,
      // strong match가 연속으로 들어오면 release해서 pose freeze를 막는다.
      if (!jump_hold_active_) {
        if (jump_hold_candidate) {
          jump_consistent_count_++;
          if (jump_consistent_count_ >= cfg_.relocalize_required_frames) {
            jump_hold_active_ = true;
            jump_release_count_ = 0;
          }
        } else {
          jump_consistent_count_ = 0;
          jump_release_count_ = 0;
        }
      } else {
        if (!jump_confirmation_ready || !is_jump) {
          jump_hold_active_ = false;
          jump_consistent_count_ = 0;
          jump_release_count_ = 0;
        } else if (strong_match_for_release) {
          jump_release_count_++;
          if (jump_release_count_ >= kJumpReleaseRequiredFrames) {
            jump_hold_active_ = false;
            jump_consistent_count_ = 0;
            jump_release_count_ = 0;
          }
        } else {
          jump_release_count_ = 0;
        }
      }

      if (jump_hold_active_ && (yaw_jump || xy_jump)) {
        allow_yaw_update = false;
        allow_xy_update = false;
        allow_yaw_coast = map_odom_valid_ && stabilized_pose_valid_;
        allow_xy_coast = map_odom_valid_ && stabilized_pose_valid_;
      }

      // Final authority: weak pose-match quality must never permit a direct PF update.
      const bool final_weak_block =
        !has_pose_match ||
        pose_match_confidence < 0.65 ||
        pose_match_metrics.weighted_score < 0.40 ||
        pose_match_metrics.inlier_ratio < 0.45;
      if (final_weak_block) {
        allow_yaw_update = false;
        allow_xy_update = false;
        allow_yaw_coast = map_odom_valid_ && stabilized_pose_valid_;
        allow_xy_coast = map_odom_valid_ && stabilized_pose_valid_;
      }

      // --- Extended bad period / post-bad recovery gate (시간 기반) ---
      // 프레임 카운터 방식은 unlogged brief good 프레임이 카운터를 리셋해 실패.
      // 시간 기반: 마지막 good 프레임으로부터 3초 이상 경과 → extended bad period.
      // 3초 gap 이후 첫 good 프레임 → in_post_bad_recovery_ = true.
      // 4 연속 good 프레임 확인 후에만 xy_update 허용.
      // extended bad 기간 동안 coast도 동결 (garbage PF 평균으로 map_odom 드리프트 차단).
      constexpr double kBadGapTriggerS = 8.0;   // 3.0 → 8.0: 차선 없는 구간(5~6s) coast 유지
      constexpr int kPostBadRecoveryFrames = 2;  // 4 → 2: 회복 후 xy update 더 빠르게 허용
      const double time_since_good_frame = last_good_lane_stamp_valid_ ?
        (stamp - last_good_lane_stamp_).seconds() : 9999.0;
      if (!final_weak_block) {
        if (last_good_lane_stamp_valid_ && time_since_good_frame > kBadGapTriggerS) {
          in_post_bad_recovery_ = true;
          post_bad_recovery_count_ = 0;
        }
        last_good_lane_stamp_ = stamp;
        last_good_lane_stamp_valid_ = true;
        last_good_stabilized_pose_ = stabilized_pose_;
        last_good_stabilized_pose_valid_ = stabilized_pose_valid_;
        if (in_post_bad_recovery_) {
          post_bad_recovery_count_++;
          if (post_bad_recovery_count_ >= kPostBadRecoveryFrames) {
            in_post_bad_recovery_ = false;
          } else {
            // Good 프레임이 아직 부족: xy_update 억제, coast만 허용
            allow_xy_update = false;
            allow_xy_coast = map_odom_valid_ && stabilized_pose_valid_;
          }
        }
      } else {
        post_bad_recovery_count_ = 0;
      }
      if (final_weak_block && time_since_good_frame > kBadGapTriggerS) {
        // 긴 붕괴 중 coast도 동결
        allow_xy_coast = false;
        allow_yaw_coast = false;
      }

      double backward_right_delta_forward = 0.0;
      double backward_right_delta_lateral = 0.0;
      bool backward_right_block = false;
      if (cfg_.block_backward_right_xy_update && map_odom_valid_) {
        const double dx = raw_map_odom_x - map_odom_x_;
        const double dy = raw_map_odom_y - map_odom_y_;
        const double cyaw = std::cos(est.yaw);
        const double syaw = std::sin(est.yaw);
        backward_right_delta_forward = cyaw * dx + syaw * dy;
        backward_right_delta_lateral = -syaw * dx + cyaw * dy;
        const bool pulls_backward_right =
          (backward_right_delta_forward <= -cfg_.backward_right_block_min_backward_m) &&
          (backward_right_delta_lateral <= -cfg_.backward_right_block_min_right_m);
        const bool release_backward_right_block =
          has_pose_match &&
          (pose_match_confidence >= cfg_.backward_right_block_release_match_confidence) &&
          (pose_match_metrics.weighted_score >= cfg_.backward_right_block_release_score) &&
          (pose_match_metrics.inlier_ratio >= cfg_.backward_right_block_release_inlier);
        backward_right_block = pulls_backward_right && !release_backward_right_block;
        if (backward_right_block) {
          allow_xy_update = false;
          allow_xy_coast = false;
        }
      }

      // 상태 요약 로그: 2초마다 핵심 값만 출력
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "[PF] 포인트=%d 일치=%.2f 인라이어=%.2f 신뢰=%.2f xy허용=%d yaw허용=%d 점프홀드=%d",
        last_lane_point_count_,
        has_pose_match ? pose_match_metrics.weighted_score : -1.0f,
        has_pose_match ? pose_match_metrics.inlier_ratio : -1.0f,
        pose_match_confidence,
        allow_xy_update ? 1 : 0,
        allow_yaw_update ? 1 : 0,
        jump_hold_active_ ? 1 : 0);

      // 문제 발생 시 경고
      if (final_weak_block || jump_hold_active_) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 500,
          "[PF] 블록 일치=%.2f 인라이어=%.2f 신뢰=%.2f weak=%d 점프홀드=%d xy허용=%d",
          has_pose_match ? pose_match_metrics.weighted_score : -1.0f,
          has_pose_match ? pose_match_metrics.inlier_ratio : -1.0f,
          pose_match_confidence,
          final_weak_block ? 1 : 0,
          jump_hold_active_ ? 1 : 0,
          allow_xy_update ? 1 : 0);
      }
      if (backward_right_block) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 500,
          "[PF] 오른쪽-후방 XY 보정 차단 fwd=%.3f lat=%.3f 일치=%.2f 인라이어=%.2f 신뢰=%.2f",
          backward_right_delta_forward,
          backward_right_delta_lateral,
          has_pose_match ? pose_match_metrics.weighted_score : -1.0f,
          has_pose_match ? pose_match_metrics.inlier_ratio : -1.0f,
          pose_match_confidence);
      }

      // 상세 디버그 (debug: true 일 때만)
      if (cfg_.debug) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "[gate] fresh=%d recent_xy=%d age=%.3f pts=%d(xy=%d yaw=%d) dom=%.2f(th=%.2f) mass=%.2f(th=%.2f) rms=%.3f(compact=%d th=%.2f) match=%.2f inlier=%.2f cov=%.2f mconf=%.2f(tf=%.2f) jump_xy=%d jump_yaw=%d jc=%d/%d jhold=%d jr=%d weak=%d strong=%d br=%d br_fwd=%.3f br_lat=%.3f allow_yaw=%d allow_xy=%d coast_yaw=%d coast_xy=%d map_odom_valid=%d",
          lane_fresh ? 1 : 0,
          lane_recent_xy ? 1 : 0,
          lane_age,
          last_lane_point_count_,
          cfg_.lane_min_points_for_update,
          cfg_.lane_min_points_for_yaw_update,
          dominance,
          cfg_.dominance_thresh,
          has_cluster_stats ? cluster_mass : 0.0,
          cfg_.cluster_mass_thresh,
          has_cluster_stats ? cluster_rms_xy : -1.0,
          cluster_compact ? 1 : 0,
          cfg_.cluster_rms_thresh_m,
          has_pose_match ? pose_match_metrics.weighted_score : -1.0,
          has_pose_match ? pose_match_metrics.inlier_ratio : -1.0,
          has_pose_match ? pose_match_metrics.forward_coverage : -1.0,
          pose_match_confidence,
          cfg_.match_confidence_min_for_tf_update,
          xy_jump ? 1 : 0,
          yaw_jump ? 1 : 0,
          jump_consistent_count_,
          cfg_.relocalize_required_frames,
          jump_hold_active_ ? 1 : 0,
          jump_release_count_,
          final_weak_block ? 1 : 0,
          strong_match_for_release ? 1 : 0,
          backward_right_block ? 1 : 0,
          backward_right_delta_forward,
          backward_right_delta_lateral,
          allow_yaw_update ? 1 : 0,
          allow_xy_update ? 1 : 0,
          allow_yaw_coast ? 1 : 0,
          allow_xy_coast ? 1 : 0,
          map_odom_valid_ ? 1 : 0);
      }

      // ----------------------------
      // Apply update (or freeze)
      // ----------------------------
      // lane없는 경우 map->odom 초기화는 위험함. 
      // if (!map_odom_valid_) {
      //   // 초기엔 한 번은 잡아야 함: 다만 lane_fresh/points/confidence 조건을 만족할 때만 잡자.
      //   if (allow_update || (!last_lane_stamp_valid_)) {
      //     map_odom_x_ = raw_map_odom_x;
      //     map_odom_y_ = raw_map_odom_y;
      //     map_odom_yaw_ = raw_map_odom_yaw;
      //     map_odom_valid_ = true;
      //   }
      // }

      // cmh --> 초기 map->odom은 path_start_init or lane_fresh기반으로 잡도록
      if (!map_odom_valid_) {
        if (allow_xy_update) {   // 초기 XY는 보수적으로 lane 기반일 때만
          map_odom_x_ = raw_map_odom_x;
          map_odom_y_ = raw_map_odom_y;
          map_odom_yaw_ = raw_map_odom_yaw;
          map_odom_valid_ = true;
        } else {
          // 아직 초기화 안 함 (TF publish도 못함)
        }
      }
      else {
        const double confidence_gain = std::clamp(
          0.55 * dominance + 0.45 * (has_cluster_stats ? cluster_mass : dominance),
          0.20,
          1.0);

        double yaw_confidence_gain = std::clamp(
          confidence_gain,
          lane_fresh ? 0.55 : 0.40,
          1.0);
        double xy_confidence_gain = std::clamp(confidence_gain, 0.18, 1.0);

        if (yaw_jump) {
          yaw_confidence_gain *= 0.75;
        }
        if (xy_jump) {
          xy_confidence_gain *= 0.50;
        }

        if (allow_yaw_update) {
          const double yaw_err = normalize_angle(raw_map_odom_yaw - map_odom_yaw_);
          const double yaw_step = std::clamp(
            yaw_err, -max_map_odom_yaw_step_, max_map_odom_yaw_step_);
          map_odom_yaw_ = normalize_angle(
            map_odom_yaw_ + map_odom_yaw_smoothing_gain_ * yaw_confidence_gain * yaw_step);
        } else if (allow_yaw_coast) {
          const double yaw_err = normalize_angle(raw_map_odom_yaw - map_odom_yaw_);
          const double yaw_step = std::clamp(
            yaw_err, -max_map_odom_yaw_step_, max_map_odom_yaw_step_);
          map_odom_yaw_ = normalize_angle(
            map_odom_yaw_ + cfg_.map_odom_yaw_coast_gain * yaw_step);
        }
        if (allow_xy_update) {
          apply_bounded_map_odom_xy_update(
            raw_map_odom_x,
            raw_map_odom_y,
            map_odom_xy_smoothing_gain_ * xy_confidence_gain,
            stamp);
        } else if (allow_xy_coast) {
          apply_bounded_map_odom_xy_update(
            raw_map_odom_x,
            raw_map_odom_y,
            cfg_.map_odom_xy_coast_gain,
            stamp);
        }
      }

      // TF는 항상 publish(끊기지 않게)
      if (map_odom_valid_) {
        last_map_odom_update_stamp_ = stamp;
        publish_map_to_odom_tf(stamp);
      }
    }

    if (particles_pub_ && particles_pub_->get_subscription_count() > 0) {
      geometry_msgs::msg::PoseArray pa;
      pa.header = msg.header;
      pa.poses.reserve(cfg_.num_particles);
      for (const auto &p : active_filter.particles()) {
        geometry_msgs::msg::Pose pi;
        pi.position.x = p.x;
        pi.position.y = p.y;

        tf2::Quaternion qi;
        qi.setRPY(0.0, 0.0, p.yaw);
        pi.orientation.x = qi.x();
        pi.orientation.y = qi.y();
        pi.orientation.z = qi.z();
        pi.orientation.w = qi.w();
        pa.poses.push_back(pi);
      }
      particles_pub_->publish(pa);
    }
  }

  void publish_map_to_odom_tf(const rclcpp::Time &stamp)
  {
    if (!map_odom_valid_) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = cfg_.tf_parent_frame;
    tf_msg.child_frame_id = cfg_.tf_child_frame;
    tf_msg.transform.translation.x = map_odom_x_;
    tf_msg.transform.translation.y = map_odom_y_;
    tf_msg.transform.translation.z = 0.0;

    tf2::Quaternion q_map_odom;
    q_map_odom.setRPY(0.0, 0.0, map_odom_yaw_);
    tf_msg.transform.rotation.x = q_map_odom.x();
    tf_msg.transform.rotation.y = q_map_odom.y();
    tf_msg.transform.rotation.z = q_map_odom.z();
    tf_msg.transform.rotation.w = q_map_odom.w();
    tf_broadcaster_->sendTransform(tf_msg);
  }

  LanePFConfig cfg_;
  std::string config_file_path_;
  LanePFMapModel map_model_;
  LanePFMapModel stopline_map_model_;
  LanePFMeasurementBuffer lane_buffer_;
  LanePFMeasurementBuffer stopline_buffer_;
  LaneParticleFilter particle_filter_;
  LaneParticleFilter publish_filter_;

  nav_msgs::msg::Odometry last_odom_;
  bool last_odom_valid_{false};
  std::deque<nav_msgs::msg::Odometry> odom_buffer_;
  double odom_buffer_horizon_s_{15.0};
  double lane_future_tolerance_s_{0.06};
  double max_lane_replay_lag_s_{0.20};
  std::deque<PfSnapshot> pf_history_;
  double pf_history_horizon_s_{3.0};
  double pf_snapshot_period_s_{0.03};
  rclcpp::Time pf_state_stamp_;
  bool pf_state_stamp_valid_{false};
  rclcpp::Time publish_state_stamp_;
  bool publish_state_stamp_valid_{false};
  bool warned_odom_frame_{false};
  bool warned_lane_frame_{false};
  bool warned_path_frame_{false};
  double map_odom_x_{0.0};
  double map_odom_y_{0.0};
  double map_odom_yaw_{0.0};
  bool map_odom_valid_{false};
  bool map_lut_ready_{false};
  bool warned_map_republish_{false};
  double map_odom_xy_smoothing_gain_{0.22};
  double map_odom_yaw_smoothing_gain_{0.10};
  double max_map_odom_xy_rate_{1.0};
  double max_map_odom_yaw_step_{3.0 * M_PI / 180.0};
  rclcpp::Time last_map_odom_update_stamp_;
  // 생성자에서 cfg읽어서 넣어주고있음. 의미없음 이 기본값은 
  double jump_yaw_thresh_rad_{0.0}; // 점프 판단용 yaw 기준 (55도 정도로, 실제로는 거리도 같이 봄)
  double max_pose_yaw_rate_rad_s_{120.0 * M_PI / 180.0};
  double ema_alpha_min_{0.12};
  double ema_alpha_max_{0.55};
  LanePFPoseEstimate stabilized_pose_{0.0, 0.0, 0.0};
  bool stabilized_pose_valid_{false};
  rclcpp::Time last_pose_stamp_;
  double prev_best_weight_{0.0};
  bool prev_best_weight_valid_{false};
  std::vector<LanePFPoseEstimate> path_points_;
  int last_path_nearest_idx_{0};
  bool last_path_nearest_idx_valid_{false};
  LanePFPoseEstimate path_start_{0.0, 0.0, 0.0};
  bool path_start_valid_{false};
  bool path_start_init_done_{false};
  GpsMeasurement last_gps_;
  bool last_gps_valid_{false};
  int gps_relocalize_count_{0};
  int gps_drift_guard_count_{0};
  int gps_lane_hop_count_{0};
  rclcpp::Time last_gps_relocalize_stamp_;
  bool last_gps_relocalize_stamp_valid_{false};
  bool warned_gps_frame_{false};
  int low_confidence_path_recovery_count_{0};
  LanePFPoseEstimate last_good_stabilized_pose_{0.0, 0.0, 0.0};
  bool last_good_stabilized_pose_valid_{false};

  rclcpp::Time last_stopline_stamp_;
  bool last_stopline_stamp_valid_{false};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<OdomMsg>::SharedPtr odom_sub_;
  rclcpp::Subscription<LaneMsg>::SharedPtr lane_sub_;
  rclcpp::Subscription<LaneMsg>::SharedPtr stopline_sub_;
  rclcpp::Subscription<PathMsg>::SharedPtr path_sub_;
  rclcpp::Subscription<GpsMsg>::SharedPtr gps_sub_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr global_pose_stamped_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr raw_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr path_filtered_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr gps_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_pub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::mutex pf_mutex_;
  std::mt19937 rng_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<LanePFLocalizer>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
