#pragma once

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <seame_msgs/msg/longitudinal_command.hpp>

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <optional>
#include <string>
#include <vector>
#include <mutex>
#include <cstdint>

namespace control
{

class GlobalControlNode : public rclcpp::Node
{
public:
  GlobalControlNode();

private:
  struct Point2D
  {
    double x; // lateral (left +, right -) or your convention (we will set it)
    double y; // forward
  };

  struct TargetSelection
  {
    int nearest_idx{-1};
    int target_idx{-1};
    Point2D target_base{0.0, 0.0};
    geometry_msgs::msg::Point target_map{};
    double actual_ld{0.0};
    double nearest_heading{0.0};
    double target_heading{0.0};
    double nearest_heading_error{0.0};
    double target_heading_error{0.0};
    bool used_nearest_heading_fallback{false};
    bool used_target_heading_fallback{false};
    bool used_branch_hop_fallback{false};
  };

  // ===== ROS callbacks / loop =====
  void on_path(const nav_msgs::msg::Path::SharedPtr msg);
  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void on_centerline(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void on_longitudinal_cmd(const seame_msgs::msg::LongitudinalCommand::SharedPtr msg);
  // [SEAME_PATCH parking_cmd_split] Parking mode 전용 longitudinal 입력 콜백.
  void on_parking_longitudinal_cmd(const seame_msgs::msg::LongitudinalCommand::SharedPtr msg);
  void on_external_pause(const std_msgs::msg::Bool::SharedPtr msg);
  void on_parking_mode_enter(const std_msgs::msg::Bool::SharedPtr msg);
  void on_parking_mode_exit(const std_msgs::msg::Bool::SharedPtr msg);
  void on_parking_maneuver_active(const std_msgs::msg::Bool::SharedPtr msg);
  void on_timer();

  // ===== Pure pursuit helpers =====
  bool find_nearest_index_windowed(
    const nav_msgs::msg::Path & path_map,
    double map_x, double map_y, double map_yaw,
    int last_idx,
    int back_window,
    int forward_window,
    int extra_adv_limit,
    const std::optional<double> & reference_heading,
    bool enforce_heading_consistency,
    int & best_idx,
    double & best_heading,
    double & best_heading_error,
    bool & rejected_by_heading) const;

	  bool compute_lookahead_target_base_windowed(
	    const nav_msgs::msg::Path & path_map,
	    double map_x, double map_y, double map_yaw,
	    double lookahead_dist,
	    double min_lookahead_for_call,
	    int extra_adv_limit,
	    int extra_tgt_limit,
	    TargetSelection & selection);

	  bool compute_lookahead_target_base(
	    const nav_msgs::msg::Path & path_map,
	    double map_x, double map_y, double map_yaw,
	    double lookahead_dist,
	    double min_lookahead_for_call,
	    Point2D & target_base,
	    geometry_msgs::msg::Point & target_map_out,
	    double & actual_ld) const;

  bool compute_path_segment_heading(
    const nav_msgs::msg::Path & path_map,
    int anchor_idx,
    double & heading) const;

  Point2D map_point_to_base(
    double map_x,
    double map_y,
    double map_yaw,
    const geometry_msgs::msg::Point & point) const;

  bool compute_candidate_heading_error(
    const nav_msgs::msg::Path & path_map,
    int idx,
    double vehicle_heading,
    const std::optional<double> & reference_heading,
    double & path_heading,
    double & vehicle_heading_error,
    double & reference_heading_error) const;

  bool branch_hop_override_allowed(
    double vehicle_heading,
    const std::optional<double> & reference_heading,
    double candidate_heading) const;

  bool build_target_from_index(
    const nav_msgs::msg::Path & path_map,
    double map_x,
    double map_y,
    double map_yaw,
    int nearest_idx,
    int target_idx,
    double min_forward,
    double min_actual_ld,
    TargetSelection & selection) const;

  bool try_reuse_previous_target(
    const nav_msgs::msg::Path & path_map,
    double map_x,
    double map_y,
    double map_yaw,
    double min_forward,
    double min_actual_ld,
    TargetSelection & selection) const;

  void compute_target_geometry_thresholds(
    double lookahead_dist,
    double min_lookahead_for_call,
    double & min_forward,
    double & min_actual_ld) const;

  // [RAPP P1-2] 경로 3점 Menger 곡률 계산 (nearest_idx 기준)
  double compute_path_curvature(
    const nav_msgs::msg::Path & path,
    int anchor_idx) const;

  static double yaw_from_quat(const geometry_msgs::msg::Quaternion & q);

  void publish_target_marker_map(const geometry_msgs::msg::Point & p_map, const std::string & frame_id);
  void publish_robot_pose_marker_map(double x, double y, double yaw, const std::string & frame_id);

  // ===== Params =====
  void LoadParam();

private:
  // --- topics ---
  std::string path_topic_ = "/global_path";
  std::string pose_topic_ = "/global_pose";
  std::string cmd_topic_  = "/ackermann_cmd";
  std::string centerline_topic_ = "/center_line_points";
  std::string longitudinal_cmd_topic_ = "/longitudinal_cmd";
  // [SEAME_PATCH parking_cmd_split] Parking mode에서만 읽는 별도 longitudinal 토픽.
  std::string parking_longitudinal_cmd_topic_ = "/longitudinal_cmd/parking";
  double longitudinal_cmd_timeout_s_ = 0.8;
  std::string pause_topic_ = "/parking/control_pause";
  std::string parking_mode_enter_topic_ = "/parking/mode_enter";
  std::string parking_mode_exit_topic_ = "/parking/mode_exit";
  std::string parking_maneuver_active_topic_ = "/parking/maneuver_active";
  std::string planning_mode_ = "default";
  std::string config_file_ = "src/Params/config.yaml";

  // --- pure pursuit params ---
  double min_lookahead_      = 0.3;
  double max_lookahead_      = 1.2;

  double car_L               = 0.26;  // wheelbase
  double base_speed_         = 0.6;
  double min_speed_          = 0.2;
  double max_speed_          = 1.2;

  double max_angular_z_      = 1.0; // now used as max steering angle (rad)
  double g_steergain         = 1.0;
  double steer_sign_         = 1.0; // +1 normal, -1 invert
  double reverse_steer_sign_ = 1.0; // reverse parking only; keeps forward steering unchanged

  // lane centerline correction params
  bool lane_enable_          = true;
  double lane_kp_            = 1.2;
  double lane_max_add_       = 0.15; // [rad]
  double lane_timeout_s_     = 0.2;
  double lane_min_x_         = 0.3;
  double lane_max_x_         = 1.2;  // <=0 disables max-x filter
  double lane_target_x_      = 0.5;  // representative centerline sampling distance in base_link
  double lane_target_window_ = 0.10; // [m] use nearby centerline points around lane_target_x_
  double lane_max_abs_y_     = 0.4;
  int lane_min_points_       = 3;    // minimum centerline samples required for stable lane correction
  double lane_y_bias_        = 0.0;  // static base_link lateral bias compensation
  double lane_heading_kp_    = 0.6;  // heading correction gain from centerline slope [rad/rad]
  double lane_lateral_deadband_ = 0.01; // suppress tiny centerline offsets [m]
  double lane_measurement_alpha_ = 0.35; // temporal smoothing for accepted lane measurements
  double lane_blend_y_jump_   = 0.04; // soften medium lateral jumps [m]
  double lane_reject_y_jump_  = 0.12; // reject large lateral jumps [m]
  double lane_blend_heading_jump_rad_ = 0.10; // soften medium heading jumps [rad]
  double lane_reject_heading_jump_rad_ = 0.30; // reject large heading jumps [rad]
  double lane_max_fit_rms_    = 0.04; // reject noisy centerline fits [m]
  bool lane_consistency_enable_ = true;
  double lane_consistency_min_pp_rad_ = 0.04;
  double lane_consistency_min_lane_rad_ = 0.03;
  double lane_turn_heading_scale_ = 0.25; // scale centerline heading before using it as a guard term
  double lane_guard_activation_y_ = 0.05; // do not alter PP steer unless lateral error is clearly meaningful
  double lane_inside_guard_y_ = 0.02; // soft lateral-error threshold for lane-departure guard
  bool lane_centering_assist_enable_ = false; // optionally add bounded steer toward centerline
  double lane_centering_assist_y_ = 0.04; // start active assist above this lateral error
  double lane_centering_assist_gain_ = 0.8; // scale the additive centerline assist
  double lane_centering_assist_max_add_ = 0.05; // max additive steer from active centering assist
  double lane_departure_reduction_gain_ = 1.8; // amplify steer reduction when lane departure is detected
  double lane_departure_hard_cap_ratio_ = 0.25; // hard departure keeps at most this fraction of PP steer
  bool lane_use_curve_cap_ = false; // keep PP dominant by default; curve cap is opt-in
  double lane_curve_cap_margin_rad_ = 0.05; // allow small margin over centerline-implied steer
  double lane_curve_cap_inside_y_ = 0.015; // enable curve-based cap once inside-cutting is noticeable


  // [RAPP P1-3] Curvature-based speed regulation
  double max_lateral_accel_      = 1.5;   // [m/s²] 최대 허용 횡가속도
  double min_curvature_          = 0.001; // [1/m]  직선 구간 0 나눔 방지
  double curvature_preview_dist_ = 1.5;  // [m]   전방 곡률 예측 거리
  double lane_large_error_y_ = 0.08;
  double steer_cmd_alpha_ = 0.40;
  double steer_cmd_max_rate_ = 1.20;
  double steer_cmd_flip_rate_ = 0.55;
  double speed_cmd_alpha_ = 0.35;
  double speed_cmd_max_up_per_s_ = 0.70;
  double speed_cmd_max_down_per_s_ = 1.20;
  double pose_aging_threshold_s_ = 0.08;
  double pose_stale_threshold_s_ = 0.20;
  double pose_stop_threshold_s_ = 0.35;
  bool pose_age_relax_index_limit_enable_ = true;
  double pose_age_relax_gain_ = 2.0;
  int pose_age_relax_extra_adv_max_ = 40;
  int pose_age_relax_extra_tgt_max_ = 80;
  bool pose_stale_limit_speed_enable_ = true;
  double pose_stale_limit_speed_mps_ = 0.5;
  bool heading_consistency_enable_ = true;
  double heading_consistency_max_error_rad_ = 35.0 * M_PI / 180.0;
  bool target_sign_flip_suppression_enable_ = true;
  double target_sign_flip_min_abs_lat_ = 0.03;
  double target_sign_flip_lateral_jump_thresh_ = 0.05;
  double target_sign_flip_max_heading_error_rad_ = 18.0 * M_PI / 180.0;
  int target_sign_flip_required_cycles_ = 2;
  bool parking_target_sign_flip_suppression_enable_ = true;
  double parking_target_sign_flip_min_abs_lat_ = 0.008;
  double parking_target_sign_flip_lateral_jump_thresh_ = 0.015;
  double parking_target_sign_flip_max_heading_error_rad_ = 14.0 * M_PI / 180.0;
  int parking_target_sign_flip_required_cycles_ = 3;
  bool branch_hop_block_enable_ = true;
  int branch_hop_neighborhood_nearest_ = 20;
  int branch_hop_neighborhood_target_ = 60;
  int branch_hop_max_index_jump_ = 24;
  bool branch_hop_allow_on_large_heading_change_ = true;

  // Complementary yaw filter (angular velocity 기반, frame 독립)
  double odom_wyaw_          = 0.0;   // /odometry/filtered twist.angular.z [rad/s]
  bool   has_odom_yaw_       = false;
  double blended_yaw_        = 0.0;   // 이전 루프에서 계산된 blended yaw
  bool   has_blended_yaw_    = false;
  double yaw_complementary_beta_ = 0.40;  // 0=odom only, 1=PF only

  // 초기 path 방향 bootstrap (PF yaw 수렴 전 대체)
  bool   has_bootstrap_yaw_      = false;
  double bootstrap_yaw_          = 0.0;
  int    bootstrap_pose_count_   = 0;
  int    bootstrap_yaw_min_poses_ = 10;  // 이 횟수만큼 pose 수신 후 bootstrap 해제

  // --- reverse parking params ---
  bool   parking_reverse_enable_          = true;
  double reverse_lookahead_distance_      = 0.35;   // 후진은 짧게
  double parking_maneuver_reverse_lookahead_distance_ = 0.18;
  double parking_maneuver_forward_lookahead_distance_ = 0.18;
  double reverse_control_point_x_offset_ = -0.15;  // 후진 방향으로 오프셋
  double reverse_max_speed_              = 15.0;   // reverse speed limit, same command units as base_speed
  bool   reverse_disable_lane_guard_     = true;

  // --- runtime reverse state ---
  bool   reverse_tracking_{false};

  // control point offset along heading (+ forward, - backward) [m]
  double control_point_x_offset_ = 0.2;

  // [path-parking] lane 이탈량 기반 속도 감속 파라미터
  double lane_speed_slow_start_y_ = 0.08;
  double lane_speed_slow_full_y_  = 0.20;
  double lane_speed_min_scale_    = 0.5;

  double control_rate_hz_    = 30.0;

  bool publish_markers_      = true;
  bool control_debug_logs_   = false;
  bool steer_debug_          = false;
  bool stop_at_goal_         = true;
  double goal_stop_dist_     = 0.30; // [m]
  double parking_goal_stop_dist_ = 0.05; // [m] parking maneuver goal stop only
  int goal_stop_index_window_{20};   // end 구간으로 진입했을 때만 정지 허용
  bool goal_reached_         = false;
  bool external_pause_{false};
  bool pause_stop_sent_{false};
  bool parking_mode_active_{false};
  bool parking_maneuver_active_{false};
  bool post_parking_exit_transition_enable_{true};
  double post_parking_exit_transition_s_{1.2};
  double post_parking_exit_start_lookahead_{0.12};
  double post_parking_exit_start_speed_{18.0};
  std::optional<rclcpp::Time> post_parking_exit_stamp_;

  // 점프하는 상황에서 이상한 목표점 선택 방지 
  int last_nearest_idx_{0}; // 최근접 인덱스, path가 업데이트되면 초기화됨
  bool strict_path_order_{true};      // true면 인덱스 역행/과도한 점프 방지
  int max_index_advance_per_cycle_{12}; // 한 제어주기 최대 인덱스 전진량
  int max_index_backtrack_per_cycle_{4}; // 한 제어주기 최대 최근접 인덱스 후진량
  int last_target_idx_{0};
  int max_target_advance_per_cycle_{26};
  int max_target_backtrack_per_cycle_{4};
  double target_min_forward_distance_{0.12};
  double target_min_actual_ld_ratio_{0.55};
  bool has_prev_target_base_{false};
  Point2D prev_target_base_{0.0, 0.0};
  int pending_target_flip_sign_{0};
  int pending_target_flip_cycles_{0};

  // 조향 튐 방지 
  double prev_steer_cmd_{0.0};
  double prev_speed_cmd_{0.0};
  rclcpp::Time last_ctrl_stamp_;
  double lane_steer_lp_{0.0};

  // lane centerline state
  std::mutex lane_mtx_;
  bool has_lane_center_{false};
  double lane_center_x_{0.0};
  double lane_center_y_{0.0};
  double lane_center_heading_{0.0};
  double lane_center_curve_steer_{0.0};
  bool lane_center_curve_valid_{false};
  int lane_center_points_{0};
  rclcpp::Time lane_center_stamp_;

  // --- stored latest data ---
  std::optional<nav_msgs::msg::Path> latest_path_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_pose_;
  std::optional<seame_msgs::msg::LongitudinalCommand> latest_longitudinal_cmd_;
  std::optional<rclcpp::Time> latest_longitudinal_cmd_stamp_;
  // [SEAME_PATCH parking_cmd_split] parking 모드 전용 latest cmd 캐시.
  std::optional<seame_msgs::msg::LongitudinalCommand> latest_parking_longitudinal_cmd_;
  std::optional<rclcpp::Time> latest_parking_longitudinal_cmd_stamp_;
  std::uint64_t last_path_signature_{0ULL};
  bool has_path_signature_{false};
  int prev_path_size_{-1};   // path 교체 감지용 (patch 케이스와 parking 케이스 구분)
  bool force_reseed_next_path_{false};

  // --- ROS interface ---
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr centerline_sub_;
  rclcpp::Subscription<seame_msgs::msg::LongitudinalCommand>::SharedPtr longitudinal_cmd_sub_;
  // [SEAME_PATCH parking_cmd_split] parking 전용 longitudinal subscriber.
  rclcpp::Subscription<seame_msgs::msg::LongitudinalCommand>::SharedPtr parking_longitudinal_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_mode_enter_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_mode_exit_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_maneuver_active_sub_;

  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr target_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pose_marker_pub_;

  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace control
