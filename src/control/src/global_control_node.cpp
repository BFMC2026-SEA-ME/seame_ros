#include "control/global_control_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <vector>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>

// ld는 control point 기준으로 계산해야함

namespace control
{

namespace
{

double normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

int sign_with_deadband(double value, double deadband)
{
  if (value > deadband) {
    return 1;
  }
  if (value < -deadband) {
    return -1;
  }
  return 0;
}

}  // namespace

GlobalControlNode::GlobalControlNode()
: rclcpp::Node("global_control_node")
{
  config_file_ = declare_parameter("config_file", config_file_);
  control_debug_logs_ = declare_parameter("control_debug_logs", control_debug_logs_);
  LoadParam();

  // 런치/디버깅에서 자주 바꾸는 최소 파라미터만 ROS param override로 남긴다.
  publish_markers_ = declare_parameter("publish_markers", publish_markers_);
  steer_debug_ = declare_parameter("steer_debug", steer_debug_);
  path_topic_  = declare_parameter("path_topic",  path_topic_);
  pose_topic_  = declare_parameter("pose_topic",  pose_topic_);
  pause_topic_ = declare_parameter("pause_topic", pause_topic_);
  parking_mode_enter_topic_ =
    declare_parameter("parking_mode_enter_topic", parking_mode_enter_topic_);
  parking_mode_exit_topic_ =
    declare_parameter("parking_mode_exit_topic", parking_mode_exit_topic_);
  parking_maneuver_active_topic_ =
    declare_parameter("parking_maneuver_active_topic", parking_maneuver_active_topic_);
  planning_mode_ = declare_parameter("planning_mode", planning_mode_);
  longitudinal_cmd_timeout_s_ =
    declare_parameter("longitudinal_cmd_timeout_s", longitudinal_cmd_timeout_s_);
  yaw_complementary_beta_ =
    declare_parameter("yaw_complementary_beta", yaw_complementary_beta_);
  // [SEAME_PATCH parking_cmd_split] Parking mode 전용 longitudinal topic override.
  parking_longitudinal_cmd_topic_ = declare_parameter(
    "parking_longitudinal_cmd_topic", parking_longitudinal_cmd_topic_);
  {
    std::string normalized_mode = planning_mode_;
    std::transform(
      normalized_mode.begin(), normalized_mode.end(), normalized_mode.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    parking_mode_active_ = (normalized_mode == "parking");
  }

  auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  auto low_latency_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  auto state_qos = rclcpp::QoS(rclcpp::KeepLast(10));      // reliable
  auto lane_qos = rclcpp::SensorDataQoS();

  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    path_topic_, path_qos,
    std::bind(&GlobalControlNode::on_path, this, std::placeholders::_1));

  pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    pose_topic_, low_latency_qos,
    std::bind(&GlobalControlNode::on_pose, this, std::placeholders::_1));

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", rclcpp::QoS(1).best_effort(),
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      odom_wyaw_    = msg->twist.twist.angular.z;
      has_odom_yaw_ = true;
    });

  centerline_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    centerline_topic_, lane_qos,
    std::bind(&GlobalControlNode::on_centerline, this, std::placeholders::_1));

  longitudinal_cmd_sub_ = create_subscription<seame_msgs::msg::LongitudinalCommand>(
    longitudinal_cmd_topic_, low_latency_qos,
    std::bind(&GlobalControlNode::on_longitudinal_cmd, this, std::placeholders::_1));
  // [SEAME_PATCH parking_cmd_split] parking 전용 longitudinal 구독.
  parking_longitudinal_cmd_sub_ = create_subscription<seame_msgs::msg::LongitudinalCommand>(
    parking_longitudinal_cmd_topic_, low_latency_qos,
    std::bind(&GlobalControlNode::on_parking_longitudinal_cmd, this, std::placeholders::_1));
  pause_sub_ = create_subscription<std_msgs::msg::Bool>(
    pause_topic_, state_qos,
    std::bind(&GlobalControlNode::on_external_pause, this, std::placeholders::_1));
  parking_mode_enter_sub_ = create_subscription<std_msgs::msg::Bool>(
    parking_mode_enter_topic_, state_qos,
    std::bind(&GlobalControlNode::on_parking_mode_enter, this, std::placeholders::_1));
  parking_mode_exit_sub_ = create_subscription<std_msgs::msg::Bool>(
    parking_mode_exit_topic_, state_qos,
    std::bind(&GlobalControlNode::on_parking_mode_exit, this, std::placeholders::_1));
  parking_maneuver_active_sub_ = create_subscription<std_msgs::msg::Bool>(
    parking_maneuver_active_topic_, state_qos,
    std::bind(&GlobalControlNode::on_parking_maneuver_active, this, std::placeholders::_1));

  cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(cmd_topic_, low_latency_qos);

  if (publish_markers_) {
    target_marker_pub_ =
      create_publisher<visualization_msgs::msg::Marker>("/control/global_lookahead_target", 1);
    pose_marker_pub_ =
      create_publisher<visualization_msgs::msg::Marker>("/control/global_robot_pose", 1);
  }

  const double period = 1.0 / std::max(1.0, control_rate_hz_);
  timer_ = create_wall_timer(std::chrono::duration<double>(period),
    std::bind(&GlobalControlNode::on_timer, this));

  if (control_debug_logs_) {
    RCLCPP_INFO(
      get_logger(),
      "[제어] 노드 시작 | path=%s pose=%s Ld=%.2f~%.2f 휠베이스=%.2f 기본속도=%.2f",
      path_topic_.c_str(), pose_topic_.c_str(),
      min_lookahead_, max_lookahead_, car_L, base_speed_);
  }
}

void GlobalControlNode::on_path(const nav_msgs::msg::Path::SharedPtr msg)
{
  if (!msg || msg->poses.empty()) return;

  // Ignore header.stamp churn from periodic republishes and reset indices
  // only when path geometry actually changes.
  std::uint64_t sig = 1469598103934665603ULL;  // FNV-1a offset basis
  const std::uint64_t prime = 1099511628211ULL;
  sig ^= static_cast<std::uint64_t>(msg->poses.size());
  sig *= prime;
  for (const auto & ps : msg->poses) {
    const auto qx = static_cast<std::int64_t>(std::llround(ps.pose.position.x * 1000.0));
    const auto qy = static_cast<std::int64_t>(std::llround(ps.pose.position.y * 1000.0));
    sig ^= static_cast<std::uint64_t>(qx);
    sig *= prime;
    sig ^= static_cast<std::uint64_t>(qy);
    sig *= prime;
  }

  const bool path_changed = (!has_path_signature_) || (sig != last_path_signature_);
  has_path_signature_ = true;
  last_path_signature_ = sig;

  latest_path_ = *msg;
  if (!path_changed) {
    return;
  }

  goal_reached_ = false;

  // Path geometry가 바뀌었을 때 인덱스 처리 (v3 — path-order 보존):
  //
  // 공간 거리 기반 재탐색은 같은 XY를 공유하는 뒤쪽 index(loop closure,
  // 교차점)로 점프해 CSV에 정의된 주행 순서를 파괴할 수 있다.
  // 따라서 같은 size의 path 교체(patch)에서는 **무조건 last_nearest_idx_ 유지**,
  // 구조적 교체(size 변경 또는 첫 path 수신)에서만 full search로 초기화한다.
  //
  // 보장:
  // - patch_path.poses.size() == cached_path_.poses.size() (patcher 설계로 확정)
  // - 따라서 같은 size면 index i가 두 path에서 의미적으로 같은 주행 순서 지점
  // - keep이 순서 보존을 수학적으로 보장
  const int N = static_cast<int>(msg->poses.size());
  const bool first_path = (prev_path_size_ < 0);
  const bool size_changed = (!first_path && N != prev_path_size_);
  const bool forced_reseed = force_reseed_next_path_;
  const bool do_full_search = first_path || size_changed || forced_reseed;

  int reseed_idx = std::clamp(last_nearest_idx_, 0, std::max(0, N - 1));
  if (do_full_search && N > 0) {
    if (first_path) {
      reseed_idx = 0;  // default fallback

      if (latest_pose_.has_value()) {
        const double px = latest_pose_->pose.position.x;
        const double py = latest_pose_->pose.position.y;
        const double pyaw = yaw_from_quat(latest_pose_->pose.orientation);

        constexpr int kInitReseedWindow = 60;       // 60 * 0.03m = 1.8m
        constexpr double kInitReseedMaxDist = 0.80; // [m]
        constexpr double kInitReseedMaxHeadingErr = 60.0 * M_PI / 180.0;

        const int search_end = std::min(N - 1, kInitReseedWindow);
        int best_i = 0;
        double best_d2 = std::numeric_limits<double>::infinity();
        bool found_candidate = false;

        for (int i = 0; i <= search_end; ++i) {
          double heading = 0.0;
          if (!compute_path_segment_heading(*msg, i, heading)) continue;
          if (std::abs(normalize_angle(heading - pyaw)) > kInitReseedMaxHeadingErr) continue;

          const auto & p = msg->poses[static_cast<std::size_t>(i)].pose.position;
          const double dx = p.x - px;
          const double dy = p.y - py;
          const double d2 = dx * dx + dy * dy;

          if (d2 < best_d2) {
            best_d2 = d2;
            best_i = i;
            found_candidate = true;
          }
        }

        if (found_candidate && std::sqrt(best_d2) <= kInitReseedMaxDist) {
          reseed_idx = best_i;
        }
      }

      // 초기 tracking_yaw bootstrap은 reseed_idx 기준 path 방향으로 저장.
      double seg_heading = 0.0;
      if (N >= 2 && compute_path_segment_heading(*msg, reseed_idx, seg_heading)) {
        bootstrap_yaw_ = seg_heading;
        has_bootstrap_yaw_ = true;
        bootstrap_pose_count_ = 0;
      }

      if (control_debug_logs_) {
        RCLCPP_INFO(get_logger(),
          "[경로] 초기 reseed: idx=%d bootstrap_yaw=%.1f도",
          reseed_idx, bootstrap_yaw_ * 180.0 / M_PI);
      }
    } else if (latest_pose_.has_value()) {
      // size_changed/forced reseed: 현재 pose 기준 Euclidean 탐색.
      const double ex = latest_pose_->pose.position.x;
      const double ey = latest_pose_->pose.position.y;
      double best_d2 = std::numeric_limits<double>::infinity();
      int best_i = 0;
      for (int i = 0; i < N; ++i) {
        const double dx = msg->poses[i].pose.position.x - ex;
        const double dy = msg->poses[i].pose.position.y - ey;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          best_i = i;
        }
      }
      reseed_idx = best_i;
    }
  }
  force_reseed_next_path_ = false;
  prev_path_size_ = N;
  // same-size 교체(patch ↔ original 복귀)에서는 target tracking 상태를 보존해
  // lookahead target이 nearest로 접히거나 sign-flip guard가 풀리는 것을 막는다.
  // first_path / size_changed인 경우에만 기존처럼 초기화.
  if (do_full_search) {
    last_nearest_idx_ = reseed_idx;
    last_target_idx_  = reseed_idx;
  }

  if (control_debug_logs_) {
    const char * change_reason = first_path ? "첫수신" : (size_changed ? "크기변경" : "강제재시드");
    RCLCPP_INFO(get_logger(),
                "[경로] 경로 교체: reseed_idx=%d N=%d %s%s",
                reseed_idx, N,
                change_reason,
                forced_reseed ? " forced_reseed" : "");
  }

  if (do_full_search) {
    lane_steer_lp_ = 0.0;
    has_prev_target_base_ = false;
    prev_target_base_ = Point2D{0.0, 0.0};
    pending_target_flip_sign_ = 0;
    pending_target_flip_cycles_ = 0;
  }
}

void GlobalControlNode::on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg) return;
  latest_pose_ = *msg;
  if (has_bootstrap_yaw_ && ++bootstrap_pose_count_ >= bootstrap_yaw_min_poses_) {
    has_bootstrap_yaw_ = false;
  }
}

void GlobalControlNode::on_centerline(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!msg) return;
  if (!msg->header.frame_id.empty() && msg->header.frame_id != "base_link") {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[차선] 중심선 프레임 오류: '%s' (base_link 필요)",
      msg->header.frame_id.c_str());
    return;
  }

  const double target_x = (lane_target_x_ > 0.0)
    ? lane_target_x_
    : 0.5 * (lane_min_x_ + lane_max_x_);
  const double target_window = std::max(0.03, lane_target_window_);
  const double fit_window = std::max(0.12, 2.0 * target_window);
  const double sigma = std::max(0.03, 0.75 * fit_window);

  struct LanePoint
  {
    double x;
    double y;
  };
  std::vector<LanePoint> samples;
  samples.reserve(static_cast<std::size_t>(msg->width) * msg->height);

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
  const std::size_t total = static_cast<std::size_t>(msg->width) * msg->height;
  for (std::size_t i = 0; i < total; ++i, ++iter_x, ++iter_y) {
    const float x = *iter_x;
    const float y = *iter_y;
    if (!std::isfinite(x) || !std::isfinite(y)) {
      continue;
    }
    if (x < lane_min_x_) {
      continue;
    }
    if (lane_max_x_ > 0.0 && x > lane_max_x_) {
      continue;
    }
    if (std::abs(y) > lane_max_abs_y_) {
      continue;
    }

    samples.push_back(LanePoint{
      static_cast<double>(x),
      static_cast<double>(y)});
  }

  std::sort(
    samples.begin(), samples.end(),
    [](const LanePoint & a, const LanePoint & b) {
      if (a.x == b.x) {
        return a.y < b.y;
      }
      return a.x < b.x;
    });

  bool prev_valid = false;
  double prev_x = 0.0;
  double prev_y = 0.0;
  double prev_heading = 0.0;
  double prev_curve_steer = 0.0;
  bool prev_curve_valid = false;
  rclcpp::Time prev_stamp;
  {
    std::lock_guard<std::mutex> lock(lane_mtx_);
    prev_valid = has_lane_center_;
    prev_x = lane_center_x_;
    prev_y = lane_center_y_;
    prev_heading = lane_center_heading_;
    prev_curve_steer = lane_center_curve_steer_;
    prev_curve_valid = lane_center_curve_valid_;
    prev_stamp = lane_center_stamp_;
  }

  bool found = false;
  double best_x = 0.0;
  double best_y = 0.0;
  double best_heading = 0.0;
  double best_curve_steer = 0.0;
  bool best_curve_valid = false;
  int used_points = 0;

  if (!samples.empty()) {
    std::vector<LanePoint> local_samples;
    local_samples.reserve(samples.size());
    for (const auto & sample : samples) {
      if (std::abs(sample.x - target_x) <= fit_window) {
        local_samples.push_back(sample);
      }
    }
    if (static_cast<int>(local_samples.size()) < std::max(3, lane_min_points_)) {
      std::vector<LanePoint> sorted_by_dist = samples;
      std::sort(
        sorted_by_dist.begin(), sorted_by_dist.end(),
        [&](const LanePoint & a, const LanePoint & b) {
          return std::abs(a.x - target_x) < std::abs(b.x - target_x);
        });
      const std::size_t keep = std::min<std::size_t>(
        sorted_by_dist.size(),
        static_cast<std::size_t>(std::max(3, lane_min_points_ + 2)));
      local_samples.assign(
        sorted_by_dist.begin(),
        sorted_by_dist.begin() + static_cast<std::vector<LanePoint>::difference_type>(keep));
      std::sort(
        local_samples.begin(), local_samples.end(),
        [](const LanePoint & a, const LanePoint & b) {
          return a.x < b.x;
        });
    }

    auto solve_3x3 =
      [](double a[3][4], double out[3]) -> bool {
        for (int col = 0; col < 3; ++col) {
          int pivot = col;
          for (int row = col + 1; row < 3; ++row) {
            if (std::abs(a[row][col]) > std::abs(a[pivot][col])) {
              pivot = row;
            }
          }
          if (std::abs(a[pivot][col]) < 1e-9) {
            return false;
          }
          if (pivot != col) {
            for (int k = col; k < 4; ++k) {
              std::swap(a[col][k], a[pivot][k]);
            }
          }
          const double inv = 1.0 / a[col][col];
          for (int k = col; k < 4; ++k) {
            a[col][k] *= inv;
          }
          for (int row = 0; row < 3; ++row) {
            if (row == col) {
              continue;
            }
            const double factor = a[row][col];
            if (std::abs(factor) < 1e-12) {
              continue;
            }
            for (int k = col; k < 4; ++k) {
              a[row][k] -= factor * a[col][k];
            }
          }
        }
        out[0] = a[0][3];
        out[1] = a[1][3];
        out[2] = a[2][3];
        return true;
      };

    if (static_cast<int>(local_samples.size()) >= std::max(2, lane_min_points_)) {
      double s0 = 0.0;
      double sx = 0.0;
      double sx2 = 0.0;
      double sx3 = 0.0;
      double sx4 = 0.0;
      double sy = 0.0;
      double sxy = 0.0;
      double sx2y = 0.0;
      for (const auto & sample : local_samples) {
        const double dx = sample.x - target_x;
        const double w = std::exp(-0.5 * (dx * dx) / (sigma * sigma));
        const double x = sample.x;
        const double y = sample.y;
        s0 += w;
        sx += w * x;
        sx2 += w * x * x;
        sx3 += w * x * x * x;
        sx4 += w * x * x * x * x;
        sy += w * y;
        sxy += w * x * y;
        sx2y += w * x * x * y;
      }

      double quad_a = 0.0;
      double quad_b = 0.0;
      double quad_c = 0.0;
      bool quad_valid = false;
      if (static_cast<int>(local_samples.size()) >= std::max(3, lane_min_points_)) {
        double m[3][4] = {
          {sx4, sx3, sx2, sx2y},
          {sx3, sx2, sx, sxy},
          {sx2, sx, s0, sy},
        };
        double out[3] = {0.0, 0.0, 0.0};
        if (solve_3x3(m, out)) {
          quad_a = out[0];
          quad_b = out[1];
          quad_c = out[2];
          quad_valid = true;
        }
      }

      if (!quad_valid) {
        const double denom = s0 * sx2 - sx * sx;
        if (std::abs(denom) > 1e-9 && s0 > 1e-9) {
          quad_b = (s0 * sxy - sx * sy) / denom;
          quad_c = (sy - quad_b * sx) / s0;
          quad_a = 0.0;
          quad_valid = true;
        }
      }

      if (quad_valid) {
        double rss = 0.0;
        double wsum = 0.0;
        for (const auto & sample : local_samples) {
          const double dx = sample.x - target_x;
          const double w = std::exp(-0.5 * (dx * dx) / (sigma * sigma));
          const double fit_y = quad_a * sample.x * sample.x + quad_b * sample.x + quad_c;
          const double err = sample.y - fit_y;
          rss += w * err * err;
          wsum += w;
        }
        const double fit_rms = (wsum > 1e-9)
          ? std::sqrt(std::max(0.0, rss / wsum))
          : std::numeric_limits<double>::infinity();
        if (fit_rms <= lane_max_fit_rms_) {
          best_x = target_x;
          best_y = quad_a * target_x * target_x + quad_b * target_x + quad_c;
          const double slope = 2.0 * quad_a * target_x + quad_b;
          best_heading = std::atan(slope);
          const double curvature = (2.0 * quad_a) /
            std::pow(1.0 + slope * slope, 1.5);
          best_curve_steer = std::atan(car_L * curvature) * g_steergain * steer_sign_;
          best_curve_valid = std::isfinite(best_curve_steer);
          used_points = static_cast<int>(local_samples.size());
          found = true;
        }
      }
    }
  }

  if (found && prev_valid && prev_stamp.nanoseconds() > 0) {
    const double age = (rclcpp::Time(msg->header.stamp) - prev_stamp).seconds();
    if (std::isfinite(age) && age >= 0.0 && age <= std::max(0.05, 2.0 * lane_timeout_s_)) {
      const double dy = std::abs(best_y - prev_y);
      const double dheading = std::abs(normalize_angle(best_heading - prev_heading));
      const bool reject_jump =
        (dy > std::max(lane_blend_y_jump_, lane_reject_y_jump_)) ||
        (dheading > std::max(lane_blend_heading_jump_rad_, lane_reject_heading_jump_rad_));

      if (reject_jump) {
        found = false;
      } else if ((dy > lane_blend_y_jump_) || (dheading > lane_blend_heading_jump_rad_)) {
        const double alpha = std::clamp(lane_measurement_alpha_, 0.0, 1.0);
        best_x = (1.0 - alpha) * prev_x + alpha * best_x;
        best_y = (1.0 - alpha) * prev_y + alpha * best_y;
        best_heading = normalize_angle(
          prev_heading + alpha * normalize_angle(best_heading - prev_heading));
        if (prev_curve_valid && best_curve_valid) {
          best_curve_steer = (1.0 - alpha) * prev_curve_steer + alpha * best_curve_steer;
        } else if (prev_curve_valid) {
          best_curve_steer = prev_curve_steer;
          best_curve_valid = true;
        }
      }
    }
  }

  std::lock_guard<std::mutex> lock(lane_mtx_);
  if (found) {
    has_lane_center_ = true;
    lane_center_x_ = best_x;
    lane_center_y_ = best_y;
    lane_center_heading_ = best_heading;
    lane_center_curve_steer_ = best_curve_steer;
    lane_center_curve_valid_ = best_curve_valid;
    lane_center_points_ = used_points;
    lane_center_stamp_ = msg->header.stamp;
  } else {
    const double keep_age = (prev_stamp.nanoseconds() > 0)
      ? (rclcpp::Time(msg->header.stamp) - prev_stamp).seconds()
      : std::numeric_limits<double>::infinity();
    const bool keep_prev =
      prev_valid &&
      std::isfinite(keep_age) &&
      keep_age >= 0.0 &&
      keep_age <= lane_timeout_s_;

    if (!keep_prev) {
      has_lane_center_ = false;
      lane_center_heading_ = 0.0;
      lane_center_curve_steer_ = 0.0;
      lane_center_curve_valid_ = false;
      lane_center_points_ = 0;
    }
  }
}

void GlobalControlNode::on_longitudinal_cmd(
  const seame_msgs::msg::LongitudinalCommand::SharedPtr msg)
{
  if (!msg) return;
  latest_longitudinal_cmd_ = *msg;
  latest_longitudinal_cmd_stamp_ = this->now();
}

void GlobalControlNode::on_parking_longitudinal_cmd(
  const seame_msgs::msg::LongitudinalCommand::SharedPtr msg)
{
  // [SEAME_PATCH parking_cmd_split] parking 전용 cmd 캐시 업데이트.
  if (!msg) return;
  latest_parking_longitudinal_cmd_ = *msg;
  latest_parking_longitudinal_cmd_stamp_ = this->now();
}

void GlobalControlNode::on_external_pause(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg) return;
  external_pause_ = msg->data;
  if (!external_pause_) {
    pause_stop_sent_ = false;
  }
}

void GlobalControlNode::on_parking_mode_enter(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg || !msg->data) return;
  parking_mode_active_ = true;
  parking_maneuver_active_ = false;
  latest_longitudinal_cmd_.reset();          // stale perception STOP 제거
}

void GlobalControlNode::on_parking_mode_exit(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg || !msg->data) return;
  parking_mode_active_ = false;
  parking_maneuver_active_ = false;
  reverse_tracking_ = false;
  goal_reached_ = false;
  lane_steer_lp_ = 0.0;
  has_prev_target_base_ = false;
  pending_target_flip_sign_ = 0;
  pending_target_flip_cycles_ = 0;
  has_bootstrap_yaw_ = false;
  has_blended_yaw_ = false;
  force_reseed_next_path_ = true;
  latest_longitudinal_cmd_.reset();          // parking 중 쌓인 stale perception cmd 제거
  post_parking_exit_stamp_ = this->now();
}

void GlobalControlNode::on_parking_maneuver_active(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg) return;
  parking_maneuver_active_ = bool(msg->data);
}

double GlobalControlNode::yaw_from_quat(const geometry_msgs::msg::Quaternion & q)
{
  // yaw only
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

GlobalControlNode::Point2D GlobalControlNode::map_point_to_base(
  double map_x,
  double map_y,
  double map_yaw,
  const geometry_msgs::msg::Point & point) const
{
  const double cy = std::cos(map_yaw);
  const double sy = std::sin(map_yaw);
  const double dx = point.x - map_x;
  const double dy = point.y - map_y;
  const double xb = cy * dx + sy * dy;
  const double yb = -sy * dx + cy * dy;
  return Point2D{yb, xb};
}

bool GlobalControlNode::compute_candidate_heading_error(
  const nav_msgs::msg::Path & path_map,
  int idx,
  double vehicle_heading,
  const std::optional<double> & reference_heading,
  double & path_heading,
  double & vehicle_heading_error,
  double & reference_heading_error) const
{
  if (!compute_path_segment_heading(path_map, idx, path_heading)) {
    return false;
  }

  vehicle_heading_error = std::abs(normalize_angle(path_heading - vehicle_heading));
  if (reference_heading.has_value()) {
    reference_heading_error =
      std::abs(normalize_angle(path_heading - reference_heading.value()));
  } else {
    reference_heading_error = std::numeric_limits<double>::infinity();
  }
  return true;
}

bool GlobalControlNode::branch_hop_override_allowed(
  double vehicle_heading,
  const std::optional<double> & reference_heading,
  double candidate_heading) const
{
  if (!branch_hop_allow_on_large_heading_change_ || !reference_heading.has_value()) {
    return false;
  }

  const double motion_heading_delta =
    std::abs(normalize_angle(vehicle_heading - reference_heading.value()));
  if (motion_heading_delta <= heading_consistency_max_error_rad_) {
    return false;
  }

  const double candidate_heading_error =
    std::abs(normalize_angle(candidate_heading - vehicle_heading));
  return candidate_heading_error <= heading_consistency_max_error_rad_;
}

bool GlobalControlNode::build_target_from_index(
  const nav_msgs::msg::Path & path_map,
  double map_x,
  double map_y,
  double map_yaw,
  int nearest_idx,
  int target_idx,
  double min_forward,
  double min_actual_ld,
  TargetSelection & selection) const
{
  const int N = static_cast<int>(path_map.poses.size());
  if (N < 2) {
    return false;
  }

  const int clamped_nearest = std::clamp(nearest_idx, 0, N - 1);
  const int clamped_target = std::clamp(target_idx, 0, N - 1);
  const auto & tp = path_map.poses[static_cast<std::size_t>(clamped_target)].pose.position;
  const Point2D target_base = map_point_to_base(map_x, map_y, map_yaw, tp);
  if (target_base.y < std::max(0.03, min_forward)) {
    return false;
  }

  selection.nearest_idx = clamped_nearest;
  selection.target_idx = clamped_target;
  selection.target_map = tp;
  selection.target_base = target_base;
  selection.actual_ld = std::hypot(target_base.x, target_base.y);
  return selection.actual_ld >= std::max(1e-3, min_actual_ld);
}

bool GlobalControlNode::try_reuse_previous_target(
  const nav_msgs::msg::Path & path_map,
  double map_x,
  double map_y,
  double map_yaw,
  double min_forward,
  double min_actual_ld,
  TargetSelection & selection) const
{
  const int N = static_cast<int>(path_map.poses.size());
  if (N < 2) {
    return false;
  }

  const int nearest_idx = std::clamp(last_nearest_idx_, 0, N - 1);
  const int start_idx = std::clamp(last_target_idx_, 0, N - 1);
  const int end_idx = std::min(
    N - 1,
    start_idx + std::max(2, branch_hop_neighborhood_target_));

  for (int idx = start_idx; idx <= end_idx; ++idx) {
    TargetSelection candidate;
    if (!build_target_from_index(
          path_map, map_x, map_y, map_yaw, nearest_idx, idx,
          min_forward, min_actual_ld, candidate))
    {
      continue;
    }

    selection = candidate;
    double heading = 0.0;
    double heading_error = 0.0;
    double ref_error = 0.0;
    if (compute_candidate_heading_error(
          path_map, idx, map_yaw, std::nullopt, heading, heading_error, ref_error))
    {
      selection.target_heading = heading;
      selection.target_heading_error = heading_error;
    }
    return true;
  }

  return false;
}

void GlobalControlNode::compute_target_geometry_thresholds(
  double lookahead_dist,
  double min_lookahead_for_call,
  double & min_forward,
  double & min_actual_ld) const
{
  const double Ld_min = std::max(0.0, min_lookahead_for_call);
  const double Ld_max = std::max(Ld_min, max_lookahead_);
  const double Ld = std::clamp(lookahead_dist, Ld_min, Ld_max);
  const bool low_lookahead_call = Ld_min + 1e-6 < min_lookahead_;

  if (low_lookahead_call) {
    min_forward = 0.03;
    min_actual_ld = 1e-3;
    return;
  }

  min_forward = std::max(0.0, target_min_forward_distance_);
  min_actual_ld = std::max(0.0, target_min_actual_ld_ratio_) * Ld;
}

bool GlobalControlNode::find_nearest_index_windowed(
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
  bool & rejected_by_heading) const
{
  const int N = static_cast<int>(path_map.poses.size());
  if (N <= 0) {
    return false;
  }

  const int clamped_last = std::clamp(last_idx, 0, N - 1);
  int begin = std::max(0, clamped_last - back_window);
  int end = std::min(N - 1, clamped_last + forward_window);

  if (strict_path_order_) {
    const int max_adv =
      std::max(1, max_index_advance_per_cycle_ + std::max(0, extra_adv_limit));
    const int max_back = std::max(0, max_index_backtrack_per_cycle_);
    begin = std::max(begin, std::max(0, clamped_last - max_back));
    end = std::min(end, std::min(N - 1, clamped_last + max_adv));
  }

  if (begin > end) {
    return false;
  }

  bool found = false;
  double best_d2 = std::numeric_limits<double>::infinity();
  rejected_by_heading = false;

  for (int i = begin; i <= end; ++i) {
    const auto & p = path_map.poses[static_cast<std::size_t>(i)].pose.position;
    const double dx = p.x - map_x;
    const double dy = p.y - map_y;
    const double d2 = dx * dx + dy * dy;

    double candidate_heading = 0.0;
    double vehicle_heading_error = 0.0;
    double reference_heading_error = 0.0;
    const bool heading_valid = compute_candidate_heading_error(
      path_map,
      i,
      map_yaw,
      reference_heading,
      candidate_heading,
      vehicle_heading_error,
      reference_heading_error);

    if (enforce_heading_consistency && heading_consistency_enable_) {
      if (!heading_valid) {
        rejected_by_heading = true;
        continue;
      }

      const bool heading_ok =
        (vehicle_heading_error <= heading_consistency_max_error_rad_) ||
        (reference_heading.has_value() &&
         reference_heading_error <= heading_consistency_max_error_rad_);
      if (!heading_ok) {
        rejected_by_heading = true;
        continue;
      }
    }

    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = i;
      best_heading = candidate_heading;
      best_heading_error = heading_valid
        ? vehicle_heading_error
        : std::numeric_limits<double>::infinity();
      found = true;
    }
  }

  return found;
}

// pure pursuit 목표점 계산, nearest idx 앞으로 누적거리로 ld 찾기
bool GlobalControlNode::compute_lookahead_target_base_windowed(
  const nav_msgs::msg::Path & path_map,
  double map_x, double map_y, double map_yaw,
  double lookahead_dist,
  double min_lookahead_for_call,
  int extra_adv_limit,
  int extra_tgt_limit,
  TargetSelection & selection)
{
  selection = TargetSelection{};

  const int N = static_cast<int>(path_map.poses.size());
  if (N < 2) {
    return false;
  }

  const double Ld_min = std::max(0.0, min_lookahead_for_call);
  const double Ld_max = std::max(Ld_min, max_lookahead_);
  const double Ld = std::clamp(lookahead_dist, Ld_min, Ld_max);
  double min_target_forward = 0.03;
  double min_target_actual_ld = 1e-3;
  compute_target_geometry_thresholds(
    lookahead_dist, min_lookahead_for_call,
    min_target_forward, min_target_actual_ld);
  const int prev_nearest = std::clamp(last_nearest_idx_, 0, N - 1);
  const int prev_target = std::clamp(last_target_idx_, 0, N - 1);

  std::optional<double> reference_heading;
  double reference_heading_value = 0.0;
  if (compute_path_segment_heading(path_map, prev_target, reference_heading_value) ||
      compute_path_segment_heading(path_map, prev_nearest, reference_heading_value))
  {
    reference_heading = reference_heading_value;
  }

  constexpr int kBack = 15;
  constexpr int kFwd = 100;

  auto select_nearest = [&](int back_window,
                            int forward_window,
                            bool enforce_heading,
                            int & nearest_idx,
                            double & nearest_heading,
                            double & nearest_heading_error,
                            bool & rejected_by_heading) -> bool
  {
    return find_nearest_index_windowed(
      path_map,
      map_x,
      map_y,
      map_yaw,
      prev_nearest,
      back_window,
      forward_window,
      extra_adv_limit,
      reference_heading,
      enforce_heading,
      nearest_idx,
      nearest_heading,
      nearest_heading_error,
      rejected_by_heading);
  };

  int nearest_idx = prev_nearest;
  double nearest_heading = 0.0;
  double nearest_heading_error = 0.0;
  bool nearest_heading_rejected = false;
  bool nearest_found = false;
  bool nearest_heading_fallback_used = false;
  bool nearest_branch_fallback_used = false;

  const int nearest_primary_back =
    branch_hop_block_enable_
    ? std::min(kBack, std::max(0, branch_hop_neighborhood_nearest_))
    : kBack;
  const int nearest_primary_fwd =
    branch_hop_block_enable_
    ? std::min(kFwd, std::max(0, branch_hop_neighborhood_nearest_))
    : kFwd;

  nearest_found = select_nearest(
    nearest_primary_back,
    nearest_primary_fwd,
    true,
    nearest_idx,
    nearest_heading,
    nearest_heading_error,
    nearest_heading_rejected);

  if (!nearest_found) {
    bool fallback_rejected = false;
    int fallback_idx = prev_nearest;
    double fallback_heading = 0.0;
    double fallback_heading_error = 0.0;
    const bool found_wide = select_nearest(
      kBack,
      kFwd,
      true,
      fallback_idx,
      fallback_heading,
      fallback_heading_error,
      fallback_rejected);
    if (found_wide) {
      const bool index_jump_ok =
        std::abs(fallback_idx - prev_nearest) <= std::max(1, branch_hop_max_index_jump_);
      const bool allow_branch_override =
        branch_hop_override_allowed(map_yaw, reference_heading, fallback_heading);
      if (!branch_hop_block_enable_ || index_jump_ok || allow_branch_override) {
        nearest_found = true;
        nearest_idx = fallback_idx;
        nearest_heading = fallback_heading;
        nearest_heading_error = fallback_heading_error;
        nearest_branch_fallback_used = branch_hop_block_enable_ && !index_jump_ok;
      } else if (control_debug_logs_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 300,
          "target_sel branch_block nearest prev=%d cand=%d hdg_err=%.1fdeg",
          prev_nearest,
          fallback_idx,
          fallback_heading_error * 180.0 / M_PI);
      }
    }

    nearest_heading_rejected = nearest_heading_rejected || fallback_rejected;
  }

  if (!nearest_found && heading_consistency_enable_) {
    bool rejected = false;
    nearest_found = select_nearest(
      nearest_primary_back,
      nearest_primary_fwd,
      false,
      nearest_idx,
      nearest_heading,
      nearest_heading_error,
      rejected);
    nearest_heading_fallback_used = nearest_found;
  }

  if (!nearest_found) {
    double heading = 0.0;
    if (!compute_path_segment_heading(path_map, prev_nearest, heading)) {
      return false;
    }
    nearest_idx = prev_nearest;
    nearest_heading = heading;
    nearest_heading_error = std::abs(normalize_angle(heading - map_yaw));
  }

  if (nearest_heading_rejected && control_debug_logs_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 300,
      "target_sel heading_reject nearest idx=%d err=%.1fdeg fallback=%d",
      nearest_idx,
      nearest_heading_error * 180.0 / M_PI,
      nearest_heading_fallback_used ? 1 : 0);
  }

  int target_limit = N - 1;
  if (strict_path_order_) {
    const int max_adv_tgt =
      std::max(1, max_target_advance_per_cycle_ + std::max(0, extra_tgt_limit));
    const int max_back_tgt = std::max(0, max_target_backtrack_per_cycle_);
    const int min_target = std::max(nearest_idx, std::max(0, prev_target - max_back_tgt));
    const int max_target = std::min(N - 1, prev_target + max_adv_tgt);
    if (min_target > max_target) {
      return false;
    }
    target_limit = max_target;
  }

  int target_primary_limit = target_limit;
  if (branch_hop_block_enable_) {
    target_primary_limit = std::min(
      target_limit,
      std::max(nearest_idx, prev_target + std::max(0, branch_hop_neighborhood_target_)));
  }

  auto select_target = [&](int max_idx,
                           bool enforce_heading,
                           TargetSelection & out,
                           bool & rejected_by_heading) -> bool
  {
    rejected_by_heading = false;
    if (max_idx < nearest_idx) {
      return false;
    }

    double acc = 0.0;
    for (int i = nearest_idx; i < std::min(max_idx, N - 1); ++i) {
      const auto & a = path_map.poses[static_cast<std::size_t>(i)].pose.position;
      const auto & b = path_map.poses[static_cast<std::size_t>(i + 1)].pose.position;
      acc += std::hypot(b.x - a.x, b.y - a.y);
      if (acc + 1e-6 < Ld) {
        continue;
      }

      const int cand_idx = i + 1;
      double cand_heading = 0.0;
      double cand_heading_error = 0.0;
      double reference_heading_error = 0.0;
      const bool heading_valid = compute_candidate_heading_error(
        path_map,
        cand_idx,
        map_yaw,
        reference_heading,
        cand_heading,
        cand_heading_error,
        reference_heading_error);

      if (enforce_heading && heading_consistency_enable_) {
        if (!heading_valid) {
          rejected_by_heading = true;
          continue;
        }

        const bool heading_ok =
          (cand_heading_error <= heading_consistency_max_error_rad_) ||
          (reference_heading.has_value() &&
           reference_heading_error <= heading_consistency_max_error_rad_);
        if (!heading_ok) {
          rejected_by_heading = true;
          continue;
        }
      }

      TargetSelection candidate;
      if (!build_target_from_index(
            path_map, map_x, map_y, map_yaw, nearest_idx, cand_idx,
            min_target_forward, min_target_actual_ld, candidate))
      {
        continue;
      }

      candidate.nearest_heading = nearest_heading;
      candidate.nearest_heading_error = nearest_heading_error;
      if (heading_valid) {
        candidate.target_heading = cand_heading;
        candidate.target_heading_error = cand_heading_error;
      }
      out = candidate;
      return true;
    }

    if (max_idx >= (N - 1)) {
      const int cand_idx = N - 1;
      double cand_heading = 0.0;
      double cand_heading_error = 0.0;
      double reference_heading_error = 0.0;
      const bool heading_valid = compute_candidate_heading_error(
        path_map,
        cand_idx,
        map_yaw,
        reference_heading,
        cand_heading,
        cand_heading_error,
        reference_heading_error);

      if (enforce_heading && heading_consistency_enable_) {
        const bool heading_ok =
          heading_valid &&
          ((cand_heading_error <= heading_consistency_max_error_rad_) ||
           (reference_heading.has_value() &&
            reference_heading_error <= heading_consistency_max_error_rad_));
        if (!heading_ok) {
          rejected_by_heading = true;
          return false;
        }
      }

      TargetSelection candidate;
      if (!build_target_from_index(
            path_map, map_x, map_y, map_yaw, nearest_idx, cand_idx,
            min_target_forward, min_target_actual_ld, candidate))
      {
        return false;
      }

      candidate.nearest_heading = nearest_heading;
      candidate.nearest_heading_error = nearest_heading_error;
      if (heading_valid) {
        candidate.target_heading = cand_heading;
        candidate.target_heading_error = cand_heading_error;
      }
      out = candidate;
      return true;
    }

    return false;
  };

  bool target_heading_rejected = false;
  bool target_found = select_target(target_primary_limit, true, selection, target_heading_rejected);

  if (!target_found) {
    TargetSelection fallback_selection;
    bool fallback_rejected = false;
    const bool found_wide = select_target(target_limit, true, fallback_selection, fallback_rejected);
    if (found_wide) {
      const bool index_jump_ok =
        std::abs(fallback_selection.target_idx - prev_target) <=
        std::max(1, branch_hop_max_index_jump_);
      const bool allow_branch_override = branch_hop_override_allowed(
        map_yaw, reference_heading, fallback_selection.target_heading);
      if (!branch_hop_block_enable_ || index_jump_ok || allow_branch_override) {
        selection = fallback_selection;
        selection.used_branch_hop_fallback =
          branch_hop_block_enable_ &&
          (fallback_selection.target_idx > target_primary_limit);
        target_found = true;
      } else if (control_debug_logs_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 300,
          "target_sel branch_block target prev=%d cand=%d lat=%.3f hdg_err=%.1fdeg",
          prev_target,
          fallback_selection.target_idx,
          fallback_selection.target_base.x,
          fallback_selection.target_heading_error * 180.0 / M_PI);
      }
    }
    target_heading_rejected = target_heading_rejected || fallback_rejected;
  }

  if (!target_found && heading_consistency_enable_) {
    target_found = select_target(target_primary_limit, false, selection, target_heading_rejected);
    selection.used_target_heading_fallback = target_found;
  }

  if (!target_found) {
    return false;
  }

  selection.used_nearest_heading_fallback = nearest_heading_fallback_used;
  selection.used_branch_hop_fallback =
    selection.used_branch_hop_fallback || nearest_branch_fallback_used;

  if (target_heading_rejected && control_debug_logs_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 300,
      "target_sel heading_reject target idx=%d lat=%.3f err=%.1fdeg fallback=%d",
      selection.target_idx,
      selection.target_base.x,
      selection.target_heading_error * 180.0 / M_PI,
      selection.used_target_heading_fallback ? 1 : 0);
  }

  return true;
}

bool GlobalControlNode::compute_lookahead_target_base(
  const nav_msgs::msg::Path & path_map,
  double map_x, double map_y, double map_yaw,
  double lookahead_dist,
  double min_lookahead_for_call,
  Point2D & target_base,
  geometry_msgs::msg::Point & target_map_out,
  double & actual_ld) const
{
  if (path_map.poses.size() < 2) return false;

  // clamp Ld. Parking reverse maneuvers may intentionally use a shorter lookahead
  // than the global minimum used for normal driving.
  const double Ld_min = std::max(0.0, min_lookahead_for_call);
  const double Ld_max = std::max(Ld_min, max_lookahead_);
  const double Ld = std::clamp(lookahead_dist, Ld_min, Ld_max);

  // map->base rotation: R(-yaw) and translation -p
  const double cy = std::cos(map_yaw);
  const double sy = std::sin(map_yaw);

  auto map_to_base = [&](double px, double py) -> Point2D {
    // delta in map
    const double dx = px - map_x;
    const double dy = py - map_y;
    // rotate by -yaw (base frame)
    const double xb =  cy * dx + sy * dy;   // forward (x_base)
    const double yb = -sy * dx + cy * dy;   // left (y_base)
    // 우리 ControlNode의 Point2D는 x=lateral, y=forward 를 쓰고 있었음
    // lateral = yb, forward = xb
    return Point2D{ yb, xb };
  };

  // 후보 찾기: 전방(forward>0) 이면서 거리>=Ld인 점 중 가장 가까운 것
  bool found = false;
  double best_dist = 1e18;

  for (const auto & ps : path_map.poses)
  {
    const double px = ps.pose.position.x;
    const double py = ps.pose.position.y;

    Point2D pb = map_to_base(px, py);
    if (pb.y <= 0.03) continue; // forward too small -> skip (behind/near)

    const double d = std::hypot(pb.x, pb.y);
    if (d < Ld) continue;

    if (!found || d < best_dist)
    {
      found = true;
      best_dist = d;
      target_base = pb;
      target_map_out.x = px;
      target_map_out.y = py;
      target_map_out.z = ps.pose.position.z;
    }
  }

  // fallback: 전방 점이 없으면 마지막 점 사용
  if (!found)
  {
    const auto & last = path_map.poses.back().pose.position;
    Point2D pb = map_to_base(last.x, last.y);
    const double d = std::hypot(pb.x, pb.y);
    if (d < 1e-3) return false;

    target_base = pb;
    target_map_out = last;
    actual_ld = d;
    return true;
  }

  actual_ld = best_dist;
  return true;
}

bool GlobalControlNode::compute_path_segment_heading(
  const nav_msgs::msg::Path & path_map,
  int anchor_idx,
  double & heading) const
{
  const int N = static_cast<int>(path_map.poses.size());
  if (N < 2) return false;

  const int idx = std::clamp(anchor_idx, 0, N - 1);

  for (int i = idx; i < N - 1; ++i) {
    const auto & a = path_map.poses[static_cast<std::size_t>(i)].pose.position;
    const auto & b = path_map.poses[static_cast<std::size_t>(i + 1)].pose.position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    if (std::hypot(dx, dy) > 1e-4) {
      heading = std::atan2(dy, dx);
      return true;
    }
  }

  for (int i = idx - 1; i >= 0; --i) {
    const auto & a = path_map.poses[static_cast<std::size_t>(i)].pose.position;
    const auto & b = path_map.poses[static_cast<std::size_t>(i + 1)].pose.position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    if (std::hypot(dx, dy) > 1e-4) {
      heading = std::atan2(dy, dx);
      return true;
    }
  }

  return false;
}

// [RAPP P1-2] 경로 Menger 곡률 계산
// anchor_idx 기준으로 앞뒤에서 min_sep 이상 떨어진 두 점을 골라 곡률 κ [1/m] 반환.
// 직선 구간 또는 점 부족 시 0.0 반환.
double GlobalControlNode::compute_path_curvature(
  const nav_msgs::msg::Path & path,
  int anchor_idx) const
{
  const int n = static_cast<int>(path.poses.size());
  if (n < 3) return 0.0;
  if (anchor_idx < 0 || anchor_idx >= n) return 0.0;

  constexpr double min_sep = 0.05; // [m] 수치 안정성을 위한 최소 점 간격

  const auto & pa = path.poses[static_cast<std::size_t>(anchor_idx)].pose.position;

  // anchor 기준 후방에서 min_sep 이상 떨어진 점 탐색
  int b_idx = anchor_idx - 1;
  while (b_idx >= 0) {
    const auto & pb = path.poses[static_cast<std::size_t>(b_idx)].pose.position;
    if (std::hypot(pb.x - pa.x, pb.y - pa.y) >= min_sep) break;
    --b_idx;
  }
  if (b_idx < 0) return 0.0;

  // anchor 기준 전방에서 min_sep 이상 떨어진 점 탐색
  int c_idx = anchor_idx + 1;
  while (c_idx < n) {
    const auto & pc = path.poses[static_cast<std::size_t>(c_idx)].pose.position;
    if (std::hypot(pc.x - pa.x, pc.y - pa.y) >= min_sep) break;
    ++c_idx;
  }
  if (c_idx >= n) return 0.0;

  const auto & pB = path.poses[static_cast<std::size_t>(b_idx)].pose.position; // 후방점
  // pa == anchor
  const auto & pC = path.poses[static_cast<std::size_t>(c_idx)].pose.position; // 전방점

  // Menger curvature: κ = 2|cross(b-a, c-a)| / (|b-a| * |c-a| * |b-c|)
  const double bax = pB.x - pa.x, bay = pB.y - pa.y; // b - a
  const double cax = pC.x - pa.x, cay = pC.y - pa.y; // c - a

  const double cross = std::abs(bax * cay - bay * cax);
  const double ab = std::hypot(bax, bay);
  const double ac = std::hypot(cax, cay);
  const double bc = std::hypot(pB.x - pC.x, pB.y - pC.y);

  const double denom = ab * ac * bc;
  if (denom < 1e-9) return 0.0;

  return 2.0 * cross / denom;
}

void GlobalControlNode::publish_target_marker_map(const geometry_msgs::msg::Point & p_map, const std::string & frame_id)
{
  if (!target_marker_pub_) return;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = frame_id; // map
  m.header.stamp = this->now();
  m.ns = "global_lookahead_target";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::SPHERE;
  m.action = visualization_msgs::msg::Marker::ADD;

  m.pose.position = p_map;
  m.pose.position.z = 0.05;
  m.pose.orientation.w = 1.0;

  m.scale.x = 0.07;
  m.scale.y = 0.07;
  m.scale.z = 0.07;

  m.color.a = 1.0;
  m.color.r = 0.0;
  m.color.g = 1.0;  // green
  m.color.b = 0.0;

  target_marker_pub_->publish(m);
}

void GlobalControlNode::publish_robot_pose_marker_map(
  double x, double y, double yaw, const std::string & frame_id)
{
  if (!pose_marker_pub_) return;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = frame_id;
  m.header.stamp = this->now();
  m.ns = "global_robot_pose";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::ARROW;
  m.action = visualization_msgs::msg::Marker::ADD;

  m.pose.position.x = x;
  m.pose.position.y = y;
  m.pose.position.z = 0.05;
  m.pose.orientation.x = 0.0;
  m.pose.orientation.y = 0.0;
  m.pose.orientation.z = std::sin(yaw * 0.5);
  m.pose.orientation.w = std::cos(yaw * 0.5);

  m.scale.x = 0.35;  // arrow length
  m.scale.y = 0.05;  // arrow width
  m.scale.z = 0.05;  // arrow height

  m.color.a = 1.0;
  m.color.r = 0.0;
  m.color.g = 0.6;
  m.color.b = 1.0;  // cyan-ish

  pose_marker_pub_->publish(m);
}

void GlobalControlNode::on_timer()
{
  if (external_pause_) {
    if (!pause_stop_sent_) {
      ackermann_msgs::msg::AckermannDriveStamped cmd;
      cmd.header.stamp = this->now();
      cmd.drive.speed = 0.0;
      cmd.drive.steering_angle = 0.0;
      cmd_pub_->publish(cmd);
      pause_stop_sent_ = true;
    }
    return;
  }
  pause_stop_sent_ = false;

  if (!latest_path_.has_value() || !latest_pose_.has_value()) return;

  const auto now = this->now();
  double dt = 1.0 / std::max(1.0, control_rate_hz_);
  if (last_ctrl_stamp_.nanoseconds() > 0) {
    const double mdt = (now - last_ctrl_stamp_).seconds();
    if (mdt > 1e-4 && std::isfinite(mdt)) dt = std::clamp(mdt, 1.0/200.0, 0.1);
  }
  last_ctrl_stamp_ = now;

  const auto & path = latest_path_.value();
  const auto & pose = latest_pose_.value();
  if (!pose.header.frame_id.empty() && !path.header.frame_id.empty() &&
      pose.header.frame_id != path.header.frame_id) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[제어] 프레임 불일치로 제어 중단: pose='%s' path='%s'",
      pose.header.frame_id.c_str(),
      path.header.frame_id.c_str());
    return;
  }

  const auto publish_safe_stop =
    [&]() {
      ackermann_msgs::msg::AckermannDriveStamped cmd;
      cmd.header.stamp = now;
      cmd.drive.speed = 0.0;
      cmd.drive.steering_angle = 0.0;
      cmd_pub_->publish(cmd);
      prev_speed_cmd_ = 0.0;
      prev_steer_cmd_ = 0.0;
      lane_steer_lp_ = 0.0;
    };

  if (pose.header.stamp.sec == 0 && pose.header.stamp.nanosec == 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[제어] 정지: pose 타임스탬프 이상");
    publish_safe_stop();
    return;
  }

  const double raw_pose_age = (now - rclcpp::Time(pose.header.stamp)).seconds();
  if (!std::isfinite(raw_pose_age)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[제어] 정지: pose 나이 계산 불가");
    publish_safe_stop();
    return;
  }

  const double pose_age = std::max(0.0, raw_pose_age);
  if (pose_age > pose_stop_threshold_s_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "[제어] 정지: pose 수신 지연 %.3f초 (한계 %.3f초)",
      pose_age,
      pose_stop_threshold_s_);
    publish_safe_stop();
    return;
  }

  const bool pose_aging = pose_age > pose_aging_threshold_s_;
  const bool pose_stale = pose_age > pose_stale_threshold_s_;
  int extra_adv_limit = 0;
  int extra_tgt_limit = 0;
  if (pose_age_relax_index_limit_enable_ && pose_aging) {
    const double excess = pose_age - pose_aging_threshold_s_;
    const int extra = static_cast<int>(std::lround(
      excess * std::max(0.0, pose_age_relax_gain_) * std::max(1.0, control_rate_hz_)));
    extra_adv_limit = std::clamp(extra, 0, std::max(0, pose_age_relax_extra_adv_max_));
    extra_tgt_limit = std::clamp(extra * 2, 0, std::max(0, pose_age_relax_extra_tgt_max_));
  }

  // pose is already in map frame (/global_pose)
  const double pose_x = pose.pose.position.x;
  const double pose_y = pose.pose.position.y;
  const double pose_yaw = yaw_from_quat(pose.pose.orientation);

  // Complementary yaw: odom yaw rate(frame 독립) 단기 적분 + PF yaw 장기 보정
  // blended(t) = odom_integrated(t) + β*(pose_yaw - odom_integrated(t))
  // β=0 → odom yaw rate 100%, β=1 → PF yaw 100%
  double blended_yaw = pose_yaw;
  if (has_odom_yaw_ && has_blended_yaw_ && yaw_complementary_beta_ < 1.0 - 1e-6) {
    const double odom_integrated = normalize_angle(blended_yaw_ + odom_wyaw_ * dt);
    const double diff = normalize_angle(pose_yaw - odom_integrated);
    blended_yaw = normalize_angle(odom_integrated + yaw_complementary_beta_ * diff);
  }
  // path[reseed_idx]→path[reseed_idx+1] 방향 bootstrap: PF yaw 수렴 전 초기 몇 프레임 동안 path 방향을 사용.
  if (has_bootstrap_yaw_) {
    const double bootstrap_err = std::abs(normalize_angle(bootstrap_yaw_ - pose_yaw));
    constexpr double kBootstrapMaxErr = 60.0 * M_PI / 180.0;
    if (bootstrap_err <= kBootstrapMaxErr) {
      blended_yaw = bootstrap_yaw_;
    } else {
      has_bootstrap_yaw_ = false;
      if (control_debug_logs_) {
        RCLCPP_INFO(get_logger(),
          "[제어] bootstrap yaw 해제: 오차 %.1f도 > 허용 %.1f도 (pose_yaw 사용)",
          bootstrap_err * 180.0 / M_PI, kBootstrapMaxErr * 180.0 / M_PI);
      }
    }
  }
  blended_yaw_ = blended_yaw;
  has_blended_yaw_ = true;

  // [REVERSE PATCH] speed command를 pose_yaw 직후에 먼저 읽어서 reverse 여부를 결정한다.
  // 기존에는 이 블록이 line ~1842 (steering 계산 이후)에 있었으나,
  // reverse_tracking 판단이 lookahead 계산보다 앞서야 하므로 여기로 이동.
  double requested_speed = parking_mode_active_ ? 0.0 : base_speed_;
  double longitudinal_target_speed = std::numeric_limits<double>::quiet_NaN();
  auto is_cmd_fresh = [&](const std::optional<rclcpp::Time> & stamp_opt) -> bool {
    if (!stamp_opt.has_value()) return false;
    const double age = (now - stamp_opt.value()).seconds();
    return (longitudinal_cmd_timeout_s_ <= 0.0 || (age >= 0.0 && age <= longitudinal_cmd_timeout_s_));
  };
  const seame_msgs::msg::LongitudinalCommand * selected_long_cmd = nullptr;

  const bool perc_available = latest_longitudinal_cmd_.has_value();
  const bool park_fresh = latest_parking_longitudinal_cmd_.has_value() &&
                          is_cmd_fresh(latest_parking_longitudinal_cmd_stamp_);

  // 1) maneuver 진행 중: parking 명령이 최우선. 안전 STOP 차단.
  //    단, parking cmd 가 fresh 할 때만 maneuver 를 유지한다.
  if (parking_mode_active_ && parking_maneuver_active_ && park_fresh) {
    selected_long_cmd = &latest_parking_longitudinal_cmd_.value();
  }
  // 2) 안전 STOP: perception STOP 은 어디서든 즉시 반영 (timeout 없음, Hz 문제 방지).
  //    parking mode enter/exit 시 latest_longitudinal_cmd_ 를 reset 하여 stale STOP 방지.
  else if (perc_available &&
           latest_longitudinal_cmd_->command ==
               seame_msgs::msg::LongitudinalCommand::COMMAND_STOP)
  {
    selected_long_cmd = &latest_longitudinal_cmd_.value();
  }
  // 3) parking 모드 cruise: checkpoint 주행 등.
  else if (parking_mode_active_ && park_fresh) {
    selected_long_cmd = &latest_parking_longitudinal_cmd_.value();
  }
  // 4) 일반 주행. parking 모드일 때는 perception cruise 끼어들지 못함.
  else if (!parking_mode_active_ && perc_available) {
    selected_long_cmd = &latest_longitudinal_cmd_.value();
  }
  // 그 외: selected_long_cmd = nullptr → 초기 디폴트 적용 (parking_mode 면 0)
  // 특히 parking maneuver 중 park_cmd stale 이면 perception cruise 로 대체하지 않고 안전 정지.
  bool parking_reason_override = false;
  if (selected_long_cmd) {
    const auto & long_cmd = *selected_long_cmd;
    if (long_cmd.command == seame_msgs::msg::LongitudinalCommand::COMMAND_STOP) {
      requested_speed = 0.0;
    } else if (long_cmd.command == seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE) {
      const double target = static_cast<double>(long_cmd.target_speed);
      if (std::isfinite(target)) {
        longitudinal_target_speed = target;
        requested_speed = target;
      }
    }
    parking_reason_override =
      (long_cmd.reason == seame_msgs::msg::LongitudinalCommand::REASON_PARKING);
  }
	  const bool use_longitudinal_cmd = (selected_long_cmd != nullptr);  // [RAPP] main 추가
	  const bool parking_maneuver_speed_override =
	    parking_mode_active_ && parking_maneuver_active_ && parking_reason_override;

	  bool post_parking_exit_transition = false;
	  double post_parking_exit_t = 1.0;
	  if (post_parking_exit_transition_enable_ &&
	      post_parking_exit_stamp_.has_value() &&
	      !parking_mode_active_)
	  {
	    const double transition_s = std::max(1e-3, post_parking_exit_transition_s_);
	    const double age = (now - post_parking_exit_stamp_.value()).seconds();
	    if (age >= 0.0 && age < transition_s) {
	      post_parking_exit_transition = true;
	      post_parking_exit_t = std::clamp(age / transition_s, 0.0, 1.0);
	    } else if (age >= transition_s) {
	      post_parking_exit_stamp_.reset();
	    }
	  }
	  if (post_parking_exit_transition && requested_speed > post_parking_exit_start_speed_) {
	    requested_speed = post_parking_exit_start_speed_ +
	      post_parking_exit_t * (requested_speed - post_parking_exit_start_speed_);
	  }

	  constexpr double kReverseEps = 0.01;
  reverse_tracking_ = parking_mode_active_ &&
                      parking_reverse_enable_ &&
                      (requested_speed < -kReverseEps);

  const double tracking_yaw = reverse_tracking_
    ? normalize_angle(blended_yaw + M_PI)
    : blended_yaw;
  const bool parking_reverse_maneuver =
    reverse_tracking_ && parking_mode_active_ && parking_maneuver_active_;
  const bool parking_forward_maneuver =
    !reverse_tracking_ && parking_mode_active_ && parking_maneuver_active_ && parking_reason_override;
  const double tracking_offset = reverse_tracking_
    ? reverse_control_point_x_offset_
    : control_point_x_offset_;
  const double ctrl_x = pose_x + std::cos(pose_yaw) * tracking_offset;
  const double ctrl_y = pose_y + std::sin(pose_yaw) * tracking_offset;

  // [path-parking] lane 이탈량 → 속도 감속에 사용
  bool lane_state_valid = false;
  double lane_state_y = 0.0;
  double lane_state_heading = 0.0;
  int lane_state_points = 0;
  rclcpp::Time lane_state_stamp;
  if (lane_enable_) {
    std::lock_guard<std::mutex> lock(lane_mtx_);
    lane_state_valid = has_lane_center_;
    lane_state_y = lane_center_y_;
    lane_state_heading = lane_center_heading_;
    lane_state_points = lane_center_points_;
    lane_state_stamp = lane_center_stamp_;
  }

  double lane_error_mag = 0.0;
  if (lane_state_valid && lane_state_stamp.nanoseconds() > 0) {
    const double lane_age = (now - lane_state_stamp).seconds();
    const bool lane_fresh =
      std::isfinite(lane_age) && lane_age >= 0.0 && lane_age <= lane_timeout_s_;
    const bool lane_support = lane_state_points >= std::max(6, lane_min_points_ + 2);
    const bool lane_heading_ok =
      std::abs(lane_state_heading) <= (25.0 * M_PI / 180.0);
    if (lane_fresh && lane_support && lane_heading_ok) {
      lane_error_mag = std::abs(lane_state_y + lane_y_bias_);
    }
  }

  const bool parking_maneuver_goal_stop =
    parking_mode_active_ && parking_maneuver_active_ && parking_reason_override;
  const bool regular_goal_stop_enabled = stop_at_goal_ && !parking_maneuver_goal_stop;

  // stop if near goal (last path point)
  if ((regular_goal_stop_enabled || parking_maneuver_goal_stop) && !path.poses.empty())
  {
    bool allow_goal_stop = true;
    if (strict_path_order_ && path.poses.size() > 1) {
      const int N = static_cast<int>(path.poses.size());
      const int idx = std::clamp(last_target_idx_, 0, N - 1);
      const int remain = (N - 1) - idx;
      allow_goal_stop = (remain <= std::max(0, goal_stop_index_window_));
    }

	    const auto & goal = path.poses.back().pose.position;
	    const double dist_to_goal = std::hypot(pose_x - goal.x, pose_y - goal.y);
	    const double active_goal_stop_dist = parking_maneuver_goal_stop
	      ? std::max(0.0, parking_goal_stop_dist_)
	      : std::max(0.0, goal_stop_dist_);
	    bool passed_goal = false;
	    if (parking_maneuver_goal_stop && path.poses.size() >= 2) {
	      const auto & prev_goal = path.poses[path.poses.size() - 2].pose.position;
	      const double seg_x = goal.x - prev_goal.x;
	      const double seg_y = goal.y - prev_goal.y;
	      const double seg_len = std::hypot(seg_x, seg_y);
	      if (seg_len > 1e-6) {
	        const double rel_x = pose_x - goal.x;
	        const double rel_y = pose_y - goal.y;
	        const double along = (rel_x * seg_x + rel_y * seg_y) / seg_len;
	        const double lateral = std::abs(rel_x * seg_y - rel_y * seg_x) / seg_len;
	        const double lateral_tol = std::max(0.12, 2.0 * active_goal_stop_dist);
	        passed_goal = (along >= 0.0 && lateral <= lateral_tol);
	      }
	    }
	    if ((allow_goal_stop && dist_to_goal <= active_goal_stop_dist) || passed_goal)
	    {
	      goal_reached_ = true;
	    }

    if (goal_reached_)
    {
      ackermann_msgs::msg::AckermannDriveStamped cmd;
      cmd.header.stamp = now;
      cmd.drive.speed = 0.0;
      cmd.drive.steering_angle = 0.0;
      cmd_pub_->publish(cmd);

      const std::string frame_id = !pose.header.frame_id.empty()
        ? pose.header.frame_id
        : (path.header.frame_id.empty() ? "map" : path.header.frame_id);
      geometry_msgs::msg::Point goal_pt;
      goal_pt.x = goal.x;
      goal_pt.y = goal.y;
      goal_pt.z = goal.z;
      if (publish_markers_) {
        publish_target_marker_map(goal_pt, frame_id);
        publish_robot_pose_marker_map(pose_x, pose_y, pose_yaw, frame_id);
      }
      return;
    }
  }

  // Lookahead distance: 주차/후진 기동은 고정값, 일반 주행은 속도 비례 적응형
  double Ld_cmd;
  if (reverse_tracking_) {
    Ld_cmd = parking_reverse_maneuver
      ? parking_maneuver_reverse_lookahead_distance_
      : reverse_lookahead_distance_;
  } else if (parking_forward_maneuver) {
    Ld_cmd = parking_maneuver_forward_lookahead_distance_;
	  } else {
	    // [RAPP] Speed-proportional adaptive lookahead
	    const double speed_range = max_speed_ - min_speed_;
	    const double speed_ratio = (speed_range > 1e-3)
	      ? std::clamp((prev_speed_cmd_ - min_speed_) / speed_range, 0.0, 1.0)
	      : 0.0;
	    Ld_cmd = min_lookahead_ + speed_ratio * (max_lookahead_ - min_lookahead_);
	  }
	  if (post_parking_exit_transition && !reverse_tracking_ && !parking_forward_maneuver) {
	    const double start_ld = std::max(0.0, post_parking_exit_start_lookahead_);
	    Ld_cmd = start_ld + post_parking_exit_t * (Ld_cmd - start_ld);
	  }

	  const bool parking_path_maneuver = parking_reverse_maneuver || parking_forward_maneuver;
	  const bool low_lookahead_allowed =
	    parking_path_maneuver || (post_parking_exit_transition && !reverse_tracking_);
	  const double active_min_lookahead = low_lookahead_allowed
	    ? std::min(std::max(0.0, Ld_cmd), min_lookahead_)
	    : min_lookahead_;
  double min_target_forward = 0.03;
  double min_target_actual_ld = 1e-3;
  compute_target_geometry_thresholds(
    Ld_cmd, active_min_lookahead,
    min_target_forward, min_target_actual_ld);

  TargetSelection selection;
  if (!compute_lookahead_target_base_windowed(
        path, ctrl_x, ctrl_y, tracking_yaw, Ld_cmd, active_min_lookahead,
        extra_adv_limit, extra_tgt_limit,
        selection))
  {
    if (!try_reuse_previous_target(
          path, ctrl_x, ctrl_y, tracking_yaw,
          min_target_forward, min_target_actual_ld, selection))
    {
      if (strict_path_order_) {
        return;
      }

      Point2D fallback_target_base{};
      geometry_msgs::msg::Point fallback_target_map{};
      double fallback_actual_ld = 0.0;
      if (!compute_lookahead_target_base(
            path,
            ctrl_x,
            ctrl_y,
            tracking_yaw,
            Ld_cmd,
            active_min_lookahead,
            fallback_target_base,
            fallback_target_map,
            fallback_actual_ld))
      {
        return;
      }

      selection.target_base = fallback_target_base;
      selection.target_map = fallback_target_map;
      selection.actual_ld = fallback_actual_ld;
      selection.nearest_idx = std::clamp(last_nearest_idx_, 0, static_cast<int>(path.poses.size()) - 1);
      selection.target_idx = std::clamp(last_target_idx_, 0, static_cast<int>(path.poses.size()) - 1);
    }
  }

  bool suppressed_sign_flip = false;
  const bool sign_flip_guard_enable = parking_path_maneuver
    ? parking_target_sign_flip_suppression_enable_
    : target_sign_flip_suppression_enable_;
  const double sign_flip_min_abs_lat = parking_path_maneuver
    ? parking_target_sign_flip_min_abs_lat_
    : target_sign_flip_min_abs_lat_;
  const double sign_flip_lateral_jump_thresh = parking_path_maneuver
    ? parking_target_sign_flip_lateral_jump_thresh_
    : target_sign_flip_lateral_jump_thresh_;
  const double sign_flip_max_heading_error_rad = parking_path_maneuver
    ? parking_target_sign_flip_max_heading_error_rad_
    : target_sign_flip_max_heading_error_rad_;
  const int sign_flip_required_cycles = parking_path_maneuver
    ? parking_target_sign_flip_required_cycles_
    : target_sign_flip_required_cycles_;
  if (sign_flip_guard_enable && has_prev_target_base_) {
    const int prev_sign = sign_with_deadband(prev_target_base_.x, 0.5 * sign_flip_min_abs_lat);
    const int next_sign = sign_with_deadband(selection.target_base.x, 0.5 * sign_flip_min_abs_lat);
    const bool large_prev = std::abs(prev_target_base_.x) >= sign_flip_min_abs_lat;
    const bool large_next = std::abs(selection.target_base.x) >= sign_flip_min_abs_lat;
    const double lateral_jump = std::abs(selection.target_base.x - prev_target_base_.x);
    const bool abrupt_sign_flip =
      (prev_sign != 0) &&
      (next_sign != 0) &&
      (prev_sign != next_sign) &&
      large_prev &&
      large_next &&
      (lateral_jump >= sign_flip_lateral_jump_thresh);

    if (abrupt_sign_flip) {
      const bool heading_strong =
        !selection.used_target_heading_fallback &&
        selection.target_heading_error <= sign_flip_max_heading_error_rad;
      const bool branch_stable =
        !selection.used_branch_hop_fallback &&
        (std::abs(selection.target_idx - last_target_idx_) <=
         std::max(1, branch_hop_max_index_jump_));
      if (!(heading_strong && branch_stable)) {
        const double candidate_lat = selection.target_base.x;
        const double candidate_heading_error_deg =
          selection.target_heading_error * 180.0 / M_PI;
        if (pending_target_flip_sign_ == next_sign) {
          pending_target_flip_cycles_++;
        } else {
          pending_target_flip_sign_ = next_sign;
          pending_target_flip_cycles_ = 1;
        }

        if (pending_target_flip_cycles_ < std::max(1, sign_flip_required_cycles)) {
          TargetSelection held_selection;
          if (try_reuse_previous_target(
                path, ctrl_x, ctrl_y, tracking_yaw,
                min_target_forward, min_target_actual_ld, held_selection))
          {
            held_selection.used_branch_hop_fallback = selection.used_branch_hop_fallback;
            held_selection.used_nearest_heading_fallback = selection.used_nearest_heading_fallback;
            held_selection.used_target_heading_fallback = selection.used_target_heading_fallback;
            selection = held_selection;
            suppressed_sign_flip = true;
            if (control_debug_logs_) {
              RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 200,
                "target_guard sign_flip hold%s prev_lat=%.3f cand_lat=%.3f jump=%.3f hdg_err=%.1fdeg cyc=%d/%d",
                parking_path_maneuver ? " parking" : "",
                prev_target_base_.x,
                candidate_lat,
                lateral_jump,
                candidate_heading_error_deg,
                pending_target_flip_cycles_,
                std::max(1, sign_flip_required_cycles));
            }
          }
        } else {
          pending_target_flip_sign_ = 0;
          pending_target_flip_cycles_ = 0;
        }
      } else {
        pending_target_flip_sign_ = 0;
        pending_target_flip_cycles_ = 0;
      }
    } else {
      pending_target_flip_sign_ = 0;
      pending_target_flip_cycles_ = 0;
    }
  }

  if (!suppressed_sign_flip) {
    last_nearest_idx_ = std::clamp(selection.nearest_idx, 0, static_cast<int>(path.poses.size()) - 1);
    last_target_idx_ = std::clamp(selection.target_idx, 0, static_cast<int>(path.poses.size()) - 1);
  }
  has_prev_target_base_ = true;
  prev_target_base_ = selection.target_base;

  const Point2D & target_base = selection.target_base;
  const geometry_msgs::msg::Point & target_map = selection.target_map;
  const double actual_ld = selection.actual_ld;

  // marker in map frame
  const std::string frame_id = !pose.header.frame_id.empty()
    ? pose.header.frame_id
    : (path.header.frame_id.empty() ? "map" : path.header.frame_id);
  if (publish_markers_) {
    publish_target_marker_map(target_map, frame_id);
    publish_robot_pose_marker_map(pose_x, pose_y, pose_yaw, frame_id);
  }


  const double L = std::max(1e-3, actual_ld);
  // 곡률 계산 
  const double curvature = (2.0 * target_base.x) / (L * L);

  // 조향각 계산 (Ackermann 모델, pure pursuit)
  double raw_steer = std::atan(car_L * curvature);
  // In reverse_tracking_ the target is already expressed in the yaw+pi tracking frame.
  // Do not flip the steering again here; doing so mirrors the path-following command.
  const double active_steer_sign = reverse_tracking_ ? reverse_steer_sign_ : steer_sign_;
  const double pp_steer = raw_steer * g_steergain * active_steer_sign;
  double steer_cmd = pp_steer;
  bool lane_debug_ok = false;
  double lane_debug_x = 0.0;
  double lane_debug_y = 0.0;
  double lane_debug_heading = 0.0;
  double lane_debug_age = -1.0;
  int lane_debug_points = 0;
  std::string lane_debug_reason = "disabled";

  // lane centerline departure guard (optional)
  // [REVERSE PATCH] 후진 주차 중에는 차선 보정이 간섭하므로 비활성화
  if (lane_enable_ && !(reverse_tracking_ && reverse_disable_lane_guard_)) {
    bool has = false;
    double lx = 0.0;
    double ly = 0.0;
    double lheading = 0.0;
    double lcurve_steer = 0.0;
    bool lcurve_valid = false;
    int lane_points = 0;
    rclcpp::Time lstamp;
    {
      std::lock_guard<std::mutex> lock(lane_mtx_);
      has = has_lane_center_;
      lx = lane_center_x_;
      ly = lane_center_y_;
      lheading = lane_center_heading_;
      lcurve_steer = lane_center_curve_steer_;
      lcurve_valid = lane_center_curve_valid_;
      lane_points = lane_center_points_;
      lstamp = lane_center_stamp_;
    }

    bool lane_ok = has;
    if (lane_ok) {
      if (lstamp.nanoseconds() == 0) {
        lane_ok = false;
        lane_debug_reason = "no_stamp";
      } else {
        const double age = (now - lstamp).seconds();
        lane_debug_age = age;
        if (!std::isfinite(age) || age > lane_timeout_s_) {
          lane_ok = false;
          lane_debug_reason = "stale";
        }
      }
      if (lane_ok && lx < lane_min_x_) {
        lane_ok = false;
        lane_debug_reason = "x_min";
      }
      if (lane_ok && lane_max_x_ > 0.0 && lx > lane_max_x_) {
        lane_ok = false;
        lane_debug_reason = "x_max";
      }
      if (lane_ok && std::abs(ly) > lane_max_abs_y_) {
        lane_ok = false;
        lane_debug_reason = "y_abs";
      }
      if (lane_ok && lane_points < std::max(1, lane_min_points_)) {
        lane_ok = false;
        lane_debug_reason = "pts";
      }
    }

    if (lane_ok) {
      double ly_bias = ly + lane_y_bias_;
      const double deadband = std::max(0.0, lane_lateral_deadband_);
      if (std::abs(ly_bias) <= deadband) {
        ly_bias = 0.0;
      } else {
        ly_bias -= std::copysign(deadband, ly_bias);
      }

      const double lane_heading =
        lane_heading_kp_ * lheading * steer_sign_ * lane_turn_heading_scale_;
      double lane_guard =
        (lane_kp_ * ly_bias * steer_sign_) + lane_heading;
      lane_guard = std::clamp(lane_guard, -lane_max_add_, lane_max_add_);

      steer_cmd = pp_steer;
      lane_steer_lp_ = 0.0;

      const double lane_lateral = lane_kp_ * ly_bias * steer_sign_;
      const bool large_lane_error =
        std::abs(ly_bias) >= std::max(lane_guard_activation_y_, lane_inside_guard_y_);
      const bool strong_lane_support =
        lane_points >= std::max(6, lane_min_points_ + 2);
      const bool lane_heading_stable =
        std::abs(lheading) <= (25.0 * M_PI / 180.0);
      const bool lane_centering_candidate =
        lane_centering_assist_enable_ &&
        strong_lane_support &&
        lane_heading_stable &&
        (std::abs(ly_bias) >= lane_centering_assist_y_);
      const bool inside_cutting =
        lane_use_curve_cap_ &&
        large_lane_error &&
        strong_lane_support &&
        lane_heading_stable &&
        (std::abs(ly_bias) >= lane_curve_cap_inside_y_) &&
        (pp_steer * lane_lateral < 0.0);

      if (lcurve_valid && inside_cutting && (pp_steer * lcurve_steer > 0.0)) {
        double curve_cap =
          std::min(max_angular_z_, std::abs(lcurve_steer) + lane_curve_cap_margin_rad_);
        // Keep PP dominant: centerline may trim an aggressive turn, but should not replace it.
        curve_cap = std::max(curve_cap, 0.75 * std::abs(pp_steer));
        if ((std::abs(steer_cmd) - curve_cap) > 0.03) {
          steer_cmd = std::copysign(curve_cap, pp_steer);
          lane_steer_lp_ = steer_cmd - pp_steer;
          lane_debug_reason = "curve_cap";
        }
      }

      if (lane_consistency_enable_) {
        const double abs_pp = std::abs(steer_cmd);
        const double abs_guard = std::abs(lane_guard);
        const bool pp_turning = abs_pp >= lane_consistency_min_pp_rad_;
        const bool lane_guard_valid = abs_guard >= lane_consistency_min_lane_rad_;
        const bool away_from_center =
          large_lane_error &&
          strong_lane_support &&
          lane_heading_stable &&
          pp_turning &&
          lane_guard_valid &&
          (steer_cmd * lane_guard < 0.0);

        if (away_from_center) {
          const double soft_y = std::max(deadband, lane_inside_guard_y_);
          const double hard_y = std::max(soft_y + 1e-3, lane_large_error_y_);
          double severity = 1.0;
          if (hard_y > soft_y) {
            severity = std::clamp((std::abs(ly_bias) - soft_y) / (hard_y - soft_y), 0.0, 1.0);
          }

          const double reduction_gain = 0.5 * std::max(0.0, lane_departure_reduction_gain_);
          const double reduce_mag = severity * abs_guard * reduction_gain;
          double constrained_mag = std::max(0.75 * abs_pp, abs_pp - reduce_mag);
          if (severity >= 0.999) {
            const double hard_cap =
              std::max(0.55, lane_departure_hard_cap_ratio_) * abs_pp;
            constrained_mag = std::min(constrained_mag, hard_cap);
          }
          steer_cmd = std::copysign(constrained_mag, steer_cmd);
          lane_steer_lp_ = steer_cmd - pp_steer;
          lane_debug_reason = severity >= 0.999 ? "limit_hard" : "limit_soft";
        } else if (lane_debug_reason.empty() || lane_debug_reason == "disabled") {
          lane_debug_reason = "ok";
        }
      } else if (lane_debug_reason.empty() || lane_debug_reason == "disabled") {
        lane_debug_reason = "ok";
      }

      if (lane_centering_candidate) {
        const double soft_y = std::max(deadband, lane_centering_assist_y_);
        const double hard_y = std::max(soft_y + 1e-3, lane_large_error_y_);
        double severity = 1.0;
        if (hard_y > soft_y) {
          severity = std::clamp((std::abs(ly_bias) - soft_y) / (hard_y - soft_y), 0.0, 1.0);
        }

        const double assist_mag = std::min(
          std::max(0.0, lane_centering_assist_max_add_),
          severity * std::max(0.0, lane_centering_assist_gain_) * std::abs(lane_guard));
        if (assist_mag > 1e-4) {
          steer_cmd += std::copysign(assist_mag, lane_guard);
          lane_steer_lp_ = steer_cmd - pp_steer;
          lane_debug_reason =
            (lane_debug_reason == "limit_hard" || lane_debug_reason == "limit_soft")
            ? "limit+assist"
            : "assist";
        }
      }
    } else {
      lane_steer_lp_ = 0.0;
      lane_debug_reason = lane_debug_reason.empty() ? "invalid" : lane_debug_reason;
    }

    lane_debug_ok = lane_ok;
    lane_debug_x = lx;
    lane_debug_y = ly;
    lane_debug_heading = lheading;
    lane_debug_points = lane_points;
  } else {
    lane_steer_lp_ = 0.0;
  }

  steer_cmd = std::clamp(steer_cmd, -max_angular_z_, max_angular_z_);

  if (steer_debug_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 200,
      "steer_dbg pp=%.3f guard=%.3f total=%.3f target=(lat=%.3f,fwd=%.3f) nidx=%d tidx=%d lane=(ok=%d,x=%.3f,y=%.3f,hdg=%.3f,pts=%d,age=%.3f,reason=%s)",
      pp_steer,
      lane_steer_lp_,
      steer_cmd,
      target_base.x,
      target_base.y,
      last_nearest_idx_,
      last_target_idx_,
      lane_debug_ok ? 1 : 0,
      lane_debug_x,
      lane_debug_y,
      lane_debug_heading,
      lane_debug_points,
      lane_debug_age,
      lane_debug_reason.c_str());
  }

  {
    const double steer_alpha = std::clamp(steer_cmd_alpha_, 0.0, 1.0);
    const double steer_filtered =
      (1.0 - steer_alpha) * prev_steer_cmd_ + steer_alpha * steer_cmd;
    const double max_rate = std::max(0.1, steer_cmd_max_rate_);
    const double max_step = max_rate * dt;
    steer_cmd = std::clamp(
      steer_filtered,
      prev_steer_cmd_ - max_step,
      prev_steer_cmd_ + max_step);
  }

  // (선택) sign flip guard: 반대방향 급변 더 강하게 제한
  if ((prev_steer_cmd_ > 0.05 && steer_cmd < -0.05) || (prev_steer_cmd_ < -0.05 && steer_cmd > 0.05)) {
    const double flip_rate = std::max(0.05, steer_cmd_flip_rate_);
    const double flip_step = flip_rate * dt;
    steer_cmd = std::clamp(steer_cmd, prev_steer_cmd_ - flip_step, prev_steer_cmd_ + flip_step);
  }

  prev_steer_cmd_ = steer_cmd;

  // [REVERSE PATCH] requested_speed / selected_long_cmd / parking_reason_override 등을 고려한 속도 규제 로직 추가
  double speed_scale = 1.0;
  std::string speed_debug_reason = "normal";
  double path_kappa = min_curvature_;
  double v_regulated = max_speed_;

  // [RAPP P1-3] 곡률 기반 속도 규제 (후진/parking 기동 중 스킵)
  if (!reverse_tracking_ && !parking_maneuver_speed_override) {
    path_kappa = compute_path_curvature(path, last_nearest_idx_);
    {
      const int n = static_cast<int>(path.poses.size());
      double acc = 0.0;
      for (int i = last_nearest_idx_; i < n - 1; ++i) {
        const auto & pa = path.poses[static_cast<std::size_t>(i)].pose.position;
        const auto & pb = path.poses[static_cast<std::size_t>(i + 1)].pose.position;
        acc += std::hypot(pb.x - pa.x, pb.y - pa.y);
        if (acc > curvature_preview_dist_) break;
        const double k = compute_path_curvature(path, i + 1);
        if (k > path_kappa) path_kappa = k;
      }
    }
    v_regulated = std::sqrt(max_lateral_accel_ / std::max(path_kappa, min_curvature_));
    if (requested_speed > v_regulated) {
      requested_speed = v_regulated;
      speed_debug_reason = "curvature_cap";
    }
    // [path-parking] 차선 이탈량 기반 추가 감속
    if (lane_error_mag > lane_speed_slow_start_y_ &&
        lane_speed_slow_full_y_ > lane_speed_slow_start_y_) {
      const double t = std::clamp(
        (lane_error_mag - lane_speed_slow_start_y_) /
        (lane_speed_slow_full_y_ - lane_speed_slow_start_y_),
        0.0, 1.0);
      speed_scale = std::min(speed_scale, 1.0 - t * (1.0 - lane_speed_min_scale_));
      speed_debug_reason += "+lane";
    }
  }

  // COMMAND_CHANGE + REASON_HIGHWAY_PROFILE: min_speed 일시 상향 [RAPP]
  double effective_min_speed = min_speed_;
  if (use_longitudinal_cmd &&
      selected_long_cmd->command == seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE &&
      selected_long_cmd->reason  == seame_msgs::msg::LongitudinalCommand::REASON_HIGHWAY_PROFILE)
  {
    const double hw_min = static_cast<double>(selected_long_cmd->target_speed);
    if (std::isfinite(hw_min) && hw_min > effective_min_speed) {
      effective_min_speed = hw_min;
    }
  }

  const bool allow_low_longitudinal_cmd =
    use_longitudinal_cmd &&
    selected_long_cmd->command == seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE &&
    std::isfinite(longitudinal_target_speed) &&
    longitudinal_target_speed > 0.0 &&
    longitudinal_target_speed < effective_min_speed;

  auto speed_floor_for_requested = [&]() -> double {
    if (allow_low_longitudinal_cmd) {
      return longitudinal_target_speed;
    }
    return post_parking_exit_transition
      ? std::min(effective_min_speed, std::max(0.0, requested_speed))
      : effective_min_speed;
  };

  double target_v = 0.0;

	  if (reverse_tracking_) {
	    // [REVERSE PATCH] 후진: 크기 제한 후 음수 부호 부여
	    const double spd_abs = std::min(std::abs(requested_speed), reverse_max_speed_);
	    target_v = -spd_abs;
	  } else {
	    const double speed_floor = parking_reason_override
	      ? 0.0
	      : speed_floor_for_requested();
	    if (requested_speed > 0.0) {
	      const double scaled_speed = requested_speed * std::clamp(speed_scale, 0.0, 1.0);
	      target_v = std::clamp(scaled_speed, speed_floor, max_speed_);
	    }
	  }

  double v = target_v;
  if (reverse_tracking_) {
    // [REVERSE PATCH] 후진은 rate limiter 바이패스 (즉각 반응)
    v = target_v;
    prev_speed_cmd_ = v;
  } else if (requested_speed <= 0.0) {
    prev_speed_cmd_ = 0.0;
  } else if (parking_reason_override) {
    // Parking mode: bypass speed filter and rate limiter for immediate response.
    const double speed_floor = parking_reason_override ? 0.0 : effective_min_speed;
    v = std::clamp(target_v, speed_floor, max_speed_);
    prev_speed_cmd_ = v;
	  } else {
	    const double alpha = std::clamp(speed_cmd_alpha_, 0.0, 1.0);
	    const double filtered_v = (1.0 - alpha) * prev_speed_cmd_ + alpha * target_v;
	    const double max_up = std::max(0.0, speed_cmd_max_up_per_s_) * dt;
	    const double max_down = std::max(0.0, speed_cmd_max_down_per_s_) * dt;
	    const double lower = prev_speed_cmd_ - max_down;
	    const double upper = prev_speed_cmd_ + max_up;
	    v = std::clamp(filtered_v, lower, upper);
	    const double speed_floor = speed_floor_for_requested();
	    v = std::clamp(v, speed_floor, max_speed_);
	    prev_speed_cmd_ = v;
	  }

  if (pose_stale && pose_stale_limit_speed_enable_) {
    // [REVERSE PATCH] 부호를 유지한 채로 크기만 제한
    const double v_sign = (v < 0.0) ? -1.0 : 1.0;
    v = v_sign * std::min(std::abs(v), std::max(0.0, pose_stale_limit_speed_mps_));
    prev_speed_cmd_ = v;
    speed_debug_reason += "+pose_stale";
  }

  if (control_debug_logs_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 500,
      "[주행] idx=(근접%d,목표%d) Ld=%.2f 속도=%.1f pose지연=%.3f초%s",
      last_nearest_idx_,
      last_target_idx_,
      Ld_cmd,
      prev_speed_cmd_,
      pose_age,
      pose_stale ? " [지연중]" : "");
  }

  if (steer_debug_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 200,
      "speed_dbg req=%.2f scale=%.2f target=%.2f cmd=%.2f kappa=%.4f v_reg=%.2f reason=%s nidx=%d tidx=%d",
      requested_speed,
      speed_scale,
      target_v,
      v,
      path_kappa,
      v_regulated,
      speed_debug_reason.c_str(),
      last_nearest_idx_,
      last_target_idx_);
  }

  ackermann_msgs::msg::AckermannDriveStamped cmd;
  cmd.header.stamp = now;
  cmd.drive.speed = v;
  cmd.drive.steering_angle = steer_cmd;
  cmd_pub_->publish(cmd);

  control_debug_logs_ = get_parameter("control_debug_logs").as_bool();
  steer_debug_ = get_parameter("steer_debug").as_bool();

}

void GlobalControlNode::LoadParam()
{
  try
  {
    YAML::Node node = YAML::LoadFile(config_file_);
    if (control_debug_logs_) {
      std::cout << "Loading GlobalControl Parameter from YAML File: "
                << config_file_ << std::endl;
    }

    if (node["control_debug_logs"])
      control_debug_logs_ = node["control_debug_logs"].as<bool>();
    if (node["min_lookahead"])
      min_lookahead_      = node["min_lookahead"].as<double>();
	    if (node["max_lookahead"])
	      max_lookahead_      = node["max_lookahead"].as<double>();
	    if (node["post_parking_exit_transition_enable"])
	      post_parking_exit_transition_enable_ =
	        node["post_parking_exit_transition_enable"].as<bool>();
	    if (node["post_parking_exit_transition_s"])
	      post_parking_exit_transition_s_ =
	        node["post_parking_exit_transition_s"].as<double>();
	    if (node["post_parking_exit_start_lookahead"])
	      post_parking_exit_start_lookahead_ =
	        node["post_parking_exit_start_lookahead"].as<double>();
	    if (node["post_parking_exit_start_speed"])
	      post_parking_exit_start_speed_ =
	        node["post_parking_exit_start_speed"].as<double>();
	    if (node["car_L"])
	      car_L               = node["car_L"].as<double>();

    if (node["base_speed"])
      base_speed_         = node["base_speed"].as<double>();
    if (node["min_speed"])
      min_speed_          = node["min_speed"].as<double>();
    if (node["max_speed"])
      max_speed_          = node["max_speed"].as<double>();
    if (node["max_steering_angle"])
      max_angular_z_      = node["max_steering_angle"].as<double>();
    else if (node["max_angular_z"])
      max_angular_z_      = node["max_angular_z"].as<double>();
    if (node["control_point_x_offset"])
      control_point_x_offset_ = node["control_point_x_offset"].as<double>();

    if (node["g_steergain"])
      g_steergain         = node["g_steergain"].as<double>();

    if (node["steer_debug"])
      steer_debug_        = node["steer_debug"].as<bool>();

    if (node["steer_sign"])
      steer_sign_         = node["steer_sign"].as<double>();
    if (node["reverse_steer_sign"])
      reverse_steer_sign_ = node["reverse_steer_sign"].as<double>();

    if (node["stop_at_goal"])
      stop_at_goal_       = node["stop_at_goal"].as<bool>();
    if (node["goal_stop_dist"])
      goal_stop_dist_     = node["goal_stop_dist"].as<double>();
    if (node["parking_goal_stop_dist"])
      parking_goal_stop_dist_ = node["parking_goal_stop_dist"].as<double>();
    if (node["goal_stop_index_window"])
      goal_stop_index_window_ = node["goal_stop_index_window"].as<int>();
    if (node["center_line_topic"])
      centerline_topic_   = node["center_line_topic"].as<std::string>();
    if (node["longitudinal_cmd_topic"])
      longitudinal_cmd_topic_ = node["longitudinal_cmd_topic"].as<std::string>();
    // [SEAME_PATCH parking_cmd_split] parking 모드 전용 speed topic.
    if (node["parking_longitudinal_cmd_topic"])
      parking_longitudinal_cmd_topic_ = node["parking_longitudinal_cmd_topic"].as<std::string>();
    if (node["longitudinal_cmd_timeout_s"])
      longitudinal_cmd_timeout_s_ = node["longitudinal_cmd_timeout_s"].as<double>();
    if (node["yaw_complementary_beta"])
      yaw_complementary_beta_ = node["yaw_complementary_beta"].as<double>();
    if (node["control_pause_topic"])
      pause_topic_ = node["control_pause_topic"].as<std::string>();
    if (node["planning_parking_mode_enter_topic"])
      parking_mode_enter_topic_ = node["planning_parking_mode_enter_topic"].as<std::string>();
    else if (node["parking_mode_enter_topic"])
      parking_mode_enter_topic_ = node["parking_mode_enter_topic"].as<std::string>();
    if (node["planning_parking_mode_exit_topic"])
      parking_mode_exit_topic_ = node["planning_parking_mode_exit_topic"].as<std::string>();
    else if (node["parking_mode_exit_topic"])
      parking_mode_exit_topic_ = node["parking_mode_exit_topic"].as<std::string>();
    if (node["parking_maneuver_active_topic"])
      parking_maneuver_active_topic_ = node["parking_maneuver_active_topic"].as<std::string>();
    if (node["lane_enable"])
      lane_enable_        = node["lane_enable"].as<bool>();
    if (node["lane_kp"])
      lane_kp_            = node["lane_kp"].as<double>();
    if (node["lane_max_add"])
      lane_max_add_       = node["lane_max_add"].as<double>();
    if (node["lane_timeout_s"])
      lane_timeout_s_     = node["lane_timeout_s"].as<double>();
    if (node["lane_min_x"])
      lane_min_x_         = node["lane_min_x"].as<double>();
    if (node["lane_max_x"])
      lane_max_x_         = node["lane_max_x"].as<double>();
    if (node["lane_target_x"])
      lane_target_x_      = node["lane_target_x"].as<double>();
    if (node["lane_target_window"])
      lane_target_window_ = node["lane_target_window"].as<double>();
    if (node["lane_max_abs_y"])
      lane_max_abs_y_     = node["lane_max_abs_y"].as<double>();
    if (node["lane_min_points"])
      lane_min_points_    = node["lane_min_points"].as<int>();
    if (node["lane_y_bias"])
      lane_y_bias_        = node["lane_y_bias"].as<double>();
    if (node["lane_heading_kp"])
      lane_heading_kp_    = node["lane_heading_kp"].as<double>();
    if (node["lane_lateral_deadband"])
      lane_lateral_deadband_ = node["lane_lateral_deadband"].as<double>();
    if (node["lane_measurement_alpha"])
      lane_measurement_alpha_ = node["lane_measurement_alpha"].as<double>();
    if (node["lane_blend_y_jump"])
      lane_blend_y_jump_  = node["lane_blend_y_jump"].as<double>();
    if (node["lane_reject_y_jump"])
      lane_reject_y_jump_ = node["lane_reject_y_jump"].as<double>();
    if (node["lane_blend_heading_jump_rad"])
      lane_blend_heading_jump_rad_ = node["lane_blend_heading_jump_rad"].as<double>();
    if (node["lane_reject_heading_jump_rad"])
      lane_reject_heading_jump_rad_ = node["lane_reject_heading_jump_rad"].as<double>();
    if (node["lane_max_fit_rms"])
      lane_max_fit_rms_    = node["lane_max_fit_rms"].as<double>();
    if (node["lane_consistency_enable"])
      lane_consistency_enable_ = node["lane_consistency_enable"].as<bool>();
    if (node["lane_consistency_min_pp_rad"])
      lane_consistency_min_pp_rad_ = node["lane_consistency_min_pp_rad"].as<double>();
    if (node["lane_consistency_min_lane_rad"])
      lane_consistency_min_lane_rad_ = node["lane_consistency_min_lane_rad"].as<double>();
    if (node["lane_turn_heading_scale"])
      lane_turn_heading_scale_ = node["lane_turn_heading_scale"].as<double>();
    if (node["lane_guard_activation_y"])
      lane_guard_activation_y_ = node["lane_guard_activation_y"].as<double>();
    if (node["lane_inside_guard_y"])
      lane_inside_guard_y_ = node["lane_inside_guard_y"].as<double>();
    if (node["lane_centering_assist_enable"])
      lane_centering_assist_enable_ = node["lane_centering_assist_enable"].as<bool>();
    if (node["lane_centering_assist_y"])
      lane_centering_assist_y_ = node["lane_centering_assist_y"].as<double>();
    if (node["lane_centering_assist_gain"])
      lane_centering_assist_gain_ = node["lane_centering_assist_gain"].as<double>();
    if (node["lane_centering_assist_max_add"])
      lane_centering_assist_max_add_ = node["lane_centering_assist_max_add"].as<double>();
    if (node["lane_departure_reduction_gain"])
      lane_departure_reduction_gain_ = node["lane_departure_reduction_gain"].as<double>();
    if (node["lane_departure_hard_cap_ratio"])
      lane_departure_hard_cap_ratio_ = node["lane_departure_hard_cap_ratio"].as<double>();
    if (node["lane_use_curve_cap"])
      lane_use_curve_cap_ = node["lane_use_curve_cap"].as<bool>();
    if (node["lane_curve_cap_margin_rad"])
      lane_curve_cap_margin_rad_ = node["lane_curve_cap_margin_rad"].as<double>();
    if (node["lane_curve_cap_inside_y"])
      lane_curve_cap_inside_y_ = node["lane_curve_cap_inside_y"].as<double>();
    // [RAPP P1-3] Curvature-based speed regulation
    if (node["max_lateral_accel"])
      max_lateral_accel_ = node["max_lateral_accel"].as<double>();
    if (node["min_curvature"])
      min_curvature_ = node["min_curvature"].as<double>();
    if (node["curvature_preview_dist"])
      curvature_preview_dist_ = node["curvature_preview_dist"].as<double>();
    if (node["lane_large_error_y"])
      lane_large_error_y_ = node["lane_large_error_y"].as<double>();
    if (node["steer_cmd_alpha"])
      steer_cmd_alpha_ = node["steer_cmd_alpha"].as<double>();
    if (node["steer_cmd_max_rate"])
      steer_cmd_max_rate_ = node["steer_cmd_max_rate"].as<double>();
    if (node["steer_cmd_flip_rate"])
      steer_cmd_flip_rate_ = node["steer_cmd_flip_rate"].as<double>();
    if (node["speed_cmd_alpha"])
      speed_cmd_alpha_ = node["speed_cmd_alpha"].as<double>();
    if (node["speed_cmd_max_up_per_s"])
      speed_cmd_max_up_per_s_ = node["speed_cmd_max_up_per_s"].as<double>();
    if (node["speed_cmd_max_down_per_s"])
      speed_cmd_max_down_per_s_ = node["speed_cmd_max_down_per_s"].as<double>();
    if (node["pose_aging_threshold_s"])
      pose_aging_threshold_s_ = node["pose_aging_threshold_s"].as<double>();
    if (node["pose_stale_threshold_s"])
      pose_stale_threshold_s_ = node["pose_stale_threshold_s"].as<double>();
    if (node["pose_stop_threshold_s"])
      pose_stop_threshold_s_ = node["pose_stop_threshold_s"].as<double>();
    if (node["pose_age_relax_index_limit_enable"])
      pose_age_relax_index_limit_enable_ = node["pose_age_relax_index_limit_enable"].as<bool>();
    if (node["pose_age_relax_gain"])
      pose_age_relax_gain_ = node["pose_age_relax_gain"].as<double>();
    if (node["pose_age_relax_extra_adv_max"])
      pose_age_relax_extra_adv_max_ = node["pose_age_relax_extra_adv_max"].as<int>();
    if (node["pose_age_relax_extra_tgt_max"])
      pose_age_relax_extra_tgt_max_ = node["pose_age_relax_extra_tgt_max"].as<int>();
    if (node["pose_stale_limit_speed_enable"])
      pose_stale_limit_speed_enable_ = node["pose_stale_limit_speed_enable"].as<bool>();
    if (node["pose_stale_limit_speed_mps"])
      pose_stale_limit_speed_mps_ = node["pose_stale_limit_speed_mps"].as<double>();
    if (node["heading_consistency_enable"])
      heading_consistency_enable_ = node["heading_consistency_enable"].as<bool>();
    if (node["heading_consistency_max_error_deg"])
      heading_consistency_max_error_rad_ =
        node["heading_consistency_max_error_deg"].as<double>() * M_PI / 180.0;
    if (node["target_sign_flip_suppression_enable"])
      target_sign_flip_suppression_enable_ =
        node["target_sign_flip_suppression_enable"].as<bool>();
    if (node["target_sign_flip_min_abs_lat"])
      target_sign_flip_min_abs_lat_ = node["target_sign_flip_min_abs_lat"].as<double>();
    if (node["target_sign_flip_lateral_jump_thresh"])
      target_sign_flip_lateral_jump_thresh_ =
        node["target_sign_flip_lateral_jump_thresh"].as<double>();
    if (node["target_sign_flip_max_heading_error_deg"])
      target_sign_flip_max_heading_error_rad_ =
        node["target_sign_flip_max_heading_error_deg"].as<double>() * M_PI / 180.0;
    if (node["target_sign_flip_required_cycles"])
      target_sign_flip_required_cycles_ =
        node["target_sign_flip_required_cycles"].as<int>();
    if (node["parking_target_sign_flip_suppression_enable"])
      parking_target_sign_flip_suppression_enable_ =
        node["parking_target_sign_flip_suppression_enable"].as<bool>();
    if (node["parking_target_sign_flip_min_abs_lat"])
      parking_target_sign_flip_min_abs_lat_ =
        node["parking_target_sign_flip_min_abs_lat"].as<double>();
    if (node["parking_target_sign_flip_lateral_jump_thresh"])
      parking_target_sign_flip_lateral_jump_thresh_ =
        node["parking_target_sign_flip_lateral_jump_thresh"].as<double>();
    if (node["parking_target_sign_flip_max_heading_error_deg"])
      parking_target_sign_flip_max_heading_error_rad_ =
        node["parking_target_sign_flip_max_heading_error_deg"].as<double>() * M_PI / 180.0;
    if (node["parking_target_sign_flip_required_cycles"])
      parking_target_sign_flip_required_cycles_ =
        node["parking_target_sign_flip_required_cycles"].as<int>();
    if (node["branch_hop_block_enable"])
      branch_hop_block_enable_ = node["branch_hop_block_enable"].as<bool>();
    if (node["branch_hop_neighborhood_nearest"])
      branch_hop_neighborhood_nearest_ =
        node["branch_hop_neighborhood_nearest"].as<int>();
    if (node["branch_hop_neighborhood_target"])
      branch_hop_neighborhood_target_ =
        node["branch_hop_neighborhood_target"].as<int>();
    if (node["branch_hop_max_index_jump"])
      branch_hop_max_index_jump_ = node["branch_hop_max_index_jump"].as<int>();
    if (node["branch_hop_allow_on_large_heading_change"])
      branch_hop_allow_on_large_heading_change_ =
        node["branch_hop_allow_on_large_heading_change"].as<bool>();
    // --- reverse parking params ---
    if (node["parking_reverse_enable"])
      parking_reverse_enable_ = node["parking_reverse_enable"].as<bool>();
    if (node["reverse_lookahead_distance"])
      reverse_lookahead_distance_ = node["reverse_lookahead_distance"].as<double>();
    if (node["parking_maneuver_reverse_lookahead_distance"])
      parking_maneuver_reverse_lookahead_distance_ =
        node["parking_maneuver_reverse_lookahead_distance"].as<double>();
    if (node["parking_maneuver_forward_lookahead_distance"])
      parking_maneuver_forward_lookahead_distance_ =
        node["parking_maneuver_forward_lookahead_distance"].as<double>();
    if (node["reverse_control_point_x_offset"])
      reverse_control_point_x_offset_ = node["reverse_control_point_x_offset"].as<double>();
    if (node["reverse_max_speed"])
      reverse_max_speed_ = node["reverse_max_speed"].as<double>();
    if (node["reverse_disable_lane_guard"])
      reverse_disable_lane_guard_ = node["reverse_disable_lane_guard"].as<bool>();
    if (node["reverse_steer_sign"])
      reverse_steer_sign_ = node["reverse_steer_sign"].as<double>();
    if (node["strict_path_order"])
      strict_path_order_  = node["strict_path_order"].as<bool>();
    if (node["max_index_advance_per_cycle"])
      max_index_advance_per_cycle_ = node["max_index_advance_per_cycle"].as<int>();
    if (node["max_index_backtrack_per_cycle"])
      max_index_backtrack_per_cycle_ = node["max_index_backtrack_per_cycle"].as<int>();
    if (node["max_target_advance_per_cycle"])
      max_target_advance_per_cycle_ = node["max_target_advance_per_cycle"].as<int>();
    if (node["max_target_backtrack_per_cycle"])
      max_target_backtrack_per_cycle_ = node["max_target_backtrack_per_cycle"].as<int>();
    if (node["target_min_forward_distance"])
      target_min_forward_distance_ = node["target_min_forward_distance"].as<double>();
    if (node["target_min_actual_ld_ratio"])
      target_min_actual_ld_ratio_ = node["target_min_actual_ld_ratio"].as<double>();

    if (node["path_topic"])
      path_topic_         = node["path_topic"].as<std::string>();
    else if (node["global_path_topic"])
      path_topic_         = node["global_path_topic"].as<std::string>();
    if (node["pose_topic"])
      pose_topic_         = node["pose_topic"].as<std::string>();
    else if (node["global_pose_topic"])
      pose_topic_         = node["global_pose_topic"].as<std::string>();
    else if (node["odom_base_topic"])
      pose_topic_         = node["odom_base_topic"].as<std::string>();
    if (node["cmd_topic"])
      cmd_topic_          = node["cmd_topic"].as<std::string>();

    if (node["control_rate_hz"])
      control_rate_hz_    = node["control_rate_hz"].as<double>();

    if (control_debug_logs_) {
      std::cout << "Success to Load GlobalControl Parameter!" << std::endl;
    }
  }
  catch (const std::exception & e)
  {
    std::cerr << "[GlobalControlNode] Failed to load config.yaml: "
              << e.what()
              << " (use built-in defaults, path="
              << config_file_ << ")" << std::endl;
  }
}

}  // namespace control

// ============================ main ============================
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<control::GlobalControlNode>());
  rclcpp::shutdown();
  return 0;
}
