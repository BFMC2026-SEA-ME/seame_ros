// Data types for the simple Kalman-based tracker.
// See 0421_research/tracker_short_term_implementation.md for design notes.
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <opencv2/core.hpp>
#include <opencv2/video/tracking.hpp>

#include <array>
#include <optional>
#include <string>
#include <unordered_map>

namespace perception_2 {

// Detection input (from vision_msgs/Detection3D).
struct TrackDetection
{
  int   class_id{-1};
  float confidence{0.0f};

  // World coordinates in the tracker frame (typically base_link).
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};

  // 3D bbox size (informational; EMA-filtered or fixed per class).
  float size_x{0.2f};
  float size_y{0.2f};
  float size_z{0.2f};

  // Phase 2 hooks (Rich message): currently unused in Phase 1.
  std::optional<std::array<int, 4>> image_bbox;  // [x1, y1, x2, y2]
  std::optional<float> depth_std;                // m
};

// Per-class tracking parameters.
struct ClassParams
{
  float association_radius_m{0.30f};
  int   max_misses_before_drop{10};
  float cumulative_conf_confirm{1.5f};
  float cumulative_conf_max{5.0f};

  // Fixed size per class (BFMC 1:10 scale defaults for CAR).
  float box_size_x{0.37f};
  float box_size_y{0.20f};
  float box_size_z{0.18f};

  bool track_velocity{true};   // false for static signs (if later enabled).
};

// Global tracker configuration.
struct TrackerConfig
{
  // Kalman noise.
  float process_noise_std{1.0f};        // m/s^2 (constant-velocity model acceleration std).
  float measurement_noise_base{0.05f};  // m (at 1 m range).
  float measurement_noise_range_slope{0.03f};  // m / m (extra noise per meter of range).

  // Outlier rejection: reject detections that jumped this far in one frame.
  float max_jump_per_frame_m{0.50f};

  // Class-specific parameters. Unregistered classes are ignored by the tracker.
  std::unordered_map<int, ClassParams> class_params;
};

// Internal per-track state.
struct Track
{
  int id{-1};
  int class_id{-1};
  std::string class_name;

  // Counters.
  int   hits{0};
  int   misses_since_update{0};
  float cumulative_confidence{0.0f};
  float last_confidence{0.0f};

  // Kalman filter (state = [x, y, vx, vy], measurement = [x, y]).
  cv::KalmanFilter kf;
  bool track_velocity{true};

  // Size (class default or EMA).
  float box_x{0.37f};
  float box_y{0.20f};
  float box_z{0.18f};

  // Last raw measurement (for debug and outlier rejection).
  float last_raw_x{0.0f};
  float last_raw_y{0.0f};

  // Timestamps.
  rclcpp::Time first_seen;
  rclcpp::Time last_seen;

  // Accessors (safe after init_kalman).
  float px() const { return kf.statePost.at<float>(0); }
  float py() const { return kf.statePost.at<float>(1); }
  float vx() const { return track_velocity ? kf.statePost.at<float>(2) : 0.0f; }
  float vy() const { return track_velocity ? kf.statePost.at<float>(3) : 0.0f; }

  bool is_confirmed(float threshold) const
  {
    return cumulative_confidence >= threshold;
  }
};

}  // namespace perception_2
