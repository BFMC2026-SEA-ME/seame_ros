// SimpleTracker: world-space Kalman tracker with greedy nearest-neighbor
// association. Intended for tracking dynamic objects (e.g., CAR) in the
// BFMC 1:10 scale with few simultaneous objects. See
// 0421_research/tracker_short_term_implementation.md for design.
#pragma once

#include "perception_2/tracking_types.hpp"

#include <utility>
#include <vector>

namespace perception_2 {

class SimpleTracker
{
public:
  explicit SimpleTracker(const TrackerConfig & cfg);

  // Process one detection frame. Updates internal tracks.
  // Detections with class_id not in cfg_.class_params are ignored.
  void update(
    const std::vector<TrackDetection> & detections,
    const rclcpp::Time & stamp);

  // Access current tracks (including unconfirmed ones).
  const std::vector<Track> & tracks() const { return tracks_; }

  const TrackerConfig & config() const { return cfg_; }

private:
  void init_kalman(Track & t, const TrackDetection & det);
  void predict_all(double dt);

  // Returns list of (track_idx, detection_idx) matched pairs.
  std::vector<std::pair<int, int>> associate(
    const std::vector<TrackDetection> & detections);

  void update_matched(
    const std::vector<std::pair<int, int>> & matched,
    const std::vector<TrackDetection> & detections);

  void create_new_tracks(
    const std::vector<bool> & det_matched,
    const std::vector<TrackDetection> & detections);

  void drop_stale();

  // Measurement noise std scaled by range (m).
  float measurement_noise_std(float range_m) const
  {
    return cfg_.measurement_noise_base +
           cfg_.measurement_noise_range_slope * range_m;
  }

  TrackerConfig cfg_;
  std::vector<Track> tracks_;
  int next_id_{0};

  rclcpp::Time last_stamp_;
  bool has_last_stamp_{false};
};

}  // namespace perception_2
