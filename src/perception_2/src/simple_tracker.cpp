// SimpleTracker implementation. See header for overview.
#include "perception_2/simple_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace perception_2 {

SimpleTracker::SimpleTracker(const TrackerConfig & cfg)
: cfg_(cfg)
{
}

void SimpleTracker::init_kalman(Track & t, const TrackDetection & det)
{
  // State: [x, y, vx, vy]  (4-dim), Measurement: [x, y]  (2-dim).
  t.kf.init(4, 2, 0, CV_32F);

  // Transition matrix (dt slots filled in predict_all).
  t.kf.transitionMatrix = (cv::Mat_<float>(4, 4) <<
    1.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 1.0f);

  // Measurement matrix (2x4): H = [I2 | 0].
  t.kf.measurementMatrix = cv::Mat::zeros(2, 4, CV_32F);
  t.kf.measurementMatrix.at<float>(0, 0) = 1.0f;
  t.kf.measurementMatrix.at<float>(1, 1) = 1.0f;

  // Process noise Q (4x4 diag). Use process_noise_std^2 on all entries;
  // keep simple for BFMC scale.
  const float q = cfg_.process_noise_std * cfg_.process_noise_std;
  cv::setIdentity(t.kf.processNoiseCov, cv::Scalar::all(q));

  // Measurement noise R (2x2 diag).
  const float r = cfg_.measurement_noise_base * cfg_.measurement_noise_base;
  cv::setIdentity(t.kf.measurementNoiseCov, cv::Scalar::all(r));

  // Initial covariance (4x4 diag).
  cv::setIdentity(t.kf.errorCovPost, cv::Scalar::all(1.0f));

  // Initial state.
  t.kf.statePost.at<float>(0) = det.x;
  t.kf.statePost.at<float>(1) = det.y;
  t.kf.statePost.at<float>(2) = 0.0f;
  t.kf.statePost.at<float>(3) = 0.0f;
}

void SimpleTracker::predict_all(double dt)
{
  // Clamp dt to avoid huge jumps on first frame or restart.
  if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0) {
    dt = 0.033;  // ~30 Hz default.
  }
  const float dt_f = static_cast<float>(dt);

  for (auto & t : tracks_) {
    if (!t.track_velocity) {
      continue;
    }
    t.kf.transitionMatrix.at<float>(0, 2) = dt_f;
    t.kf.transitionMatrix.at<float>(1, 3) = dt_f;
    t.kf.predict();
    t.misses_since_update++;
  }
}

std::vector<std::pair<int, int>> SimpleTracker::associate(
  const std::vector<TrackDetection> & detections)
{
  std::vector<std::pair<int, int>> matched;
  std::vector<bool> det_used(detections.size(), false);
  std::vector<bool> track_used(tracks_.size(), false);

  if (tracks_.empty() || detections.empty()) {
    return matched;
  }

  // Greedy: iterate tracks in descending cumulative_confidence order so that
  // established tracks claim detections first.
  std::vector<int> order(tracks_.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [this](int a, int b) {
    return tracks_[a].cumulative_confidence > tracks_[b].cumulative_confidence;
  });

  for (const int ti : order) {
    if (track_used[ti]) {
      continue;
    }
    const Track & tr = tracks_[ti];

    const auto cls_it = cfg_.class_params.find(tr.class_id);
    if (cls_it == cfg_.class_params.end()) {
      continue;
    }
    const float radius = cls_it->second.association_radius_m;

    float best_dist = radius + 1.0f;  // init beyond gate.
    int   best_det  = -1;

    for (size_t di = 0; di < detections.size(); ++di) {
      if (det_used[di]) {
        continue;
      }
      const TrackDetection & d = detections[di];
      if (d.class_id != tr.class_id) {
        continue;
      }

      // Outlier rejection against last raw measurement.
      if (tr.hits > 0) {
        const float jump = std::hypot(d.x - tr.last_raw_x, d.y - tr.last_raw_y);
        if (jump > cfg_.max_jump_per_frame_m) {
          continue;
        }
      }

      // Distance to predicted state.
      const float dx = d.x - tr.px();
      const float dy = d.y - tr.py();
      const float dist = std::hypot(dx, dy);

      if (dist < best_dist) {
        best_dist = dist;
        best_det = static_cast<int>(di);
      }
    }

    if (best_det >= 0) {
      matched.push_back({ti, best_det});
      det_used[best_det] = true;
      track_used[ti] = true;
    }
  }

  return matched;
}

void SimpleTracker::update_matched(
  const std::vector<std::pair<int, int>> & matched,
  const std::vector<TrackDetection> & detections)
{
  for (const auto & pair : matched) {
    const int ti = pair.first;
    const int di = pair.second;
    Track & t = tracks_[ti];
    const TrackDetection & d = detections[di];

    // Range-dependent measurement noise.
    const float range = std::hypot(d.x, d.y);
    const float std_r = measurement_noise_std(range);
    cv::setIdentity(t.kf.measurementNoiseCov, cv::Scalar::all(std_r * std_r));

    cv::Mat meas = (cv::Mat_<float>(2, 1) << d.x, d.y);
    t.kf.correct(meas);

    t.hits += 1;
    t.misses_since_update = 0;
    t.last_confidence = d.confidence;
    t.last_raw_x = d.x;
    t.last_raw_y = d.y;
    t.last_seen = last_stamp_;

    const auto cls_it = cfg_.class_params.find(t.class_id);
    const float conf_max =
      (cls_it != cfg_.class_params.end())
        ? cls_it->second.cumulative_conf_max
        : 5.0f;
    t.cumulative_confidence =
      std::min(conf_max, t.cumulative_confidence + d.confidence);
  }
}

void SimpleTracker::create_new_tracks(
  const std::vector<bool> & det_matched,
  const std::vector<TrackDetection> & detections)
{
  for (size_t di = 0; di < detections.size(); ++di) {
    if (det_matched[di]) {
      continue;
    }
    const TrackDetection & d = detections[di];

    const auto cls_it = cfg_.class_params.find(d.class_id);
    if (cls_it == cfg_.class_params.end()) {
      continue;  // class not tracked.
    }
    const ClassParams & cls = cls_it->second;

    Track t;
    t.id = next_id_++;
    t.class_id = d.class_id;
    t.track_velocity = cls.track_velocity;
    t.box_x = cls.box_size_x;
    t.box_y = cls.box_size_y;
    t.box_z = cls.box_size_z;

    init_kalman(t, d);

    t.hits = 1;
    t.misses_since_update = 0;
    t.last_confidence = d.confidence;
    t.cumulative_confidence = d.confidence;
    t.last_raw_x = d.x;
    t.last_raw_y = d.y;
    t.first_seen = last_stamp_;
    t.last_seen = last_stamp_;

    tracks_.push_back(std::move(t));
  }
}

void SimpleTracker::drop_stale()
{
  tracks_.erase(
    std::remove_if(
      tracks_.begin(),
      tracks_.end(),
      [this](const Track & t) {
        const auto it = cfg_.class_params.find(t.class_id);
        const int max_miss =
          (it != cfg_.class_params.end())
            ? it->second.max_misses_before_drop
            : 10;
        return t.misses_since_update >= max_miss;
      }),
    tracks_.end());
}

void SimpleTracker::update(
  const std::vector<TrackDetection> & detections,
  const rclcpp::Time & stamp)
{
  double dt = 0.0;
  if (has_last_stamp_) {
    dt = (stamp - last_stamp_).seconds();
  }

  predict_all(dt);

  const auto matched = associate(detections);

  std::vector<bool> det_matched(detections.size(), false);
  for (const auto & pr : matched) {
    det_matched[pr.second] = true;
  }

  update_matched(matched, detections);
  create_new_tracks(det_matched, detections);
  drop_stale();

  last_stamp_ = stamp;
  has_last_stamp_ = true;
}

}  // namespace perception_2
