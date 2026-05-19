#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <seame_msgs/msg/longitudinal_command.hpp>
#include <seame_msgs/msg/obstacle_state.hpp>
#include <seame_msgs/msg/zone_states.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/int8_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

namespace perception_2
{
namespace
{

constexpr double kNsPerSec = 1e9;
constexpr int8_t kParkingSlotUnknown = 0;
constexpr int8_t kParkingSlotOccupied = 1;
constexpr int8_t kParkingSlotFree = 2;

struct PathPoint
{
  double x = 0.0;
  double y = 0.0;
  double s = 0.0;
};

struct Projection
{
  double s = 0.0;
  double d = 0.0;
  double distance = 0.0;
  int segment = -1;
};

struct PathSample
{
  double x = 0.0;
  double y = 0.0;
  double nx = 0.0;
  double ny = 0.0;
};

struct Pose2d
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  rclcpp::Time stamp;
};

struct Box2d
{
  double x_min = 0.0;
  double y_min = 0.0;
  double x_max = 0.0;
  double y_max = 0.0;

  bool contains(double x, double y, double margin_x = 0.0, double margin_y = 0.0) const
  {
    const double min_x = std::min(x_min, x_max) - margin_x;
    const double max_x = std::max(x_min, x_max) + margin_x;
    const double min_y = std::min(y_min, y_max) - margin_y;
    const double max_y = std::max(y_min, y_max) + margin_y;
    return min_x <= x && x <= max_x && min_y <= y && y <= max_y;
  }
};

struct Detection
{
  int class_id = -1;
  double score = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double width = 0.0;
  double length = 0.0;
  std::string frame_id;
};

struct LockedVehicle
{
  bool active = false;
  bool confirmed = false;
  bool stop_candidate = false;
  int track_id = -1;
  int seen_count = 0;
  double confidence = 0.0;
  double x_local = 0.0;
  double y_local = 0.0;
  double z_local = 0.0;
  double range_m = 0.0;
  double s_obs = 0.0;
  double d_obs = 0.0;
  double width_est = 0.0;
  double length_est = 0.0;
  int64_t last_seen_ns = 0;
};

struct EventCandidate
{
  int class_id = -1;
  std::string label;
  double x_bl = 0.0;
  double y_bl = 0.0;
};

struct PathSignature
{
  bool valid = false;
  size_t count = 0;
  uint64_t hash = 1469598103934665603ULL;
};

bool sameSignature(const PathSignature & a, const PathSignature & b)
{
  return a.valid && b.valid && a.count == b.count && a.hash == b.hash;
}

void hashCombine(uint64_t * hash, int64_t value)
{
  uint64_t v = static_cast<uint64_t>(value);
  for (int i = 0; i < 8; ++i) {
    *hash ^= (v & 0xffU);
    *hash *= 1099511628211ULL;
    v >>= 8;
  }
}

int64_t stampToNs(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}

double yawFromPose(const geometry_msgs::msg::Pose & pose)
{
  const auto & q = pose.orientation;
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

std::pair<double, double> transformBlToMap(double x_bl, double y_bl, const Pose2d & pose)
{
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  return {pose.x + c * x_bl - s * y_bl, pose.y + s * x_bl + c * y_bl};
}

double dist2(double ax, double ay, double bx, double by)
{
  const double dx = ax - bx;
  const double dy = ay - by;
  return dx * dx + dy * dy;
}

bool classIdFromString(const std::string & value, int * out)
{
  try {
    size_t idx = 0;
    const int parsed = std::stoi(value, &idx);
    if (idx != value.size()) {
      return false;
    }
    *out = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

std::string className(int class_id)
{
  // 신 YOLO 모델 14 클래스. CUSTOM_CLASS_NAMES (Python) 와 동일 순서.
  static const std::vector<std::string> names = {
    "ONEWAY", "HIGHWAYENTRANCE", "STOPSIGN", "ROUNDABOUT", "PARK", "CROSSWALK",
    "NOENTRY", "HIGHWAYEXIT", "PRIORITY", "PEDESTRIAN", "CAR",
    "RED_LIGHT", "YELLOW_LIGHT", "GREEN_LIGHT"};
  if (0 <= class_id && class_id < static_cast<int>(names.size())) {
    return names[static_cast<size_t>(class_id)];
  }
  return "class_" + std::to_string(class_id);
}

bool hostIsBigEndian()
{
  const uint16_t value = 0x0102;
  return *reinterpret_cast<const uint8_t *>(&value) == 0x01;
}

template<typename T>
T readScalar(const uint8_t * data, bool source_big_endian)
{
  std::array<uint8_t, sizeof(T)> bytes{};
  if (source_big_endian == hostIsBigEndian()) {
    std::memcpy(bytes.data(), data, sizeof(T));
  } else {
    for (size_t i = 0; i < sizeof(T); ++i) {
      bytes[i] = data[sizeof(T) - 1 - i];
    }
  }
  T out{};
  std::memcpy(&out, bytes.data(), sizeof(T));
  return out;
}

std::vector<Box2d> boxesFromFlat(const std::vector<double> & flat)
{
  std::vector<Box2d> boxes;
  for (size_t i = 0; i + 3 < flat.size(); i += 4) {
    boxes.push_back(Box2d{flat[i], flat[i + 1], flat[i + 2], flat[i + 3]});
  }
  return boxes;
}

std::vector<Box2d> boxesFromString(const std::string & value)
{
  static const std::regex number_re(R"([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)");
  std::vector<double> nums;
  for (std::sregex_iterator it(value.begin(), value.end(), number_re), end; it != end; ++it) {
    nums.push_back(std::stod(it->str()));
  }
  return boxesFromFlat(nums);
}

}  // namespace

class ObstacleRoiFilterCpp : public rclcpp::Node
{
public:
  explicit ObstacleRoiFilterCpp(const rclcpp::NodeOptions & options)
  : Node("obstacle_roi_filter", options)
  {
    loadParams();
    setupRos();
    RCLCPP_INFO(get_logger(), "obstacle_roi_filter C++ node started");
  }

private:
  template<typename T>
  T param(const std::string & name, const T & default_value)
  {
    if (!has_parameter(name)) {
      return declare_parameter<T>(name, default_value);
    }
    T value = default_value;
    if (!get_parameter(name, value)) {
      return default_value;
    }
    return value;
  }

  std::unordered_set<int> intSetParam(const std::string & name, const std::vector<int64_t> & defaults)
  {
    const auto values = param<std::vector<int64_t>>(name, defaults);
    std::unordered_set<int> out;
    for (const auto v : values) {
      out.insert(static_cast<int>(v));
    }
    return out;
  }

  void loadParams()
  {
    detections_topic_ = param<std::string>("detections_topic", "/yolo/detections");
    longitudinal_cmd_topic_ = param<std::string>("longitudinal_cmd_topic", "/longitudinal_cmd");
    path_topic_ = param<std::string>("blocking_reference_path_topic", "/control_path");
    pf_pose_topic_ = param<std::string>("pf_pose_topic", "/global_pose");
    traffic_color_topic_ = param<std::string>("traffic_color_topic", "/traffic_color_nearest");
    stopline_points_topic_ = param<std::string>("stopline_points_topic", "/stopline_points_base");
    zone_states_topic_ = param<std::string>("zone_states_topic", "/zone_states");
    detection_event_topic_ = param<std::string>("detection_event_topic", "/obstacle_roi/event_xy");
    locked_obstacle_state_topic_ =
      param<std::string>("locked_obstacle_state_topic", "/planning/locked_obstacle_state");
    parking_sign_topic_ = param<std::string>("parking_sign_topic", "/parking/sign");
    parking_mode_enter_topic_ = param<std::string>("parking_mode_enter_topic", "/parking/mode_enter");
    parking_mode_exit_topic_ = param<std::string>("parking_mode_exit_topic", "/parking/mode_exit");
    parking_slot_occupancy_topic_ =
      param<std::string>("parking_slot_occupancy_topic", "/parking/slot_occupancy");
    parking_target_slot_topic_ = param<std::string>("parking_target_slot_topic", "/parking/target_slot");
    locked_obstacle_marker_topic_ =
      param<std::string>("locked_obstacle_marker_topic", "/locked_obstacle_markers");
    car_blocking_window_marker_topic_ =
      param<std::string>("car_blocking_window_marker_topic", "/car_blocking_window_markers");
    parking_slot_marker_topic_ = param<std::string>("parking_slot_marker_topic", "/parking/slot_markers");

    publish_detection_event_topic_ = param<bool>("publish_detection_event_topic", true);
    publish_locked_obstacle_markers_ = param<bool>("publish_locked_obstacle_markers", false);
    publish_car_blocking_window_markers_ = param<bool>("publish_car_blocking_window_markers", false);
    publish_parking_slot_markers_ = param<bool>("publish_parking_slot_markers", false);
    locked_marker_use_fixed_box_ = param<bool>("locked_marker_use_fixed_box", true);
    use_path_roi_ = param<bool>("use_path_roi", true);
    near_path_enabled_ = param<bool>("near_path_enabled", true);
    lights_stop_enabled_ = param<bool>("lights_stop_enabled", true);
    car_follow_enabled_ = param<bool>("car_follow_enabled", true);
    parking_slot_occupancy_enabled_ = param<bool>("parking_slot_occupancy_enabled", false);
    car_require_forward_detection_ = param<bool>("car_require_forward_detection", true);
    parking_sign_rearm_on_miss_ = param<bool>("parking_sign_rearm_on_miss", false);
    projection_strict_path_order_ = param<bool>("projection_strict_path_order", true);
    projection_allow_unseeded_full_search_ = param<bool>("projection_allow_unseeded_full_search", false);
    use_path_sign_roi_ = param<bool>("use_path_sign_roi", false);
    stop_sign_use_stopline_stop_ = param<bool>("stop_sign_use_stopline_stop", false);
    traffic_light_use_stopline_stop_ = param<bool>("traffic_light_use_stopline_stop", false);
    blocking_vehicle_stop_outside_zone_enabled_ =
      param<bool>("blocking_vehicle_stop_outside_zone_enabled", false);

    publish_rate_hz_ = std::max(1.0, param<double>("publish_rate_hz", 20.0));
    detections_timeout_sec_ = param<double>("detections_timeout_sec", 0.8);
    pose_sync_tolerance_sec_ = param<double>("pose_sync_tolerance_sec", 0.15);
    pose_buffer_sec_ = param<double>("pose_buffer_sec", 2.0);
    zone_states_timeout_sec_ = param<double>("zone_states_timeout_sec", 0.5);
    locked_marker_box_length_m_ = param<double>("locked_marker_box_length_m", 0.37);
    locked_marker_box_width_m_ = param<double>("locked_marker_box_width_m", 0.20);
    locked_marker_box_height_m_ = param<double>("locked_marker_box_height_m", 0.18);
    car_blocking_window_lifetime_sec_ = param<double>("car_blocking_window_lifetime_sec", 0.40);
    car_blocking_window_ds_ = std::max(0.02, param<double>("car_blocking_window_ds", 0.05));

    lane_width_m_ = param<double>("lane_width_m", 0.35);
    roi_margin_m_ = param<double>("roi_margin_m", -0.03);
    path_stop_roi_margin_m_ = param<double>("path_stop_roi_margin_m", 0.08);
    s_min_ = param<double>("s_min", 0.15);
    s_max_ = param<double>("s_max", 1.4);
    path_stop_s_max_ = param<double>("path_stop_s_max", 0.8);
    search_window_ = param<int64_t>("search_window", 200);
    resample_ds_ = std::max(0.01, param<double>("resample_ds", 0.05));
    projection_ego_x_bl_ = param<double>("projection_ego_x_bl", 0.0);
    projection_ego_y_bl_ = param<double>("projection_ego_y_bl", 0.0);
    projection_initial_search_max_s_ = param<double>("projection_initial_search_max_s", 2.0);
    projection_stale_recovery_back_m_ = param<double>("projection_stale_recovery_back_m", 0.3);
    projection_stale_recovery_forward_m_ = param<double>("projection_stale_recovery_forward_m", 1.2);
    projection_seed_stale_timeout_sec_ = param<double>("projection_seed_stale_timeout_sec", 1.0);
    projection_max_index_advance_per_cycle_ =
      static_cast<int>(param<int64_t>("projection_max_index_advance_per_cycle", 12));
    projection_max_index_backtrack_per_cycle_ =
      static_cast<int>(param<int64_t>("projection_max_index_backtrack_per_cycle", 4));

    sign_roi_x_m_ = param<double>("sign_roi_x_m", 0.5);
    stop_sign_roi_x_m_ = param<double>("stop_sign_roi_x_m", sign_roi_x_m_);
    highway_enter_roi_x_m_ = param<double>("highway_enter_roi_x_m", sign_roi_x_m_);
    highway_exit_roi_x_m_ = param<double>("highway_exit_roi_x_m", sign_roi_x_m_);
    generic_sign_roi_x_m_ = param<double>("generic_sign_roi_x_m", sign_roi_x_m_);
    lights_roi_x_m_ = param<double>("lights_roi_x_m", 0.6);
    sign_roi_y_m_ = param<double>("sign_roi_y_m", 1.4);
    park_sign_roi_x_m_ = param<double>("park_sign_roi_x_m", 1.0);
    park_sign_roi_y_m_ = param<double>("park_sign_roi_y_m", 1.4);
    crosswalk_sign_roi_x_m_ = param<double>("crosswalk_sign_roi_x_m", 1.0);
    crosswalk_sign_roi_y_m_ = param<double>("crosswalk_sign_roi_y_m", 1.4);
    crosswalk_release_margin_m_ = param<double>("crosswalk_release_margin_m", 1.0);
    crosswalk_fallback_distance_m_ = param<double>("crosswalk_fallback_distance_m", 1.2);
    parking_zone_target_speed_ = param<double>("parking_zone_target_speed", 20.0);
    parking_zone_exit_reset_sec_ = param<double>("parking_zone_exit_reset_sec", 2.0);
    crosswalk_zone_boxes_ = boxesFromString(param<std::string>("crosswalk_zone_boxes", ""));
    parking_sign_zone_boxes_ = boxesFromString(param<std::string>("parking_sign_zone_boxes", ""));
    stop_sign_detection_s_max_m_ = param<double>("stop_sign_detection_s_max_m", stop_sign_roi_x_m_);
    traffic_light_detection_s_max_m_ = param<double>("traffic_light_detection_s_max_m", lights_roi_x_m_);
    parking_sign_detection_s_max_m_ = param<double>("parking_sign_detection_s_max_m", park_sign_roi_x_m_);
    crosswalk_sign_detection_s_max_m_ =
      param<double>("crosswalk_sign_detection_s_max_m", crosswalk_sign_roi_x_m_);
    highway_enter_sign_detection_s_max_m_ =
      param<double>("highway_enter_sign_detection_s_max_m", highway_enter_roi_x_m_);
    highway_exit_sign_detection_s_max_m_ =
      param<double>("highway_exit_sign_detection_s_max_m", highway_exit_roi_x_m_);
    generic_sign_detection_s_max_m_ = param<double>("generic_sign_detection_s_max_m", generic_sign_roi_x_m_);
    sign_event_s_max_m_ = param<double>("sign_event_s_max_m", 0.0);
    sign_detection_d_half_m_ = param<double>("sign_detection_d_half_m", 0.5 * sign_roi_y_m_);
    stop_sign_slowdown_start_s_m_ = param<double>("stop_sign_slowdown_start_s_m", stop_sign_detection_s_max_m_);
    stop_sign_stop_s_m_ = param<double>("stop_sign_stop_s_m", 0.7);
    stop_sign_slowdown_start_x_m_ = param<double>("stop_sign_slowdown_start_x_m", stop_sign_roi_x_m_);
    stop_sign_stop_x_m_ = param<double>("stop_sign_stop_x_m", 0.7);
    stopline_stop_x_m_ = param<double>("stopline_stop_x_m", 0.6);
    stopline_min_x_m_ = param<double>("stopline_min_x_m", 0.05);
    stopline_max_x_m_ = param<double>("stopline_max_x_m", 1.5);
    stopline_y_half_m_ = param<double>("stopline_y_half_m", 0.28);
    stopline_stale_timeout_sec_ = param<double>("stopline_stale_timeout_sec", 0.20);
    stopline_confirm_frames_ = static_cast<int>(param<int64_t>("stopline_confirm_frames", 1));
    stop_sign_pending_timeout_sec_ = param<double>("stop_sign_pending_timeout_sec", 5.0);
    stop_sign_slowdown_target_speed_ = param<double>("stop_sign_slowdown_target_speed", 15.0);
    traffic_light_stop_s_m_ = param<double>("traffic_light_stop_s_m", 0.65);
    traffic_light_slowdown_start_s_m_ = param<double>("traffic_light_slowdown_start_s_m", 1.0);
    traffic_light_stop_hold_sec_ = param<double>("traffic_light_stop_hold_sec", 0.3);
    traffic_light_pending_timeout_sec_ = param<double>("traffic_light_pending_timeout_sec", 5.0);
    traffic_light_stopline_confirm_frames_ =
      static_cast<int>(param<int64_t>("traffic_light_stopline_confirm_frames", 1));
    traffic_light_slowdown_target_speed_ = param<double>("traffic_light_slowdown_target_speed", 15.0);
    blocking_suppress_after_lane_change_sec_ = param<double>("blocking_suppress_after_lane_change_sec", 8.0);

    // 신 YOLO 모델: PEDESTRIAN=9, CAR=10, RED=11, YELLOW=12, GREEN=13
    lane_change_class_ids_ = intSetParam("lane_change_class_ids", {10});
    lights_class_ids_ = intSetParam("lights_class_ids", {11, 12, 13});
    stop_class_ids_ = intSetParam("stop_class_ids", {2});
    highway_enter_class_ids_ = intSetParam("highway_enter_class_ids", {1});
    highway_exit_class_ids_ = intSetParam("highway_exit_class_ids", {7});
    crosswalk_class_ids_ = intSetParam("crosswalk_class_ids", {5});
    path_stop_class_ids_ = intSetParam("path_stop_class_ids", {9});
    park_class_ids_ = intSetParam("park_class_ids", {4});
    traffic_light_stop_colors_ = intSetParam("traffic_light_stop_colors", {0, 1});
    // 신 YOLO 모델 class id 기반 stop 결정 (RED=11, YELLOW=12 slowdown, GREEN=13 release).
    // traffic_light_stop_colors_ 는 deprecated (외부 /traffic_color_nearest 호환용).
    traffic_light_stop_class_ids_ =
      intSetParam("traffic_light_stop_class_ids", {11});
    traffic_light_slowdown_class_ids_ =
      intSetParam("traffic_light_slowdown_class_ids", {11, 12});
    traffic_light_green_class_ids_ =
      intSetParam("traffic_light_green_class_ids", {13});

    car_class_id_ = static_cast<int>(param<int64_t>("car_class_id", 10));
    car_min_score_ = param<double>("car_min_score", 0.6);
    car_box_length_m_ = param<double>("car_box_length_m", 0.40);
    car_box_width_m_ = param<double>("car_box_width_m", 0.20);
    car_box_height_m_ = param<double>("car_box_height_m", 0.18);
    car_max_projection_distance_m_ = param<double>("car_max_projection_distance_m", 0.5);
    car_max_range_m_ = param<double>("car_max_range_m", 1.6);
    car_min_s_ahead_m_ = param<double>("car_min_s_ahead_m", 0.15);
    car_blocking_s_max_m_ = param<double>("car_blocking_s_max_m", 1.2);
    car_stop_s_max_m_ = param<double>("car_stop_s_max_m", 0.6);
    car_min_forward_x_m_ = param<double>("car_min_forward_x_m", 0.05);
    car_current_lane_half_width_m_ = param<double>("car_current_lane_half_width_m", 0.12);
    car_width_overlap_margin_m_ = param<double>("car_width_overlap_margin_m", 0.02);
    car_min_lane_overlap_m_ = param<double>("car_min_lane_overlap_m", 0.0);
    car_blocking_confirm_frames_ =
      static_cast<int>(param<int64_t>("car_blocking_confirm_frames", 3));
    obstacle_hold_sec_ = param<double>("obstacle_hold_sec", 1.0);
    blocking_count_hold_sec_ = param<double>("blocking_count_hold_sec", 0.4);

    stop_confirm_frames_ = static_cast<int>(param<int64_t>("stop_confirm_frames", 3));
    pedestrian_confirm_frames_ = static_cast<int>(param<int64_t>("pedestrian_confirm_frames", 3));
    crosswalk_confirm_frames_ = static_cast<int>(param<int64_t>("crosswalk_confirm_frames", 3));
    parking_sign_confirm_frames_ = static_cast<int>(param<int64_t>("parking_sign_confirm_frames", 3));
    stop_hold_sec_ = param<double>("stop_hold_sec", 3.0);
    stop_cooldown_sec_ = param<double>("stop_cooldown_sec", 4.0);
    pedestrian_hold_sec_ = param<double>("pedestrian_hold_sec", 2.0);
    crosswalk_max_hold_sec_ = param<double>("crosswalk_max_hold_sec", 5.0);
    lane_change_max_hold_sec_ = param<double>("lane_change_max_hold_sec", 7.0);

    cruise_target_speed_ = param<double>("cruise_target_speed", 35.0);
    crosswalk_target_speed_ = param<double>("crosswalk_target_speed", 20.0);
    highway_target_speed_ = param<double>("highway_target_speed", 45.0);
    follow_target_speed_ = param<double>("follow_target_speed", 20.0);

    detection_event_min_confirm_frames_ =
      static_cast<int>(param<int64_t>("detection_event_min_confirm_frames", 3));
    detection_event_cooldown_sec_ = param<double>("detection_event_cooldown_sec", 6.0);
    detection_event_pos_quant_m_ = std::max(0.01, param<double>("detection_event_pos_quant_m", 0.18));
    detection_event_neighbor_cells_ =
      static_cast<int>(param<int64_t>("detection_event_neighbor_cells", 1));

    parking_slot_min_score_ = param<double>("parking_slot_min_score", 0.6);
    parking_slot_max_range_m_ = param<double>("parking_slot_max_range_m", 2.0);
    parking_slot_occupied_confirm_frames_ =
      static_cast<int>(param<int64_t>("parking_slot_occupied_confirm_frames", 3));
    parking_slot_free_confirm_frames_ =
      static_cast<int>(param<int64_t>("parking_slot_free_confirm_frames", 3));
    parking_slot_observation_window_m_ = param<double>("parking_slot_observation_window_m", 1.0);
    parking_slot_box_margin_x_m_ = param<double>("parking_slot_box_margin_x_m", -0.05);
    parking_slot_box_margin_y_m_ = param<double>("parking_slot_box_margin_y_m", 0.05);
    parking_target_slot_min_ahead_m_ = param<double>("parking_target_slot_min_ahead_m", 0.0);
    parking_slot_boxes_ = boxesFromFlat(param<std::vector<double>>("parking_slot_boxes", {}));
    parking_slot_state_.assign(parking_slot_boxes_.size(), kParkingSlotUnknown);
    parking_slot_occ_counts_.assign(parking_slot_boxes_.size(), 0);
    parking_slot_free_counts_.assign(parking_slot_boxes_.size(), 0);
    parking_zone_static_event_sent_.assign(parking_slot_boxes_.size(), false);

    original_lane_reference_path_topic_ =
      param<std::string>("original_lane_reference_path_topic", "/global_path");
    patch_return_phase_topic_ =
      param<std::string>("patch_return_phase_topic", "/planning/patch_return_phase");
    patch_return_blocked_topic_ =
      param<std::string>("patch_return_blocked_topic", "/planning/patch_return_blocked");
    patch_return_phase_timeout_sec_ =
      param<double>("patch_return_phase_timeout_sec", 0.8);
    return_original_lane_stop_enabled_ =
      param<bool>("return_original_lane_stop_enabled", true);
    return_original_lane_stop_s_min_m_ =
      param<double>("return_original_lane_stop_s_min_m", 0.05);
    return_original_lane_stop_s_max_m_ =
      param<double>("return_original_lane_stop_s_max_m", 1.6);
    return_original_lane_half_width_m_ =
      param<double>("return_original_lane_half_width_m", 0.18);
    return_original_lane_min_overlap_m_ =
      param<double>("return_original_lane_min_overlap_m", 0.08);
    return_original_lane_stop_confirm_frames_ =
      static_cast<int>(param<int64_t>("return_original_lane_stop_confirm_frames", 2));
    return_original_lane_clear_confirm_frames_ =
      static_cast<int>(param<int64_t>("return_original_lane_clear_confirm_frames", 3));
  }

  void setupRos()
  {
    using std::placeholders::_1;

    const auto sensor_qos = rclcpp::SensorDataQoS();
    const auto low_latency_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    detections_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      detections_topic_, sensor_qos, std::bind(&ObstacleRoiFilterCpp::onDetections, this, _1));

    if (!path_topic_.empty()) {
      path_sub_ = create_subscription<nav_msgs::msg::Path>(
        path_topic_, rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&ObstacleRoiFilterCpp::onPath, this, _1));
    }

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      pf_pose_topic_, low_latency_qos, std::bind(&ObstacleRoiFilterCpp::onPose, this, _1));

    if (!traffic_color_topic_.empty()) {
      traffic_color_sub_ = create_subscription<std_msgs::msg::Int32>(
        traffic_color_topic_, low_latency_qos, std::bind(&ObstacleRoiFilterCpp::onTrafficColor, this, _1));
    }

    if ((stop_sign_use_stopline_stop_ || traffic_light_use_stopline_stop_) && !stopline_points_topic_.empty()) {
      stopline_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        stopline_points_topic_, sensor_qos, std::bind(&ObstacleRoiFilterCpp::onStoplinePoints, this, _1));
    }

    zone_states_sub_ = create_subscription<seame_msgs::msg::ZoneStates>(
      zone_states_topic_, rclcpp::QoS(10), std::bind(&ObstacleRoiFilterCpp::onZoneStates, this, _1));

    if (return_original_lane_stop_enabled_ && !original_lane_reference_path_topic_.empty()) {
      original_lane_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        original_lane_reference_path_topic_, rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&ObstacleRoiFilterCpp::onOriginalLanePath, this, _1));
    }
    if (return_original_lane_stop_enabled_ && !patch_return_phase_topic_.empty()) {
      patch_return_phase_sub_ = create_subscription<std_msgs::msg::Bool>(
        patch_return_phase_topic_, rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&ObstacleRoiFilterCpp::onPatchReturnPhase, this, _1));
    }
    if (return_original_lane_stop_enabled_ && !patch_return_blocked_topic_.empty()) {
      patch_return_blocked_pub_ = create_publisher<std_msgs::msg::Bool>(
        patch_return_blocked_topic_, low_latency_qos);
    }

    parking_enter_sub_ = create_subscription<std_msgs::msg::Bool>(
      parking_mode_enter_topic_, rclcpp::QoS(10), [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
          if (parking_mode_active_) {
            return;
          }
          parking_mode_active_ = true;
          prepareParkingModeEntry();
        }
      });

    parking_exit_sub_ = create_subscription<std_msgs::msg::Bool>(
      parking_mode_exit_topic_, rclcpp::QoS(10), [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
          if (!parking_mode_active_) {
            return;
          }
          parking_mode_active_ = false;
          target_slot_published_ = false;
          target_slot_id_ = 0;
          latest_target_slot_ = 0;
        }
      });

    longitudinal_cmd_pub_ =
      create_publisher<seame_msgs::msg::LongitudinalCommand>(longitudinal_cmd_topic_, low_latency_qos);

    if (publish_detection_event_topic_) {
      detection_event_pub_ = create_publisher<std_msgs::msg::String>(detection_event_topic_, low_latency_qos);
    }

    locked_obstacle_state_pub_ =
      create_publisher<seame_msgs::msg::ObstacleState>(locked_obstacle_state_topic_, rclcpp::QoS(10));

    parking_sign_pub_ = create_publisher<std_msgs::msg::Bool>(
      parking_sign_topic_, rclcpp::QoS(1).reliable().transient_local());

    parking_slot_occupancy_pub_ =
      create_publisher<std_msgs::msg::Int8MultiArray>(parking_slot_occupancy_topic_, rclcpp::QoS(10));
    parking_target_slot_pub_ = create_publisher<std_msgs::msg::Int8>(
      parking_target_slot_topic_, rclcpp::QoS(1).reliable().transient_local());
    if (publish_locked_obstacle_markers_) {
      locked_obstacle_marker_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(locked_obstacle_marker_topic_, rclcpp::QoS(10));
    }
    if (publish_car_blocking_window_markers_) {
      car_blocking_window_marker_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(car_blocking_window_marker_topic_, rclcpp::QoS(10));
    }
    if (publish_parking_slot_markers_) {
      parking_slot_marker_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(parking_slot_marker_topic_, rclcpp::QoS(10));
    }

    const auto timer_period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    state_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
      std::bind(&ObstacleRoiFilterCpp::publishState, this));
  }

  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    std::vector<PathPoint> raw;
    raw.reserve(msg->poses.size());
    PathSignature signature;
    signature.valid = true;
    double accum_s = 0.0;
    for (size_t i = 0; i < msg->poses.size(); ++i) {
      const double x = msg->poses[i].pose.position.x;
      const double y = msg->poses[i].pose.position.y;
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      if (!raw.empty()) {
        accum_s += std::sqrt(dist2(raw.back().x, raw.back().y, x, y));
      }
      raw.push_back(PathPoint{x, y, accum_s});
      signature.count += 1;
      hashCombine(&signature.hash, static_cast<int64_t>(std::llround(x * 10000.0)));
      hashCombine(&signature.hash, static_cast<int64_t>(std::llround(y * 10000.0)));
    }

    if (raw.size() < 2) {
      path_.clear();
      last_path_signature_ = PathSignature{};
      last_ego_seg_.reset();
      return;
    }

    hashCombine(&signature.hash, static_cast<int64_t>(std::llround(accum_s * 10000.0)));
    if (sameSignature(signature, last_path_signature_)) {
      return;
    }
    const bool first_path = !last_path_signature_.valid;
    const bool size_changed = !first_path && signature.count != last_path_signature_.count;
    last_path_signature_ = signature;

    path_.clear();
    path_.push_back(raw.front());
    double next_s = resample_ds_;
    for (size_t i = 0; i + 1 < raw.size(); ++i) {
      const auto & a = raw[i];
      const auto & b = raw[i + 1];
      const double seg_len = b.s - a.s;
      if (seg_len <= 1e-6) {
        continue;
      }
      while (next_s < b.s) {
        const double t = (next_s - a.s) / seg_len;
        path_.push_back(PathPoint{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, next_s});
        next_s += resample_ds_;
      }
    }
    path_.push_back(raw.back());

    if (first_path || size_changed) {
      last_ego_seg_.reset();
      last_ego_s_.reset();
      last_ego_projection_ns_ = 0;
      return;
    }
    if (last_ego_seg_.has_value()) {
      const int max_seg = std::max(0, static_cast<int>(path_.size()) - 2);
      if (*last_ego_seg_ > max_seg) {
        last_ego_seg_ = max_seg;
      }
    }
  }

  void onOriginalLanePath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    std::vector<PathPoint> raw;
    raw.reserve(msg->poses.size());
    double accum_s = 0.0;
    for (size_t i = 0; i < msg->poses.size(); ++i) {
      const double x = msg->poses[i].pose.position.x;
      const double y = msg->poses[i].pose.position.y;
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      if (!raw.empty()) {
        accum_s += std::sqrt(dist2(raw.back().x, raw.back().y, x, y));
      }
      raw.push_back(PathPoint{x, y, accum_s});
    }
    if (raw.size() < 2) {
      original_lane_path_.clear();
      last_original_lane_seg_.reset();
      return;
    }
    original_lane_path_.clear();
    original_lane_path_.push_back(raw.front());
    double next_s = resample_ds_;
    for (size_t i = 0; i + 1 < raw.size(); ++i) {
      const auto & a = raw[i];
      const auto & b = raw[i + 1];
      const double seg_len = b.s - a.s;
      if (seg_len <= 1e-6) {
        continue;
      }
      while (next_s < b.s) {
        const double t = (next_s - a.s) / seg_len;
        original_lane_path_.push_back(
          PathPoint{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, next_s});
        next_s += resample_ds_;
      }
    }
    original_lane_path_.push_back(raw.back());
    last_original_lane_seg_.reset();
  }

  void onPatchReturnPhase(const std_msgs::msg::Bool::SharedPtr msg)
  {
    patch_return_phase_active_ = bool(msg->data);
    patch_return_phase_ns_ = now().nanoseconds();
  }

  void onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    Pose2d pose;
    pose.x = msg->pose.position.x;
    pose.y = msg->pose.position.y;
    pose.yaw = yawFromPose(msg->pose);
    pose.stamp = rclcpp::Time(msg->header.stamp);
    if (pose.stamp.nanoseconds() == 0) {
      pose.stamp = now();
    }
    latest_pose_ = pose;
    pose_buffer_.push_back(pose);

    const int64_t min_ns = now().nanoseconds() - static_cast<int64_t>(pose_buffer_sec_ * kNsPerSec);
    while (!pose_buffer_.empty() && pose_buffer_.front().stamp.nanoseconds() < min_ns) {
      pose_buffer_.pop_front();
    }
  }

  void onTrafficColor(const std_msgs::msg::Int32::SharedPtr msg)
  {
    latest_traffic_color_ = msg->data;
    latest_traffic_color_ns_ = now().nanoseconds();
  }

  void onStoplinePoints(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const int64_t now_ns = now().nanoseconds();
    last_stopline_ns_ = now_ns;
    stopline_min_x_ = nearestStoplineX(*msg);
    applyStoplineStates(now_ns);
  }

  void onZoneStates(const seame_msgs::msg::ZoneStates::SharedPtr msg)
  {
    const int64_t now_ns = now().nanoseconds();
    zone_valid_ns_ = now_ns;
    prev_zone_states_ = zone_states_;
    zone_states_ = *msg;

    publishZoneEventOnRise("TUNNEL", prev_zone_states_.in_tunnel_zone, zone_states_.in_tunnel_zone, now_ns);
    publishZoneEventOnRise("FOG", prev_zone_states_.in_fog_zone, zone_states_.in_fog_zone, now_ns);
    publishZoneEventOnRise("RAMP", prev_zone_states_.in_ramp_zone, zone_states_.in_ramp_zone, now_ns);
    publishZoneEventOnRise("CROSSWALK", prev_zone_states_.in_crosswalk_zone, zone_states_.in_crosswalk_zone, now_ns);
  }

  std::optional<double> nearestStoplineX(const sensor_msgs::msg::PointCloud2 & msg) const
  {
    const sensor_msgs::msg::PointField * x_field = nullptr;
    const sensor_msgs::msg::PointField * y_field = nullptr;
    for (const auto & field : msg.fields) {
      if (field.name == "x") {
        x_field = &field;
      } else if (field.name == "y") {
        y_field = &field;
      }
    }
    if (!x_field || !y_field) {
      return std::nullopt;
    }
    const auto valid_type = [](uint8_t datatype) {
      return datatype == sensor_msgs::msg::PointField::FLOAT32 ||
             datatype == sensor_msgs::msg::PointField::FLOAT64;
    };
    if (!valid_type(x_field->datatype) || !valid_type(y_field->datatype)) {
      return std::nullopt;
    }
    if (msg.width == 0 || msg.height == 0 || msg.point_step == 0 || msg.row_step == 0) {
      return std::nullopt;
    }

    const auto field_size = [](uint8_t datatype) -> size_t {
      return datatype == sensor_msgs::msg::PointField::FLOAT64 ? sizeof(double) : sizeof(float);
    };
    const size_t x_size = field_size(x_field->datatype);
    const size_t y_size = field_size(y_field->datatype);
    const auto read_field = [&msg](const uint8_t * base, const sensor_msgs::msg::PointField & field) -> double {
      if (field.datatype == sensor_msgs::msg::PointField::FLOAT64) {
        return readScalar<double>(base + field.offset, msg.is_bigendian);
      }
      return static_cast<double>(readScalar<float>(base + field.offset, msg.is_bigendian));
    };

    std::optional<double> min_x;
    const size_t data_len = msg.data.size();
    for (uint32_t row = 0; row < msg.height; ++row) {
      const size_t row_base = static_cast<size_t>(row) * msg.row_step;
      for (uint32_t col = 0; col < msg.width; ++col) {
        const size_t base_idx = row_base + static_cast<size_t>(col) * msg.point_step;
        const size_t x_idx = base_idx + x_field->offset;
        const size_t y_idx = base_idx + y_field->offset;
        if (x_idx + x_size > data_len || y_idx + y_size > data_len) {
          continue;
        }
        const uint8_t * base = msg.data.data() + base_idx;
        const double x = read_field(base, *x_field);
        const double y = read_field(base, *y_field);
        if (!std::isfinite(x) || !std::isfinite(y)) {
          continue;
        }
        if (stopline_min_x_m_ <= x && x <= stopline_max_x_m_ && std::abs(y) <= stopline_y_half_m_) {
          if (x <= stopline_stop_x_m_) {
            return x;
          }
          min_x = min_x.has_value() ? std::min(*min_x, x) : x;
        }
      }
    }
    return min_x;
  }

  bool stoplineStopReady(int64_t now_ns) const
  {
    if (!(stop_sign_use_stopline_stop_ || traffic_light_use_stopline_stop_)) {
      return false;
    }
    if (!stopline_min_x_.has_value() || last_stopline_ns_ <= 0) {
      return false;
    }
    const int64_t timeout_ns =
      static_cast<int64_t>(std::max(0.0, stopline_stale_timeout_sec_) * kNsPerSec);
    if (timeout_ns > 0 && (now_ns - last_stopline_ns_) > timeout_ns) {
      return false;
    }
    return *stopline_min_x_ <= stopline_stop_x_m_;
  }

  void onDetections(const vision_msgs::msg::Detection3DArray::SharedPtr msg)
  {
    const int64_t now_ns = now().nanoseconds();
    last_det_ns_ = now_ns;
    const auto pose_for_det = resolvePoseForStamp(msg->header.stamp);
    std::vector<Detection> detections;
    detections.reserve(msg->detections.size());
    for (const auto & det : msg->detections) {
      if (det.results.empty()) {
        continue;
      }
      int class_id = -1;
      if (!classIdFromString(det.results.front().hypothesis.class_id, &class_id)) {
        continue;
      }
      Detection parsed;
      parsed.class_id = class_id;
      parsed.score = det.results.front().hypothesis.score;
      parsed.x = det.bbox.center.position.x;
      parsed.y = det.bbox.center.position.y;
      parsed.z = det.bbox.center.position.z;
      parsed.width = det.bbox.size.y;
      parsed.length = det.bbox.size.x;
      parsed.frame_id = det.header.frame_id.empty() ? msg->header.frame_id : det.header.frame_id;
      detections.push_back(parsed);
    }

    DetectionHits hits;
    std::vector<EventCandidate> events;
    std::unordered_set<size_t> parking_detection_indices;
    const bool parking_zone_active = parkingZoneActive(now_ns);

    if (parking_slot_occupancy_enabled_ && pose_for_det.has_value() && parking_zone_active) {
      updateParkingSlots(detections, *pose_for_det, &parking_detection_indices);
    }
    publishParkingZoneStaticCarEvents(parking_zone_active, now_ns);

    const auto ego_proj = projectEgoIfPossible(pose_for_det);
    const bool path_projection_available = ego_proj.has_value() && pose_for_det.has_value() && path_.size() >= 2;
    const bool lane_path_mode = use_path_roi_ && path_projection_available;
    const bool path_sign_mode = use_path_sign_roi_ && path_projection_available;
    for (size_t i = 0; i < detections.size(); ++i) {
      const auto & det = detections[i];
      const bool stop_rect = inForwardRect(det.x, det.y, stop_sign_roi_x_m_, sign_roi_y_m_);
      const bool highway_enter_rect = inForwardRect(det.x, det.y, highway_enter_roi_x_m_, sign_roi_y_m_);
      const bool highway_exit_rect = inForwardRect(det.x, det.y, highway_exit_roi_x_m_, sign_roi_y_m_);
      const bool generic_sign_rect = inForwardRect(det.x, det.y, generic_sign_roi_x_m_, sign_roi_y_m_);
      const bool light_rect = inForwardRect(det.x, det.y, lights_roi_x_m_, sign_roi_y_m_);
      const bool park_rect = inForwardRect(det.x, det.y, park_sign_roi_x_m_, park_sign_roi_y_m_);
      const bool crosswalk_rect =
        inForwardRect(det.x, det.y, crosswalk_sign_roi_x_m_, crosswalk_sign_roi_y_m_);
      const bool configured_event_class =
        lane_change_class_ids_.count(det.class_id) || path_stop_class_ids_.count(det.class_id) ||
        stop_class_ids_.count(det.class_id) || lights_class_ids_.count(det.class_id) ||
        park_class_ids_.count(det.class_id) || crosswalk_class_ids_.count(det.class_id) ||
        highway_enter_class_ids_.count(det.class_id) || highway_exit_class_ids_.count(det.class_id);

      std::optional<Projection> det_proj;
      std::optional<double> rel_s;
      if ((lane_path_mode || path_sign_mode) && pose_for_det.has_value()) {
        const auto map_xy = detectionToMap(det, *pose_for_det);
        if (map_xy.has_value()) {
          det_proj = projectPoint(map_xy->first, map_xy->second, ego_proj->segment, search_window_);
          if (det_proj.has_value()) {
            rel_s = det_proj->s - ego_proj->s;
          }
        }
      }

      bool event_hit = false;
      const auto path_hit = [&](double s_max, double d_half) {
        return rel_s.has_value() && det_proj.has_value() &&
               s_min_ <= *rel_s && *rel_s <= s_max && std::abs(det_proj->d) <= d_half;
      };

      if (lane_path_mode && det_proj.has_value() && rel_s.has_value()) {
        const double lane_half_width = std::max(0.0, lane_width_m_ * 0.5 + roi_margin_m_);
        const double stop_half_width = std::max(0.0, lane_width_m_ * 0.5 + path_stop_roi_margin_m_);
        if (
          lane_change_class_ids_.count(det.class_id) && *rel_s >= s_min_ && *rel_s <= s_max_ &&
          std::abs(det_proj->d) <= lane_half_width) {
          hits.lane_change_hit = true;
          event_hit = true;
        }
        if (
          path_stop_class_ids_.count(det.class_id) && *rel_s >= s_min_ && *rel_s <= path_stop_s_max_ &&
          std::abs(det_proj->d) <= stop_half_width) {
          hits.pedestrian_hit = true;
          event_hit = true;
        }
      }

      if (path_sign_mode) {
        if (stop_class_ids_.count(det.class_id) && path_hit(stop_sign_detection_s_max_m_, sign_detection_d_half_m_)) {
          hits.stop_hit = true;
          hits.stop_sign_min_ds =
            hits.stop_sign_min_ds.has_value() ? std::min(*hits.stop_sign_min_ds, *rel_s) : *rel_s;
          event_hit = true;
        }
        if (lights_class_ids_.count(det.class_id) && path_hit(traffic_light_detection_s_max_m_, sign_detection_d_half_m_)) {
          hits.light_hit = true;
          if (!hits.nearest_light_min_ds.has_value() || *rel_s < *hits.nearest_light_min_ds) {
            hits.nearest_light_min_ds = *rel_s;
            hits.nearest_light_class_id = det.class_id;
          }
          event_hit = true;
        }
        if (
          park_class_ids_.count(det.class_id) &&
          path_hit(parking_sign_detection_s_max_m_, sign_detection_d_half_m_) &&
          parkSignZoneAccept(det, pose_for_det)) {
          hits.park_hit = true;
          event_hit = true;
        }
        if (
          crosswalk_class_ids_.count(det.class_id) &&
          path_hit(crosswalk_sign_detection_s_max_m_, sign_detection_d_half_m_)) {
          hits.crosswalk_hit = true;
          hits.crosswalk_release_s =
            hits.crosswalk_release_s.has_value() ?
            std::max(*hits.crosswalk_release_s, det_proj->s + crosswalk_release_margin_m_) :
            det_proj->s + crosswalk_release_margin_m_;
          event_hit = true;
        }
        if (
          highway_enter_class_ids_.count(det.class_id) &&
          path_hit(highway_enter_sign_detection_s_max_m_, sign_detection_d_half_m_)) {
          hits.highway_enter_hit = true;
          event_hit = true;
        }
        if (
          highway_exit_class_ids_.count(det.class_id) &&
          path_hit(highway_exit_sign_detection_s_max_m_, sign_detection_d_half_m_)) {
          hits.highway_exit_hit = true;
          event_hit = true;
        }
        if (
          !event_hit && !configured_event_class && rel_s.has_value() && det_proj.has_value() &&
          *rel_s >= s_min_ &&
          *rel_s <= std::max(generic_sign_detection_s_max_m_, sign_event_s_max_m_) &&
          std::abs(det_proj->d) <= sign_detection_d_half_m_) {
          event_hit = true;
        }
      } else {
        if (stop_class_ids_.count(det.class_id) && stop_rect) {
          hits.stop_hit = true;
          hits.stop_sign_min_x =
            hits.stop_sign_min_x.has_value() ? std::min(*hits.stop_sign_min_x, det.x) : det.x;
          event_hit = true;
        }
        if (highway_enter_class_ids_.count(det.class_id) && highway_enter_rect) {
          hits.highway_enter_hit = true;
          event_hit = true;
        }
        if (highway_exit_class_ids_.count(det.class_id) && highway_exit_rect) {
          hits.highway_exit_hit = true;
          event_hit = true;
        }
        if (lights_class_ids_.count(det.class_id) && light_rect) {
          hits.light_hit = true;
          if (!hits.nearest_light_min_x.has_value() || det.x < *hits.nearest_light_min_x) {
            hits.nearest_light_min_x = det.x;
            hits.nearest_light_class_id = det.class_id;
          }
          event_hit = true;
        }
        if (
          park_class_ids_.count(det.class_id) && park_rect &&
          parkSignZoneAccept(det, pose_for_det)) {
          hits.park_hit = true;
          event_hit = true;
        }
        if (crosswalk_class_ids_.count(det.class_id) && crosswalk_rect) {
          hits.crosswalk_hit = true;
          if (det_proj.has_value()) {
            hits.crosswalk_release_s =
              hits.crosswalk_release_s.has_value() ?
              std::max(*hits.crosswalk_release_s, det_proj->s + crosswalk_release_margin_m_) :
              det_proj->s + crosswalk_release_margin_m_;
          } else if (ego_proj.has_value()) {
            hits.crosswalk_release_s =
              hits.crosswalk_release_s.has_value() ?
              std::max(*hits.crosswalk_release_s, ego_proj->s + crosswalk_fallback_distance_m_) :
              ego_proj->s + crosswalk_fallback_distance_m_;
          }
          event_hit = true;
        }
        if (!event_hit && !configured_event_class && generic_sign_rect) {
          event_hit = true;
        }
      }

      if (event_hit) {
        events.push_back(eventFromDetection(eventLabelForClass(det.class_id, now_ns), det, pose_for_det));
      }
    }

    updateVehicleBlocking(detections, parking_detection_indices, pose_for_det, ego_proj, now_ns);
    updateReturnOriginalLaneStop(detections, pose_for_det, now_ns);
    updateMissionState(hits, now_ns);
    refreshEventLabels(&events, now_ns);
    publishEvents(events, now_ns, pose_for_det);
    publishLockedObstacleState();
  }

  struct DetectionHits
  {
    bool stop_hit = false;
    bool pedestrian_hit = false;
    bool crosswalk_hit = false;
    bool lane_change_hit = false;
    bool highway_enter_hit = false;
    bool highway_exit_hit = false;
    bool light_hit = false;
    bool park_hit = false;
    std::optional<double> crosswalk_release_s;
    std::optional<double> stop_sign_min_x;
    std::optional<double> stop_sign_min_ds;
    // 가장 가까운 신호등 detection 의 class_id. path-sign mode면 ds, fallback이면 x 기준.
    std::optional<int> nearest_light_class_id;
    std::optional<double> nearest_light_min_x;
    std::optional<double> nearest_light_min_ds;
  };

  bool inForwardRect(double x, double y, double x_max, double y_full) const
  {
    return 0.0 <= x && x <= x_max && std::abs(y) <= 0.5 * y_full;
  }

  std::optional<Pose2d> resolvePoseForStamp(const builtin_interfaces::msg::Time & stamp) const
  {
    if (!latest_pose_.has_value()) {
      return std::nullopt;
    }
    const int64_t stamp_ns = stampToNs(stamp);
    if (stamp_ns == 0 || pose_buffer_.empty()) {
      return latest_pose_;
    }
    const Pose2d * best = nullptr;
    int64_t best_diff = std::numeric_limits<int64_t>::max();
    for (const auto & pose : pose_buffer_) {
      const int64_t diff = std::llabs(pose.stamp.nanoseconds() - stamp_ns);
      if (diff < best_diff) {
        best_diff = diff;
        best = &pose;
      }
    }
    if (best && best_diff <= static_cast<int64_t>(pose_sync_tolerance_sec_ * kNsPerSec)) {
      return *best;
    }
    return latest_pose_;
  }

  std::optional<Projection> projectPointOnPath(
    const std::vector<PathPoint> & path, double x, double y,
    std::optional<int> seed, int64_t window) const
  {
    if (path.size() < 2) {
      return std::nullopt;
    }

    int first = 0;
    int last = static_cast<int>(path.size()) - 2;
    if (seed.has_value() && window > 0) {
      first = std::max(0, *seed - static_cast<int>(window));
      last = std::min(last, *seed + static_cast<int>(window));
    }

    Projection best;
    double best_dist = std::numeric_limits<double>::infinity();
    for (int i = first; i <= last; ++i) {
      const auto & a = path[static_cast<size_t>(i)];
      const auto & b = path[static_cast<size_t>(i + 1)];
      const double vx = b.x - a.x;
      const double vy = b.y - a.y;
      const double len2 = vx * vx + vy * vy;
      if (len2 <= 1e-9) {
        continue;
      }
      const double wx = x - a.x;
      const double wy = y - a.y;
      const double t = std::clamp((wx * vx + wy * vy) / len2, 0.0, 1.0);
      const double px = a.x + t * vx;
      const double py = a.y + t * vy;
      const double d2 = dist2(x, y, px, py);
      if (d2 < best_dist) {
        const double seg_len = std::sqrt(len2);
        const double cross = vx * (y - a.y) - vy * (x - a.x);
        best_dist = d2;
        best.s = a.s + t * seg_len;
        best.d = (cross >= 0.0 ? 1.0 : -1.0) * std::sqrt(d2);
        best.distance = std::sqrt(d2);
        best.segment = i;
      }
    }

    if (!std::isfinite(best_dist)) {
      return std::nullopt;
    }
    return best;
  }

  std::optional<Projection> projectPoint(double x, double y, std::optional<int> seed, int64_t window) const
  {
    return projectPointOnPath(path_, x, y, seed, window);
  }

  std::optional<Projection> projectEgoIfPossible(const std::optional<Pose2d> & pose)
  {
    if (!pose.has_value() || path_.size() < 2) {
      return std::nullopt;
    }
    const auto ego_xy = transformBlToMap(projection_ego_x_bl_, projection_ego_y_bl_, *pose);
    std::optional<int> seed = last_ego_seg_;
    int64_t window = search_window_;

    const int64_t now_ns = now().nanoseconds();
    const bool seed_stale =
      last_ego_seg_.has_value() &&
      (now_ns - last_ego_projection_ns_) > static_cast<int64_t>(projection_seed_stale_timeout_sec_ * kNsPerSec);

    if (!last_ego_seg_.has_value() && !projection_allow_unseeded_full_search_) {
      const auto first = std::find_if(path_.begin(), path_.end(), [this](const PathPoint & p) {
        return p.s >= projection_initial_search_max_s_;
      });
      window = first == path_.end() ? static_cast<int64_t>(path_.size()) : std::distance(path_.begin(), first);
      seed = 0;
    } else if (seed_stale && !projection_allow_unseeded_full_search_) {
      const auto last_s = last_ego_s_.value_or(0.0);
      int first = 0;
      int last = static_cast<int>(path_.size()) - 2;
      for (size_t i = 0; i < path_.size(); ++i) {
        if (path_[i].s >= last_s - projection_stale_recovery_back_m_) {
          first = static_cast<int>(i);
          break;
        }
      }
      for (size_t i = static_cast<size_t>(first); i < path_.size(); ++i) {
        if (path_[i].s >= last_s + projection_stale_recovery_forward_m_) {
          last = std::max(first, static_cast<int>(i));
          break;
        }
      }
      seed = (first + last) / 2;
      window = std::max(1, last - first);
    }

    auto proj = projectPoint(ego_xy.first, ego_xy.second, seed, window);
    if (!proj.has_value()) {
      return std::nullopt;
    }

    if (projection_strict_path_order_ && last_ego_seg_.has_value() && !seed_stale) {
      const int min_seg = std::max(0, *last_ego_seg_ - projection_max_index_backtrack_per_cycle_);
      const int max_seg = std::min(
        static_cast<int>(path_.size()) - 2, *last_ego_seg_ + projection_max_index_advance_per_cycle_);
      if (proj->segment < min_seg || proj->segment > max_seg) {
        proj = projectPoint(ego_xy.first, ego_xy.second, *last_ego_seg_, projection_max_index_advance_per_cycle_);
      }
    }

    if (proj.has_value()) {
      last_ego_seg_ = proj->segment;
      last_ego_s_ = proj->s;
      last_ego_projection_ns_ = now_ns;
    }
    return proj;
  }

  std::optional<std::pair<double, double>> detectionToMap(const Detection & det, const Pose2d & pose) const
  {
    if (det.frame_id == "map") {
      return std::make_pair(det.x, det.y);
    }
    return transformBlToMap(det.x, det.y, pose);
  }

  bool pointInBoxes(double x, double y, const std::vector<Box2d> & boxes) const
  {
    for (const auto & box : boxes) {
      if (box.contains(x, y)) {
        return true;
      }
    }
    return false;
  }

  bool parkSignZoneAccept(const Detection & det, const std::optional<Pose2d> & pose) const
  {
    if (parking_sign_zone_boxes_.empty()) {
      return true;
    }
    if (!pose.has_value()) {
      return false;
    }
    const auto map_xy = detectionToMap(det, *pose);
    return map_xy.has_value() && pointInBoxes(map_xy->first, map_xy->second, parking_sign_zone_boxes_);
  }

  bool crosswalkActiveForEvent(int64_t now_ns) const
  {
    const bool zone_valid =
      (now_ns - zone_valid_ns_) <= static_cast<int64_t>(zone_states_timeout_sec_ * kNsPerSec);
    return crosswalk_active_until_ns_ > now_ns || (zone_valid && zone_states_.in_crosswalk_zone);
  }

  std::string eventLabelForClass(int class_id, int64_t now_ns) const
  {
    if (stop_class_ids_.count(class_id)) {
      return "STOPSIGN";
    }
    if (lights_class_ids_.count(class_id)) {
      return "LIGHTS";
    }
    if (park_class_ids_.count(class_id)) {
      return "PARK";
    }
    if (crosswalk_class_ids_.count(class_id)) {
      return "CROSSWALK";
    }
    if (highway_enter_class_ids_.count(class_id)) {
      return "HIGHWAYENTRANCE";
    }
    if (highway_exit_class_ids_.count(class_id)) {
      return "HIGHWAYEXIT";
    }
    if (path_stop_class_ids_.count(class_id)) {
      return crosswalkActiveForEvent(now_ns) ? "PEDESTRIAN_ON_CROSSWALK" : "PEDESTRIAN_ON_ROAD";
    }
    return className(class_id);
  }

  void refreshEventLabels(std::vector<EventCandidate> * events, int64_t now_ns) const
  {
    if (!events) {
      return;
    }
    for (auto & event : *events) {
      event.label = eventLabelForClass(event.class_id, now_ns);
    }
  }

  bool parkingZoneActive(int64_t now_ns) const
  {
    const bool valid =
      (now_ns - zone_valid_ns_) <= static_cast<int64_t>(zone_states_timeout_sec_ * kNsPerSec);
    return valid && zone_states_.in_parking_zone;
  }

  bool highwayEnterGateActive(int64_t now_ns) const
  {
    const bool valid =
      (now_ns - zone_valid_ns_) <= static_cast<int64_t>(zone_states_timeout_sec_ * kNsPerSec);
    return valid && zone_states_.in_highway_enter_gate_zone;
  }

  EventCandidate eventFromDetection(
    const std::string & label, const Detection & det, const std::optional<Pose2d> &) const
  {
    return EventCandidate{det.class_id, label, det.x, det.y};
  }

  bool laneChangeTriggerReady(int64_t now_ns) const
  {
    const bool valid =
      (now_ns - zone_valid_ns_) <= static_cast<int64_t>(zone_states_timeout_sec_ * kNsPerSec);
    return valid && zone_states_.in_lane_change_zone;
  }

  void clearStopSignPending()
  {
    stop_sign_pending_ = false;
    stop_sign_pending_until_ns_ = 0;
    stopline_stop_confirm_count_ = 0;
    stop_sign_slowdown_active_ = false;
  }

  void clearTrafficLightPending(bool clear_slowdown)
  {
    traffic_light_pending_ = false;
    traffic_light_pending_until_ns_ = 0;
    traffic_light_stopline_confirm_count_ = 0;
    traffic_light_stop_until_ns_ = 0;
    if (clear_slowdown) {
      traffic_light_slowdown_active_ = false;
      traffic_light_slowdown_color_ = -1;
    }
  }

  void latchStop(int64_t now_ns, uint8_t reason)
  {
    const int64_t hold_ns = static_cast<int64_t>(std::max(0.0, stop_hold_sec_) * kNsPerSec);
    const int64_t cooldown_ns = static_cast<int64_t>(std::max(0.0, stop_cooldown_sec_) * kNsPerSec);
    stop_hold_reason_ = reason;
    stop_active_until_ns_ = std::max(stop_active_until_ns_, now_ns + hold_ns);
    stop_cooldown_until_ns_ = stop_active_until_ns_ + cooldown_ns;
  }

  void applyStoplineStates(int64_t now_ns)
  {
    const bool ready = stoplineStopReady(now_ns);

    if (stop_sign_use_stopline_stop_) {
      if (now_ns < stop_cooldown_until_ns_) {
        clearStopSignPending();
      } else if (
        stop_sign_pending_ && stop_sign_pending_until_ns_ > 0 &&
        now_ns >= stop_sign_pending_until_ns_) {
        clearStopSignPending();
      } else if (!stop_sign_pending_) {
        stopline_stop_confirm_count_ = 0;
        stop_sign_slowdown_active_ = false;
      } else {
        stop_sign_slowdown_active_ = true;
        if (pedestrian_active_until_ns_ > now_ns) {
          stopline_stop_confirm_count_ = 0;
        } else if (ready) {
          stopline_stop_confirm_count_ += 1;
        } else {
          stopline_stop_confirm_count_ = 0;
        }
        if (stopline_stop_confirm_count_ >= std::max(1, stopline_confirm_frames_)) {
          latchStop(now_ns, seame_msgs::msg::LongitudinalCommand::REASON_STOP_SIGN);
          clearStopSignPending();
        }
      }
    }

    if (traffic_light_use_stopline_stop_) {
      if (now_ns < stop_cooldown_until_ns_) {
        clearTrafficLightPending(true);
      } else if (
        traffic_light_pending_ && traffic_light_pending_until_ns_ > 0 &&
        now_ns >= traffic_light_pending_until_ns_) {
        clearTrafficLightPending(true);
      } else if (!traffic_light_pending_) {
        traffic_light_stopline_confirm_count_ = 0;
      } else {
        traffic_light_slowdown_active_ = true;
        if (pedestrian_active_until_ns_ > now_ns) {
          traffic_light_stopline_confirm_count_ = 0;
        } else if (ready) {
          traffic_light_stopline_confirm_count_ += 1;
        } else {
          traffic_light_stopline_confirm_count_ = 0;
        }
        if (traffic_light_stopline_confirm_count_ >= std::max(1, traffic_light_stopline_confirm_frames_)) {
          latchStop(now_ns, seame_msgs::msg::LongitudinalCommand::REASON_TRAFFIC_LIGHT);
          clearTrafficLightPending(true);
        }
      }
    }
  }

  void updateMissionState(const DetectionHits & hits, int64_t now_ns)
  {
    updateCount(hits.stop_hit, &stop_count_);
    updateCount(hits.pedestrian_hit, &pedestrian_count_);
    updateCount(hits.crosswalk_hit, &crosswalk_count_);
    updateCount(hits.lane_change_hit, &lane_change_count_);
    updateCount(hits.park_hit, &parking_sign_count_);

    const bool stop_confirmed = stop_count_ >= std::max(1, stop_confirm_frames_);
    if (stop_sign_use_stopline_stop_) {
      if (stop_confirmed && now_ns >= stop_cooldown_until_ns_) {
        const int64_t timeout_ns =
          static_cast<int64_t>(std::max(0.0, stop_sign_pending_timeout_sec_) * kNsPerSec);
        stop_sign_pending_ = true;
        stop_sign_pending_until_ns_ = timeout_ns > 0 ? now_ns + timeout_ns : 0;
        stop_sign_slowdown_active_ = true;
      } else if (!stop_sign_pending_) {
        stop_sign_slowdown_active_ = false;
      }
    } else {
      bool stop_in_full_range = false;
      bool stop_in_slowdown_range = false;
      if (use_path_sign_roi_ && hits.stop_sign_min_ds.has_value()) {
        stop_in_full_range = 0.0 <= *hits.stop_sign_min_ds && *hits.stop_sign_min_ds <= stop_sign_stop_s_m_;
        stop_in_slowdown_range =
          stop_sign_stop_s_m_ < *hits.stop_sign_min_ds &&
          *hits.stop_sign_min_ds <= stop_sign_slowdown_start_s_m_;
      } else if (hits.stop_sign_min_x.has_value()) {
        stop_in_full_range = 0.0 <= *hits.stop_sign_min_x && *hits.stop_sign_min_x <= stop_sign_stop_x_m_;
        stop_in_slowdown_range =
          stop_sign_stop_x_m_ < *hits.stop_sign_min_x &&
          *hits.stop_sign_min_x <= stop_sign_slowdown_start_x_m_;
      }
      stop_sign_slowdown_active_ = stop_confirmed && stop_in_slowdown_range;
      if (stop_confirmed && stop_in_full_range && now_ns >= stop_cooldown_until_ns_) {
        latchStop(now_ns, seame_msgs::msg::LongitudinalCommand::REASON_STOP_SIGN);
      }
    }

    if (pedestrian_count_ >= pedestrian_confirm_frames_) {
      pedestrian_active_until_ns_ = now_ns + static_cast<int64_t>(pedestrian_hold_sec_ * kNsPerSec);
    }

    if (crosswalk_count_ >= crosswalk_confirm_frames_) {
      // Python parity: crosswalk sign keeps event context, but slowdown is zone-driven.
      crosswalk_active_until_ns_ = now_ns + static_cast<int64_t>(crosswalk_max_hold_sec_ * kNsPerSec);
      if (hits.crosswalk_release_s.has_value()) {
        crosswalk_release_s_ = hits.crosswalk_release_s;
      }
    }

    const bool blocking_confirmed =
      car_blocking_count_ >= std::max(1, car_blocking_confirm_frames_);
    if (blocking_confirmed && laneChangeTriggerReady(now_ns)) {
      if (lane_change_active_until_ns_ <= now_ns) {
        blocking_suppress_until_ns_ =
          now_ns + static_cast<int64_t>(std::max(0.0, blocking_suppress_after_lane_change_sec_) * kNsPerSec);
      }
      lane_change_active_until_ns_ = now_ns + static_cast<int64_t>(lane_change_max_hold_sec_ * kNsPerSec);
    }

    if (hits.highway_enter_hit && highwayEnterGateActive(now_ns)) {
      highway_mode_ = true;
    }
    if (hits.highway_exit_hit) {
      highway_mode_ = false;
    }

    const auto light_cur = hits.nearest_light_min_ds.has_value() ?
      hits.nearest_light_min_ds : hits.nearest_light_min_x;
    const bool green_light_seen =
      hits.nearest_light_class_id.has_value() &&
      traffic_light_green_class_ids_.count(*hits.nearest_light_class_id) > 0;
    const bool red_light_seen =
      lights_stop_enabled_ && hits.nearest_light_class_id.has_value() && light_cur.has_value() &&
      traffic_light_stop_class_ids_.count(*hits.nearest_light_class_id) > 0 &&
      0.0 <= *light_cur && *light_cur <= traffic_light_slowdown_start_s_m_;
    const bool slowdown_light_seen =
      lights_stop_enabled_ && hits.nearest_light_class_id.has_value() && light_cur.has_value() &&
      traffic_light_slowdown_class_ids_.count(*hits.nearest_light_class_id) > 0 &&
      0.0 <= *light_cur && *light_cur <= traffic_light_slowdown_start_s_m_;
    const bool light_in_stop_range =
      red_light_seen && light_cur.has_value() && *light_cur <= traffic_light_stop_s_m_;

    if (traffic_light_use_stopline_stop_) {
      if (green_light_seen) {
        clearTrafficLightPending(true);
        if (stop_hold_reason_ == seame_msgs::msg::LongitudinalCommand::REASON_TRAFFIC_LIGHT) {
          stop_active_until_ns_ = 0;
          stop_cooldown_until_ns_ = 0;
        }
      } else if (red_light_seen && now_ns >= stop_cooldown_until_ns_) {
        const int64_t timeout_ns =
          static_cast<int64_t>(std::max(0.0, traffic_light_pending_timeout_sec_) * kNsPerSec);
        traffic_light_pending_ = true;
        traffic_light_pending_until_ns_ = timeout_ns > 0 ? now_ns + timeout_ns : 0;
        traffic_light_slowdown_active_ = true;
        traffic_light_slowdown_color_ = *hits.nearest_light_class_id;
      } else if (slowdown_light_seen) {
        traffic_light_slowdown_active_ = true;
        traffic_light_slowdown_color_ = *hits.nearest_light_class_id;
      } else if (!traffic_light_pending_) {
        traffic_light_slowdown_active_ = false;
        traffic_light_slowdown_color_ = -1;
      }
    } else {
      if (light_in_stop_range) {
        traffic_light_stop_until_ns_ =
          now_ns + static_cast<int64_t>(std::max(0.0, traffic_light_stop_hold_sec_) * kNsPerSec);
      }
      if (green_light_seen) {
        traffic_light_stop_until_ns_ = 0;
      }
      traffic_light_slowdown_active_ = slowdown_light_seen && !light_in_stop_range;
      traffic_light_slowdown_color_ =
        traffic_light_slowdown_active_ ? *hits.nearest_light_class_id : -1;
    }

    applyStoplineStates(now_ns);

    if (parking_sign_count_ >= parking_sign_confirm_frames_ && !parking_sign_published_) {
      std_msgs::msg::Bool msg;
      msg.data = true;
      parking_sign_pub_->publish(msg);
      parking_sign_published_ = true;
    }
    if (!hits.park_hit && parking_sign_rearm_on_miss_) {
      parking_sign_published_ = false;
    }
  }

  void updateCount(bool hit, int * count)
  {
    if (hit) {
      *count += 1;
    } else {
      *count = 0;
    }
  }

  void updateVehicleBlocking(
    const std::vector<Detection> & detections,
    const std::unordered_set<size_t> & parking_detection_indices,
    const std::optional<Pose2d> & pose,
    const std::optional<Projection> & ego_proj,
    int64_t now_ns)
  {
    if (now_ns < blocking_suppress_until_ns_) {
      car_blocking_count_ = 0;
      decayLockedVehicle(now_ns);
      return;
    }
    if (!pose.has_value() || !ego_proj.has_value() || path_.size() < 2) {
      decayLockedVehicle(now_ns);
      return;
    }

    std::optional<LockedVehicle> best;
    double best_rel_s = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < detections.size(); ++i) {
      const auto & det = detections[i];
      if (parking_detection_indices.count(i) > 0) {
        continue;
      }
      if (det.class_id != car_class_id_ || det.score < car_min_score_) {
        continue;
      }
      if (car_require_forward_detection_ && det.x < car_min_forward_x_m_) {
        continue;
      }
      const double range = std::hypot(det.x, det.y);
      if (range > car_max_range_m_) {
        continue;
      }
      const auto map_xy = detectionToMap(det, *pose);
      if (!map_xy.has_value()) {
        continue;
      }
      const auto proj = projectPoint(map_xy->first, map_xy->second, ego_proj->segment, search_window_);
      if (!proj.has_value() || proj->distance > car_max_projection_distance_m_) {
        continue;
      }
      const double rel_s = proj->s - ego_proj->s;
      if (rel_s < car_min_s_ahead_m_ || rel_s > car_blocking_s_max_m_) {
        continue;
      }
      const bool in_current_lane =
        std::abs(proj->d) <= car_current_lane_half_width_m_ + car_width_overlap_margin_m_;
      if (!in_current_lane) {
        continue;
      }

      if (rel_s < best_rel_s) {
        LockedVehicle obs;
        obs.active = true;
        obs.confirmed = false;
        obs.stop_candidate = rel_s <= car_stop_s_max_m_;
        obs.track_id = static_cast<int>(i);
        obs.confidence = det.score;
        obs.x_local = det.x;
        obs.y_local = det.y;
        obs.z_local = car_box_height_m_ * 0.5;
        obs.range_m = range;
        obs.s_obs = proj->s;
        obs.d_obs = proj->d;
        obs.width_est = std::max(0.0, car_box_width_m_);
        obs.length_est = std::max(0.0, car_box_length_m_);
        obs.last_seen_ns = now_ns;
        best = obs;
        best_rel_s = rel_s;
      }
    }

    if (best.has_value()) {
      car_blocking_count_ += 1;
      best->seen_count = car_blocking_count_;
      best->confirmed = car_blocking_count_ >= car_blocking_confirm_frames_;
      locked_vehicle_ = *best;
      if (best->confirmed) {
        car_blocking_active_until_ns_ = now_ns + static_cast<int64_t>(obstacle_hold_sec_ * kNsPerSec);
      }
    } else {
      if (
        car_blocking_count_ >= car_blocking_confirm_frames_ &&
        (now_ns - locked_vehicle_.last_seen_ns) <= static_cast<int64_t>(blocking_count_hold_sec_ * kNsPerSec)) {
        car_blocking_count_ = std::max(0, car_blocking_confirm_frames_ - 1);
      } else {
        car_blocking_count_ = 0;
      }
      decayLockedVehicle(now_ns);
    }
  }

  void decayLockedVehicle(int64_t now_ns)
  {
    if (locked_vehicle_.active && (now_ns - locked_vehicle_.last_seen_ns) <= static_cast<int64_t>(obstacle_hold_sec_ * kNsPerSec)) {
      return;
    }
    locked_vehicle_ = LockedVehicle{};
  }

  bool patchReturnPhaseFresh(int64_t now_ns) const
  {
    if (!patch_return_phase_active_) {
      return false;
    }
    if (patch_return_phase_ns_ <= 0) {
      return false;
    }
    const int64_t timeout_ns =
      static_cast<int64_t>(std::max(0.0, patch_return_phase_timeout_sec_) * kNsPerSec);
    if (timeout_ns > 0 && (now_ns - patch_return_phase_ns_) > timeout_ns) {
      return false;
    }
    return true;
  }

  void publishPatchReturnBlocked(bool blocked)
  {
    if (!patch_return_blocked_pub_) {
      return;
    }
    std_msgs::msg::Bool msg;
    msg.data = blocked;
    patch_return_blocked_pub_->publish(msg);
  }

  void clearReturnOriginalLaneBlocked()
  {
    return_original_lane_stop_count_ = 0;
    return_original_lane_clear_count_ = 0;
    if (return_original_lane_blocked_) {
      return_original_lane_blocked_ = false;
      publishPatchReturnBlocked(false);
    }
  }

  void updateReturnOriginalLaneStop(
    const std::vector<Detection> & detections,
    const std::optional<Pose2d> & pose,
    int64_t now_ns)
  {
    if (!return_original_lane_stop_enabled_) {
      return;
    }
    if (!patchReturnPhaseFresh(now_ns)) {
      clearReturnOriginalLaneBlocked();
      return;
    }
    if (!pose.has_value() || original_lane_path_.size() < 2) {
      clearReturnOriginalLaneBlocked();
      return;
    }

    const auto ego_xy = transformBlToMap(0.0, 0.0, *pose);
    const auto ego_proj =
      projectPointOnPath(original_lane_path_, ego_xy.first, ego_xy.second,
                         last_original_lane_seg_, search_window_);
    if (!ego_proj.has_value()) {
      clearReturnOriginalLaneBlocked();
      return;
    }
    last_original_lane_seg_ = ego_proj->segment;

    const double s_min = ego_proj->s + return_original_lane_stop_s_min_m_;
    const double s_max = ego_proj->s + return_original_lane_stop_s_max_m_;
    const double car_half_width = 0.5 * std::max(0.0, car_box_width_m_);
    const double band_half =
      std::max(0.0, return_original_lane_half_width_m_) +
      std::max(0.0, car_width_overlap_margin_m_);
    const double min_overlap = std::max(0.0, return_original_lane_min_overlap_m_);

    bool blocked = false;
    for (const auto & det : detections) {
      if (det.class_id != car_class_id_ || det.score < car_min_score_) {
        continue;
      }
      if (car_require_forward_detection_ &&
          (det.frame_id.empty() || det.frame_id == "base_link") &&
          det.x < car_min_forward_x_m_) {
        continue;
      }
      const auto map_xy = detectionToMap(det, *pose);
      if (!map_xy.has_value()) {
        continue;
      }
      const auto car_proj =
        projectPointOnPath(original_lane_path_, map_xy->first, map_xy->second,
                           last_original_lane_seg_, search_window_);
      if (!car_proj.has_value()) {
        continue;
      }
      if (car_proj->s < s_min || car_proj->s > s_max) {
        continue;
      }
      const double vehicle_min = car_proj->d - car_half_width;
      const double vehicle_max = car_proj->d + car_half_width;
      const double overlap =
        std::max(0.0, std::min(vehicle_max, band_half) - std::max(vehicle_min, -band_half));
      if (overlap < min_overlap) {
        continue;
      }
      blocked = true;
      break;
    }

    if (blocked) {
      return_original_lane_stop_count_ += 1;
      return_original_lane_clear_count_ = 0;
    } else {
      return_original_lane_clear_count_ += 1;
      return_original_lane_stop_count_ = 0;
    }

    if (return_original_lane_stop_count_ >=
        std::max(1, return_original_lane_stop_confirm_frames_)) {
      return_original_lane_blocked_ = true;
    } else if (return_original_lane_clear_count_ >=
               std::max(1, return_original_lane_clear_confirm_frames_)) {
      return_original_lane_blocked_ = false;
    }
    publishPatchReturnBlocked(return_original_lane_blocked_);
  }

  void updateParkingSlots(
    const std::vector<Detection> & detections,
    const Pose2d & pose,
    std::unordered_set<size_t> * used_detection_indices)
  {
    if (parking_slot_boxes_.empty()) {
      return;
    }
    std::vector<bool> hit(parking_slot_boxes_.size(), false);
    const int occupied_confirm_frames =
      std::max({1, detection_event_min_confirm_frames_, parking_slot_occupied_confirm_frames_});
    for (size_t det_idx = 0; det_idx < detections.size(); ++det_idx) {
      const auto & det = detections[det_idx];
      if (det.class_id != car_class_id_ || det.score < parking_slot_min_score_) {
        continue;
      }
      if (std::hypot(det.x, det.y) > parking_slot_max_range_m_) {
        continue;
      }
      const auto map_xy = detectionToMap(det, pose);
      if (!map_xy.has_value()) {
        continue;
      }
      int best_slot = -1;
      double best_d2 = std::numeric_limits<double>::infinity();
      for (size_t slot_idx = 0; slot_idx < parking_slot_boxes_.size(); ++slot_idx) {
        const auto & box = parking_slot_boxes_[slot_idx];
        if (!box.contains(map_xy->first, map_xy->second, parking_slot_box_margin_x_m_, parking_slot_box_margin_y_m_)) {
          continue;
        }
        const double cx = 0.5 * (box.x_min + box.x_max);
        const double cy = 0.5 * (box.y_min + box.y_max);
        const double d2 = dist2(map_xy->first, map_xy->second, cx, cy);
        if (d2 < best_d2) {
          best_d2 = d2;
          best_slot = static_cast<int>(slot_idx);
        }
      }
      if (best_slot >= 0) {
        const auto slot_idx = static_cast<size_t>(best_slot);
        hit[slot_idx] = true;
        used_detection_indices->insert(det_idx);
      }
    }

    for (size_t i = 0; i < parking_slot_boxes_.size(); ++i) {
      if (hit[i]) {
        parking_slot_free_counts_[i] = 0;
        if (parking_slot_state_[i] == kParkingSlotOccupied) {
          parking_slot_occ_counts_[i] = occupied_confirm_frames;
          continue;
        }
        parking_slot_occ_counts_[i] = std::min(occupied_confirm_frames, parking_slot_occ_counts_[i] + 1);
        if (parking_slot_occ_counts_[i] >= occupied_confirm_frames) {
          parking_slot_state_[i] = kParkingSlotOccupied;
          invalidateTargetSlotIfMatches(static_cast<int8_t>(i + 1));
        }
        continue;
      }

      if (parking_slot_state_[i] != kParkingSlotOccupied) {
        parking_slot_occ_counts_[i] = 0;
      }
    }

    if (parking_mode_active_) {
      for (size_t i = 0; i < parking_slot_boxes_.size(); ++i) {
        if (parking_slot_state_[i] != kParkingSlotUnknown) {
          continue;
        }
        const auto & box = parking_slot_boxes_[i];
        const double center_x = 0.5 * (box.x_min + box.x_max);
        const bool in_window = std::abs(center_x - pose.x) <= parking_slot_observation_window_m_;
        if (!in_window || hit[i]) {
          parking_slot_free_counts_[i] = 0;
          continue;
        }
        parking_slot_free_counts_[i] =
          std::min(parking_slot_free_confirm_frames_, parking_slot_free_counts_[i] + 1);
        if (parking_slot_free_counts_[i] >= parking_slot_free_confirm_frames_) {
          parking_slot_state_[i] = kParkingSlotFree;
        }
      }
    } else {
      for (size_t i = 0; i < parking_slot_boxes_.size(); ++i) {
        parking_slot_free_counts_[i] = 0;
      }
    }

    publishParkingSlotOccupancy();
    if (parking_mode_active_) {
      maybePublishTargetSlot(pose);
    }
  }

  void prepareParkingModeEntry()
  {
    for (size_t i = 0; i < parking_slot_state_.size(); ++i) {
      if (parking_slot_state_[i] != kParkingSlotOccupied) {
        parking_slot_state_[i] = kParkingSlotUnknown;
      }
      if (i < parking_slot_occ_counts_.size()) {
        parking_slot_occ_counts_[i] = 0;
      }
      if (i < parking_slot_free_counts_.size()) {
        parking_slot_free_counts_[i] = 0;
      }
    }
    target_slot_published_ = false;
    target_slot_id_ = 0;
    latest_target_slot_ = 0;
    publishParkingSlotOccupancy();
  }

  void publishParkingSlotOccupancy()
  {
    if (!parking_slot_occupancy_enabled_) {
      return;
    }
    std_msgs::msg::Int8MultiArray msg;
    msg.data.reserve(parking_slot_state_.size());
    for (const auto v : parking_slot_state_) {
      msg.data.push_back(static_cast<int8_t>(v));
    }
    parking_slot_occupancy_pub_->publish(msg);
  }

  void maybePublishTargetSlot(const Pose2d & pose)
  {
    if (target_slot_published_) {
      return;
    }
    for (size_t i = 0; i < parking_slot_boxes_.size(); ++i) {
      const auto & box = parking_slot_boxes_[i];
      const double slot_far_x = std::max(box.x_min, box.x_max);
      if (parking_slot_state_[i] == kParkingSlotFree && slot_far_x > pose.x + parking_target_slot_min_ahead_m_) {
        const auto slot = static_cast<int8_t>(i + 1);
        publishTargetSlot(slot);
        target_slot_published_ = true;
        target_slot_id_ = slot;
        return;
      }
    }
  }

  void publishTargetSlot(int8_t slot)
  {
    if (slot == latest_target_slot_) {
      return;
    }
    latest_target_slot_ = slot;
    std_msgs::msg::Int8 msg;
    msg.data = slot;
    parking_target_slot_pub_->publish(msg);
  }

  void invalidateTargetSlotIfMatches(int8_t slot)
  {
    if (!target_slot_published_ || target_slot_id_ != slot) {
      return;
    }
    publishTargetSlot(0);
    target_slot_published_ = false;
    target_slot_id_ = 0;
  }

  void updateParkingZoneEventLatch(bool parking_zone_active, int64_t now_ns)
  {
    const int64_t exit_reset_ns =
      static_cast<int64_t>(std::max(0.0, parking_zone_exit_reset_sec_) * kNsPerSec);
    if (parking_zone_active) {
      if (
        !prev_in_parking_zone_ &&
        (parking_zone_inactive_since_ns_ == kUnsetTimeNs ||
        now_ns - parking_zone_inactive_since_ns_ >= exit_reset_ns)) {
        std::fill(parking_zone_static_event_sent_.begin(), parking_zone_static_event_sent_.end(), false);
      }
      parking_zone_inactive_since_ns_ = kUnsetTimeNs;
      prev_in_parking_zone_ = true;
      return;
    }

    if (prev_in_parking_zone_ && parking_zone_inactive_since_ns_ == kUnsetTimeNs) {
      parking_zone_inactive_since_ns_ = now_ns;
    }
    if (
      parking_zone_inactive_since_ns_ != kUnsetTimeNs &&
      now_ns - parking_zone_inactive_since_ns_ >= exit_reset_ns) {
      prev_in_parking_zone_ = false;
    }
  }

  void publishParkingZoneStaticCarEvents(bool parking_zone_active, int64_t now_ns)
  {
    updateParkingZoneEventLatch(parking_zone_active, now_ns);
    if (!parking_zone_active || !detection_event_pub_) {
      return;
    }
    for (size_t i = 0; i < parking_slot_boxes_.size(); ++i) {
      if (i >= parking_slot_state_.size() || i >= parking_zone_static_event_sent_.size()) {
        continue;
      }
      if (parking_slot_state_[i] != kParkingSlotOccupied || parking_zone_static_event_sent_[i]) {
        continue;
      }
      const auto & box = parking_slot_boxes_[i];
      const double cx = 0.5 * (box.x_min + box.x_max);
      const double cy = 0.5 * (box.y_min + box.y_max);
      std::ostringstream payload;
      payload << "CAR," << std::fixed << std::setprecision(3) << cx << "," << cy;
      std_msgs::msg::String msg;
      msg.data = payload.str();
      detection_event_pub_->publish(msg);
      parking_zone_static_event_sent_[i] = true;
    }
  }

  void publishState()
  {
    const int64_t now_ns = now().nanoseconds();
    if ((now_ns - last_det_ns_) > static_cast<int64_t>(detections_timeout_sec_ * kNsPerSec)) {
      stop_count_ = 0;
      pedestrian_count_ = 0;
      crosswalk_count_ = 0;
      lane_change_count_ = 0;
      car_blocking_count_ = 0;
    }
    applyStoplineStates(now_ns);
    decayLockedVehicle(now_ns);
    if (!patchReturnPhaseFresh(now_ns)) {
      clearReturnOriginalLaneBlocked();
    } else if (patch_return_blocked_pub_) {
      publishPatchReturnBlocked(return_original_lane_blocked_);
    }
    publishLockedObstacleState();
    publishLockedObstacleMarkers();
    publishCarBlockingWindowMarkers();

    seame_msgs::msg::LongitudinalCommand msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    msg.target_speed = static_cast<float>(cruise_target_speed_);
    msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_CRUISE;
    msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_NONE;
    msg.highway_mode = highway_mode_;

    const bool zone_valid =
      (now_ns - zone_valid_ns_) <= static_cast<int64_t>(zone_states_timeout_sec_ * kNsPerSec);
    const bool crosswalk_zone_active = zone_valid && zone_states_.in_crosswalk_zone;
    const bool parking_zone_active = zone_valid && zone_states_.in_parking_zone;
    const bool lane_change_zone_active = zone_valid && zone_states_.in_lane_change_zone;
    if (crosswalk_release_s_.has_value() && latest_pose_.has_value()) {
      const auto ego_proj = projectEgoIfPossible(latest_pose_);
      if (ego_proj.has_value() && ego_proj->s >= *crosswalk_release_s_) {
        crosswalk_active_until_ns_ = 0;
        crosswalk_release_s_.reset();
      }
    }

    if (pedestrian_active_until_ns_ > now_ns) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_STOP;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_PEDESTRIAN;
      msg.target_speed = 0.0F;
    } else if (traffic_light_stop_until_ns_ > now_ns) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_STOP;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_TRAFFIC_LIGHT;
      msg.target_speed = 0.0F;
    } else if (stop_active_until_ns_ > now_ns) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_STOP;
      msg.reason = stop_hold_reason_;
      msg.target_speed = 0.0F;
    } else if (return_original_lane_blocked_) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_STOP;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_CAR_STOP;
      msg.target_speed = 0.0F;
    } else if (
      locked_vehicle_.active && locked_vehicle_.confirmed && locked_vehicle_.stop_candidate &&
      (!blocking_vehicle_stop_outside_zone_enabled_ || !lane_change_zone_active)) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_STOP;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_CAR_STOP;
      msg.target_speed = 0.0F;
    } else if (stop_sign_slowdown_active_) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_STOP_SIGN;
      msg.target_speed = static_cast<float>(stop_sign_slowdown_target_speed_);
    } else if (traffic_light_slowdown_active_) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_TRAFFIC_LIGHT;
      msg.target_speed = static_cast<float>(traffic_light_slowdown_target_speed_);
    } else if (crosswalk_zone_active) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_CROSSWALK;
      msg.target_speed = static_cast<float>(crosswalk_target_speed_);
    } else if (
      locked_vehicle_.active && locked_vehicle_.confirmed && car_follow_enabled_ &&
      !lane_change_zone_active && !locked_vehicle_.stop_candidate) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_CAR_FOLLOW;
      msg.target_speed = static_cast<float>(follow_target_speed_);
    } else if (lane_change_active_until_ns_ > now_ns) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_NONE;
      msg.target_speed = static_cast<float>(cruise_target_speed_);
    } else if (highway_mode_) {
      msg.command = seame_msgs::msg::LongitudinalCommand::COMMAND_CHANGE;
      msg.reason = seame_msgs::msg::LongitudinalCommand::REASON_HIGHWAY_PROFILE;
      msg.target_speed = static_cast<float>(highway_target_speed_);
    }

    publishParkingZoneStaticCarEvents(parking_zone_active, now_ns);
    if (parking_zone_active) {
      publishParkingSlotOccupancy();
      publishParkingSlotMarkers();
      if (parking_mode_active_ && latest_pose_.has_value()) {
        maybePublishTargetSlot(*latest_pose_);
      }
    }

    longitudinal_cmd_pub_->publish(msg);
  }

  void publishLockedObstacleState()
  {
    seame_msgs::msg::ObstacleState msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    if (!locked_vehicle_.active) {
      msg.track_id = -1;
      msg.class_id = -1;
      msg.class_name = "";
      msg.confidence = 0.0F;
      msg.confirmed = false;
      msg.seen_count = 0U;
      locked_obstacle_state_pub_->publish(msg);
      return;
    }

    msg.track_id = locked_vehicle_.track_id;
    msg.class_id = car_class_id_;
    msg.class_name = className(car_class_id_);
    msg.confidence = static_cast<float>(locked_vehicle_.confidence);
    msg.x_local = static_cast<float>(locked_vehicle_.x_local);
    msg.y_local = static_cast<float>(locked_vehicle_.y_local);
    msg.z_local = static_cast<float>(locked_vehicle_.z_local);
    msg.depth = static_cast<float>(locked_vehicle_.range_m);
    msg.s_obs = static_cast<float>(locked_vehicle_.s_obs);
    msg.d_obs = static_cast<float>(locked_vehicle_.d_obs);
    msg.width_est = static_cast<float>(locked_vehicle_.width_est);
    msg.length_est = static_cast<float>(locked_vehicle_.length_est);
    msg.blocking_candidate = true;
    msg.stop_candidate = locked_vehicle_.stop_candidate;
    msg.ignore_for_lateral = false;
    msg.in_current_lane_band = inLaneBand(locked_vehicle_.d_obs, locked_vehicle_.width_est, 0.0);
    msg.in_left_lane_band = inLaneBand(locked_vehicle_.d_obs, locked_vehicle_.width_est, lane_width_m_);
    msg.in_right_lane_band = inLaneBand(locked_vehicle_.d_obs, locked_vehicle_.width_est, -lane_width_m_);
    msg.confirmed = locked_vehicle_.confirmed;
    msg.seen_count = static_cast<uint32_t>(std::max(0, locked_vehicle_.seen_count));
    msg.yaw = 0.0F;
    msg.range_m = static_cast<float>(locked_vehicle_.range_m);
    locked_obstacle_state_pub_->publish(msg);
  }

  visualization_msgs::msg::Marker makeDeleteAllMarker(const std::string & frame_id, const std::string & ns) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = now();
    marker.header.frame_id = frame_id;
    marker.ns = ns;
    marker.action = visualization_msgs::msg::Marker::DELETEALL;
    return marker;
  }

  builtin_interfaces::msg::Duration markerLifetime(double seconds) const
  {
    const auto ns =
      static_cast<int64_t>(std::llround(std::max(0.0, seconds) * 1000000000.0));
    builtin_interfaces::msg::Duration duration;
    duration.sec = static_cast<int32_t>(ns / 1000000000LL);
    duration.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    return duration;
  }

  void publishLockedObstacleMarkers()
  {
    if (!locked_obstacle_marker_pub_) {
      return;
    }
    visualization_msgs::msg::MarkerArray markers;
    markers.markers.push_back(makeDeleteAllMarker("base_link", "locked_obstacle"));
    if (!locked_vehicle_.active) {
      locked_obstacle_marker_pub_->publish(markers);
      return;
    }

    visualization_msgs::msg::Marker marker;
    marker.header.stamp = now();
    marker.header.frame_id = "base_link";
    marker.ns = "locked_obstacle";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = locked_vehicle_.x_local;
    marker.pose.position.y = locked_vehicle_.y_local;
    marker.pose.position.z = std::max(locked_vehicle_.z_local, 0.0);
    marker.pose.orientation.w = 1.0;
    marker.scale.x =
      locked_marker_use_fixed_box_ ? locked_marker_box_length_m_ : std::max(locked_vehicle_.length_est, 0.05);
    marker.scale.y =
      locked_marker_use_fixed_box_ ? locked_marker_box_width_m_ : std::max(locked_vehicle_.width_est, 0.05);
    marker.scale.z = locked_marker_box_height_m_;
    marker.color.r = locked_vehicle_.stop_candidate ? 1.0F : 1.0F;
    marker.color.g = locked_vehicle_.stop_candidate ? 0.1F : 0.8F;
    marker.color.b = 0.0F;
    marker.color.a = locked_vehicle_.confirmed ? 0.85F : 0.45F;
    marker.lifetime = markerLifetime(car_blocking_window_lifetime_sec_);
    markers.markers.push_back(marker);
    locked_obstacle_marker_pub_->publish(markers);
  }

  std::optional<PathSample> samplePath(double target_s) const
  {
    if (path_.size() < 2) {
      return std::nullopt;
    }
    if (target_s <= path_.front().s) {
      target_s = path_.front().s;
    }
    if (target_s >= path_.back().s) {
      target_s = path_.back().s;
    }
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
      const auto & a = path_[i];
      const auto & b = path_[i + 1];
      if (target_s < a.s || target_s > b.s) {
        continue;
      }
      const double seg_len = std::max(1e-6, b.s - a.s);
      const double t = std::clamp((target_s - a.s) / seg_len, 0.0, 1.0);
      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double norm = std::max(1e-6, std::hypot(dx, dy));
      return PathSample{
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        -dy / norm,
        dx / norm};
    }
    const auto & p = path_.back();
    return PathSample{p.x, p.y, 0.0, 1.0};
  }

  void publishCarBlockingWindowMarkers()
  {
    if (!car_blocking_window_marker_pub_) {
      return;
    }
    visualization_msgs::msg::MarkerArray markers;
    markers.markers.push_back(makeDeleteAllMarker("map", "car_blocking_window"));
    if (!latest_pose_.has_value() || path_.size() < 2) {
      car_blocking_window_marker_pub_->publish(markers);
      return;
    }

    const auto ego_proj = projectEgoIfPossible(latest_pose_);
    if (!ego_proj.has_value()) {
      car_blocking_window_marker_pub_->publish(markers);
      return;
    }

    const double start_s = ego_proj->s + car_min_s_ahead_m_;
    const double end_s = std::min(ego_proj->s + car_blocking_s_max_m_, path_.back().s);
    if (end_s <= start_s) {
      car_blocking_window_marker_pub_->publish(markers);
      return;
    }

    visualization_msgs::msg::Marker outline;
    outline.header.stamp = now();
    outline.header.frame_id = "map";
    outline.ns = "car_blocking_window";
    outline.id = 1;
    outline.type = visualization_msgs::msg::Marker::LINE_STRIP;
    outline.action = visualization_msgs::msg::Marker::ADD;
    outline.pose.orientation.w = 1.0;
    outline.scale.x = 0.025;
    outline.color.r = 0.0F;
    outline.color.g = 0.75F;
    outline.color.b = 1.0F;
    outline.color.a = 0.85F;
    outline.lifetime = markerLifetime(car_blocking_window_lifetime_sec_);

    std::vector<geometry_msgs::msg::Point> left;
    std::vector<geometry_msgs::msg::Point> right;
    const double half_width = car_current_lane_half_width_m_ + car_width_overlap_margin_m_;
    for (double s = start_s; s <= end_s + 1e-6; s += car_blocking_window_ds_) {
      const auto sample = samplePath(s);
      if (!sample.has_value()) {
        continue;
      }
      geometry_msgs::msg::Point p_left;
      p_left.x = sample->x + sample->nx * half_width;
      p_left.y = sample->y + sample->ny * half_width;
      p_left.z = 0.03;
      left.push_back(p_left);

      geometry_msgs::msg::Point p_right;
      p_right.x = sample->x - sample->nx * half_width;
      p_right.y = sample->y - sample->ny * half_width;
      p_right.z = 0.03;
      right.push_back(p_right);
    }
    if (left.size() >= 2 && right.size() >= 2) {
      for (const auto & point : left) {
        outline.points.push_back(point);
      }
      for (auto it = right.rbegin(); it != right.rend(); ++it) {
        outline.points.push_back(*it);
      }
      outline.points.push_back(left.front());
      markers.markers.push_back(outline);
    }

    car_blocking_window_marker_pub_->publish(markers);
  }

  void publishParkingSlotMarkers()
  {
    if (!parking_slot_marker_pub_) {
      return;
    }
    visualization_msgs::msg::MarkerArray markers;
    markers.markers.push_back(makeDeleteAllMarker("map", "parking_slots"));
    for (size_t i = 0; i < parking_slot_boxes_.size(); ++i) {
      const auto & box = parking_slot_boxes_[i];
      visualization_msgs::msg::Marker marker;
      marker.header.stamp = now();
      marker.header.frame_id = "map";
      marker.ns = "parking_slots";
      marker.id = static_cast<int>(i);
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position.x = 0.5 * (box.x_min + box.x_max);
      marker.pose.position.y = 0.5 * (box.y_min + box.y_max);
      marker.pose.position.z = 0.01;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = std::abs(box.x_max - box.x_min);
      marker.scale.y = std::abs(box.y_max - box.y_min);
      marker.scale.z = 0.02;
      const int8_t state = i < parking_slot_state_.size() ? parking_slot_state_[i] : kParkingSlotUnknown;
      if (state == kParkingSlotOccupied) {
        marker.color.r = 1.0F;
        marker.color.g = 0.15F;
        marker.color.b = 0.05F;
      } else if (state == kParkingSlotFree) {
        marker.color.r = 0.1F;
        marker.color.g = 0.9F;
        marker.color.b = 0.25F;
      } else {
        marker.color.r = 0.6F;
        marker.color.g = 0.6F;
        marker.color.b = 0.6F;
      }
      marker.color.a = 0.35F;
      marker.lifetime = markerLifetime(0.5);
      markers.markers.push_back(marker);
    }
    parking_slot_marker_pub_->publish(markers);
  }

  bool inLaneBand(double d, double width, double center) const
  {
    const double half_width = std::max(0.02, width * 0.5);
    return std::abs(d - center) <= car_current_lane_half_width_m_ + half_width + car_width_overlap_margin_m_ &&
           half_width >= car_min_lane_overlap_m_;
  }

  void publishEvents(
    const std::vector<EventCandidate> & events, int64_t now_ns, const std::optional<Pose2d> & pose)
  {
    if (!detection_event_pub_) {
      return;
    }
    if (!pose.has_value()) {
      event_counts_.clear();
      return;
    }
    std::unordered_set<std::string> touched_keys;
    for (const auto & event : events) {
      const auto map_xy = transformBlToMap(event.x_bl, event.y_bl, *pose);
      const int qx = static_cast<int>(std::llround(map_xy.first / detection_event_pos_quant_m_));
      const int qy = static_cast<int>(std::llround(map_xy.second / detection_event_pos_quant_m_));
      const auto key_prefix = std::to_string(event.class_id) + ":";
      const auto canonical_key = key_prefix + std::to_string(qx) + ":" + std::to_string(qy);

      std::string match_key;
      int best_count = -1;
      for (int dx = -detection_event_neighbor_cells_; dx <= detection_event_neighbor_cells_; ++dx) {
        for (int dy = -detection_event_neighbor_cells_; dy <= detection_event_neighbor_cells_; ++dy) {
          const auto candidate_key = key_prefix + std::to_string(qx + dx) + ":" + std::to_string(qy + dy);
          auto it = event_counts_.find(candidate_key);
          if (it != event_counts_.end() && it->second > best_count) {
            best_count = it->second;
            match_key = candidate_key;
          }
        }
      }

      std::string key = canonical_key;
      if (!match_key.empty() && touched_keys.count(match_key) > 0) {
        key = match_key;
      } else if (!match_key.empty() && match_key != canonical_key) {
        const int prev_count = event_counts_[match_key];
        event_counts_.erase(match_key);
        event_counts_[canonical_key] = std::max(event_counts_[canonical_key], prev_count);
      }

      if (touched_keys.count(key) == 0) {
        event_counts_[key] = std::min(eventConfirmNeeded(event.class_id), event_counts_[key] + 1);
        touched_keys.insert(key);
      }
      if (event_counts_[key] < eventConfirmNeeded(event.class_id)) {
        continue;
      }

      bool skip_publish = false;
      for (int dx = -detection_event_neighbor_cells_; dx <= detection_event_neighbor_cells_ && !skip_publish; ++dx) {
        for (int dy = -detection_event_neighbor_cells_; dy <= detection_event_neighbor_cells_; ++dy) {
          const auto near_key = key_prefix + std::to_string(qx + dx) + ":" + std::to_string(qy + dy);
          const auto last_it = event_last_publish_ns_.find(near_key);
          if (
            last_it != event_last_publish_ns_.end() &&
            (now_ns - last_it->second) < static_cast<int64_t>(detection_event_cooldown_sec_ * kNsPerSec)) {
            skip_publish = true;
            break;
          }
        }
      }
      if (skip_publish) {
        continue;
      }
      event_last_publish_ns_[key] = now_ns;

      std::ostringstream payload;
      payload << event.label << "," << std::fixed << std::setprecision(2) << map_xy.first << "," << map_xy.second;
      std_msgs::msg::String msg;
      msg.data = payload.str();
      detection_event_pub_->publish(msg);
    }
    if (!event_counts_.empty()) {
      for (auto it = event_counts_.begin(); it != event_counts_.end();) {
        if (touched_keys.count(it->first) == 0) {
          it = event_counts_.erase(it);
        } else {
          ++it;
        }
      }
    }
  }

  int eventConfirmNeeded(int class_id) const
  {
    const int base = std::max(1, detection_event_min_confirm_frames_);
    if (lane_change_class_ids_.count(class_id)) {
      return 1;
    }
    if (path_stop_class_ids_.count(class_id)) {
      return std::max(base, pedestrian_confirm_frames_);
    }
    if (stop_class_ids_.count(class_id)) {
      return std::max(base, stop_confirm_frames_);
    }
    if (crosswalk_class_ids_.count(class_id)) {
      return std::max(base, crosswalk_confirm_frames_);
    }
    if (park_class_ids_.count(class_id)) {
      return std::max(base, parking_sign_confirm_frames_);
    }
    return base;
  }

  void publishZoneEventOnRise(const std::string & label, bool prev, bool current, int64_t now_ns)
  {
    if (!detection_event_pub_ || prev || !current || !latest_pose_.has_value()) {
      return;
    }
    const auto it = zone_event_last_publish_ns_.find(label);
    if (
      it != zone_event_last_publish_ns_.end() &&
      (now_ns - it->second) < static_cast<int64_t>(detection_event_cooldown_sec_ * kNsPerSec)) {
      return;
    }
    zone_event_last_publish_ns_[label] = now_ns;
    std_msgs::msg::String msg;
    msg.data = label + "," + std::to_string(latest_pose_->x) + "," + std::to_string(latest_pose_->y);
    detection_event_pub_->publish(msg);
  }

  std::string detections_topic_;
  std::string longitudinal_cmd_topic_;
  std::string path_topic_;
  std::string pf_pose_topic_;
  std::string traffic_color_topic_;
  std::string stopline_points_topic_;
  std::string zone_states_topic_;
  std::string detection_event_topic_;
  std::string locked_obstacle_state_topic_;
  std::string parking_sign_topic_;
  std::string parking_mode_enter_topic_;
  std::string parking_mode_exit_topic_;
  std::string parking_slot_occupancy_topic_;
  std::string parking_target_slot_topic_;
  std::string locked_obstacle_marker_topic_;
  std::string car_blocking_window_marker_topic_;
  std::string parking_slot_marker_topic_;

  bool publish_detection_event_topic_ = true;
  bool publish_locked_obstacle_markers_ = false;
  bool publish_car_blocking_window_markers_ = false;
  bool publish_parking_slot_markers_ = false;
  bool locked_marker_use_fixed_box_ = true;
  bool use_path_roi_ = true;
  bool near_path_enabled_ = true;
  bool lights_stop_enabled_ = true;
  bool car_follow_enabled_ = true;
  bool parking_slot_occupancy_enabled_ = false;
  bool car_require_forward_detection_ = true;
  bool parking_sign_rearm_on_miss_ = false;
  bool projection_strict_path_order_ = true;
  bool projection_allow_unseeded_full_search_ = false;
  bool use_path_sign_roi_ = false;
  bool stop_sign_use_stopline_stop_ = false;
  bool traffic_light_use_stopline_stop_ = false;
  bool blocking_vehicle_stop_outside_zone_enabled_ = false;

  double publish_rate_hz_ = 20.0;
  double detections_timeout_sec_ = 0.8;
  double pose_sync_tolerance_sec_ = 0.15;
  double pose_buffer_sec_ = 2.0;
  double zone_states_timeout_sec_ = 0.5;
  double locked_marker_box_length_m_ = 0.37;
  double locked_marker_box_width_m_ = 0.20;
  double locked_marker_box_height_m_ = 0.18;
  double car_blocking_window_lifetime_sec_ = 0.40;
  double car_blocking_window_ds_ = 0.05;
  double lane_width_m_ = 0.35;
  double roi_margin_m_ = -0.03;
  double path_stop_roi_margin_m_ = 0.08;
  double s_min_ = 0.15;
  double s_max_ = 1.4;
  double path_stop_s_max_ = 0.8;
  int64_t search_window_ = 200;
  double resample_ds_ = 0.05;
  double projection_ego_x_bl_ = 0.0;
  double projection_ego_y_bl_ = 0.0;
  double projection_initial_search_max_s_ = 2.0;
  double projection_stale_recovery_back_m_ = 0.3;
  double projection_stale_recovery_forward_m_ = 1.2;
  double projection_seed_stale_timeout_sec_ = 1.0;
  int projection_max_index_advance_per_cycle_ = 12;
  int projection_max_index_backtrack_per_cycle_ = 4;
  double sign_roi_x_m_ = 0.5;
  double stop_sign_roi_x_m_ = 0.5;
  double highway_enter_roi_x_m_ = 0.5;
  double highway_exit_roi_x_m_ = 0.5;
  double generic_sign_roi_x_m_ = 0.5;
  double lights_roi_x_m_ = 0.6;
  double sign_roi_y_m_ = 1.4;
  double park_sign_roi_x_m_ = 1.0;
  double park_sign_roi_y_m_ = 1.4;
  double crosswalk_sign_roi_x_m_ = 1.0;
  double crosswalk_sign_roi_y_m_ = 1.4;
  double crosswalk_release_margin_m_ = 1.0;
  double crosswalk_fallback_distance_m_ = 1.2;
  double parking_zone_target_speed_ = 20.0;
  double parking_zone_exit_reset_sec_ = 2.0;
  double stop_sign_detection_s_max_m_ = 1.5;
  double traffic_light_detection_s_max_m_ = 1.0;
  double parking_sign_detection_s_max_m_ = 1.1;
  double crosswalk_sign_detection_s_max_m_ = 1.2;
  double highway_enter_sign_detection_s_max_m_ = 1.0;
  double highway_exit_sign_detection_s_max_m_ = 1.0;
  double generic_sign_detection_s_max_m_ = 1.2;
  double sign_event_s_max_m_ = 0.0;
  double sign_detection_d_half_m_ = 0.8;
  double stop_sign_slowdown_start_s_m_ = 1.2;
  double stop_sign_stop_s_m_ = 0.65;
  double stop_sign_slowdown_start_x_m_ = 1.2;
  double stop_sign_stop_x_m_ = 0.6;
  double stopline_stop_x_m_ = 0.6;
  double stopline_min_x_m_ = 0.05;
  double stopline_max_x_m_ = 1.5;
  double stopline_y_half_m_ = 0.28;
  double stopline_stale_timeout_sec_ = 0.20;
  int stopline_confirm_frames_ = 1;
  double stop_sign_pending_timeout_sec_ = 5.0;
  double stop_sign_slowdown_target_speed_ = 15.0;
  double traffic_light_stop_s_m_ = 0.65;
  double traffic_light_slowdown_start_s_m_ = 1.0;
  double traffic_light_stop_hold_sec_ = 0.3;
  double traffic_light_pending_timeout_sec_ = 5.0;
  int traffic_light_stopline_confirm_frames_ = 1;
  double traffic_light_slowdown_target_speed_ = 15.0;
  double blocking_suppress_after_lane_change_sec_ = 8.0;

  int car_class_id_ = 10;
  double car_min_score_ = 0.6;
  double car_box_length_m_ = 0.40;
  double car_box_width_m_ = 0.20;
  double car_box_height_m_ = 0.18;
  double car_max_projection_distance_m_ = 0.5;
  double car_max_range_m_ = 1.6;
  double car_min_s_ahead_m_ = 0.15;
  double car_blocking_s_max_m_ = 1.2;
  double car_stop_s_max_m_ = 0.6;
  double car_min_forward_x_m_ = 0.05;
  double car_current_lane_half_width_m_ = 0.12;
  double car_width_overlap_margin_m_ = 0.02;
  double car_min_lane_overlap_m_ = 0.0;
  int car_blocking_confirm_frames_ = 3;
  double obstacle_hold_sec_ = 1.0;
  double blocking_count_hold_sec_ = 0.4;

  int stop_confirm_frames_ = 3;
  int pedestrian_confirm_frames_ = 3;
  int crosswalk_confirm_frames_ = 3;
  int parking_sign_confirm_frames_ = 3;
  double stop_hold_sec_ = 3.0;
  double stop_cooldown_sec_ = 4.0;
  double pedestrian_hold_sec_ = 2.0;
  double crosswalk_max_hold_sec_ = 5.0;
  double lane_change_max_hold_sec_ = 7.0;
  double cruise_target_speed_ = 35.0;
  double crosswalk_target_speed_ = 20.0;
  double highway_target_speed_ = 45.0;
  double follow_target_speed_ = 20.0;

  int detection_event_min_confirm_frames_ = 3;
  double detection_event_cooldown_sec_ = 6.0;
  double detection_event_pos_quant_m_ = 0.18;
  int detection_event_neighbor_cells_ = 1;

  double parking_slot_min_score_ = 0.6;
  double parking_slot_max_range_m_ = 2.0;
  int parking_slot_occupied_confirm_frames_ = 3;
  int parking_slot_free_confirm_frames_ = 3;
  double parking_slot_observation_window_m_ = 1.0;
  double parking_slot_box_margin_x_m_ = -0.05;
  double parking_slot_box_margin_y_m_ = 0.05;
  double parking_target_slot_min_ahead_m_ = 0.0;

  std::unordered_set<int> lane_change_class_ids_;
  std::unordered_set<int> lights_class_ids_;
  std::unordered_set<int> stop_class_ids_;
  std::unordered_set<int> highway_enter_class_ids_;
  std::unordered_set<int> highway_exit_class_ids_;
  std::unordered_set<int> crosswalk_class_ids_;
  std::unordered_set<int> path_stop_class_ids_;
  std::unordered_set<int> park_class_ids_;
  std::unordered_set<int> traffic_light_stop_colors_;
  std::unordered_set<int> traffic_light_stop_class_ids_;
  std::unordered_set<int> traffic_light_slowdown_class_ids_;
  std::unordered_set<int> traffic_light_green_class_ids_;

  std::vector<Box2d> crosswalk_zone_boxes_;
  std::vector<Box2d> parking_sign_zone_boxes_;
  std::vector<Box2d> parking_slot_boxes_;
  std::vector<int8_t> parking_slot_state_;
  std::vector<int> parking_slot_occ_counts_;
  std::vector<int> parking_slot_free_counts_;
  bool prev_in_parking_zone_ = false;
  static constexpr int64_t kUnsetTimeNs = std::numeric_limits<int64_t>::min() / 4;
  int64_t parking_zone_inactive_since_ns_ = kUnsetTimeNs;
  std::vector<bool> parking_zone_static_event_sent_;

  std::vector<PathPoint> path_;
  PathSignature last_path_signature_;
  std::optional<int> last_ego_seg_;
  std::optional<double> last_ego_s_;
  int64_t last_ego_projection_ns_ = 0;
  std::optional<double> crosswalk_release_s_;
  std::optional<double> stopline_min_x_;

  std::vector<PathPoint> original_lane_path_;
  std::optional<int> last_original_lane_seg_;
  bool patch_return_phase_active_ = false;
  int64_t patch_return_phase_ns_ = 0;
  int return_original_lane_stop_count_ = 0;
  int return_original_lane_clear_count_ = 0;
  bool return_original_lane_blocked_ = false;

  std::string original_lane_reference_path_topic_;
  std::string patch_return_phase_topic_;
  std::string patch_return_blocked_topic_;
  double patch_return_phase_timeout_sec_ = 0.8;
  bool return_original_lane_stop_enabled_ = true;
  double return_original_lane_stop_s_min_m_ = 0.05;
  double return_original_lane_stop_s_max_m_ = 1.6;
  double return_original_lane_half_width_m_ = 0.18;
  double return_original_lane_min_overlap_m_ = 0.08;
  int return_original_lane_stop_confirm_frames_ = 2;
  int return_original_lane_clear_confirm_frames_ = 3;

  std::deque<Pose2d> pose_buffer_;
  std::optional<Pose2d> latest_pose_;
  seame_msgs::msg::ZoneStates zone_states_;
  seame_msgs::msg::ZoneStates prev_zone_states_;
  int latest_traffic_color_ = -1;
  int64_t latest_traffic_color_ns_ = 0;
  int64_t zone_valid_ns_ = std::numeric_limits<int64_t>::min() / 4;
  int64_t last_det_ns_ = std::numeric_limits<int64_t>::min() / 4;
  int64_t last_stopline_ns_ = 0;

  int stop_count_ = 0;
  int pedestrian_count_ = 0;
  int crosswalk_count_ = 0;
  int lane_change_count_ = 0;
  int parking_sign_count_ = 0;
  int car_blocking_count_ = 0;
  bool parking_sign_published_ = false;
  bool parking_mode_active_ = false;
  bool highway_mode_ = false;
  bool target_slot_published_ = false;
  int8_t target_slot_id_ = 0;
  int8_t latest_target_slot_ = 0;

  int64_t stop_active_until_ns_ = 0;
  int64_t stop_cooldown_until_ns_ = 0;
  uint8_t stop_hold_reason_ = seame_msgs::msg::LongitudinalCommand::REASON_STOP_SIGN;
  int64_t pedestrian_active_until_ns_ = 0;
  int64_t crosswalk_active_until_ns_ = 0;
  int64_t lane_change_active_until_ns_ = 0;
  int64_t traffic_light_stop_until_ns_ = 0;
  int64_t car_blocking_active_until_ns_ = 0;
  int64_t blocking_suppress_until_ns_ = 0;
  bool stop_sign_pending_ = false;
  int64_t stop_sign_pending_until_ns_ = 0;
  int stopline_stop_confirm_count_ = 0;
  bool stop_sign_slowdown_active_ = false;
  bool traffic_light_pending_ = false;
  int64_t traffic_light_pending_until_ns_ = 0;
  int traffic_light_stopline_confirm_count_ = 0;
  bool traffic_light_slowdown_active_ = false;
  int traffic_light_slowdown_color_ = -1;

  LockedVehicle locked_vehicle_;

  std::unordered_map<std::string, int> event_counts_;
  std::unordered_map<std::string, int64_t> event_last_publish_ns_;
  std::unordered_map<std::string, int64_t> zone_event_last_publish_ns_;

  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr detections_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr traffic_color_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr stopline_sub_;
  rclcpp::Subscription<seame_msgs::msg::ZoneStates>::SharedPtr zone_states_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_enter_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_exit_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr original_lane_path_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr patch_return_phase_sub_;

  rclcpp::Publisher<seame_msgs::msg::LongitudinalCommand>::SharedPtr longitudinal_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr detection_event_pub_;
  rclcpp::Publisher<seame_msgs::msg::ObstacleState>::SharedPtr locked_obstacle_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr parking_sign_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr patch_return_blocked_pub_;
  rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr parking_slot_occupancy_pub_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr parking_target_slot_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr locked_obstacle_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr car_blocking_window_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr parking_slot_marker_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace perception_2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true);
  rclcpp::spin(std::make_shared<perception_2::ObstacleRoiFilterCpp>(options));
  rclcpp::shutdown();
  return 0;
}
