#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <seame_msgs/msg/obstacle_state.hpp>
#include <seame_msgs/msg/zone_states.hpp>

#include <tinyxml2.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <algorithm>
#include <deque>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <queue>
#include <limits>
#include <fstream>
#include <optional>
#include <filesystem>
#include <functional>
#include <sstream>

// ============================
// CONFIG (코드 상수)
// ============================
static const std::string FRAME_ID     = "map";
static const std::string DEFAULT_START_NODE_ID = "91";
static const std::string DEFAULT_GOAL_NODE_ID  = "187";

static const double RESAMPLE_DS = 0.03;      // [m]
static const double PUBLISH_RATE_HZ = 2.0;   // publish / stamp refresh
static const std::string GLOBAL_PATH_TOPIC  = "/global_path";    // 원본 reference (불변)
static const std::string CONTROL_PATH_TOPIC = "/control_path";   // 제어용 (patch 반영)
static const std::string PATCH_PATH_TOPIC   = "/planning/patch_path";

// 로딩 실패 시 재시도 주기
static const double RELOAD_RETRY_SEC = 1.0;

// ============================

struct NodeXY {
  double x{0.0};
  double y{0.0};
};

struct Edge {
  std::string to;
  double w{0.0};
};

struct EdgeKey {
  std::string src;
  std::string dst;
  bool operator==(const EdgeKey& o) const noexcept {
    return src == o.src && dst == o.dst;
  }
};

struct EdgeKeyHash {
  std::size_t operator()(const EdgeKey& k) const noexcept {
    const std::size_t h1 = std::hash<std::string>()(k.src);
    const std::size_t h2 = std::hash<std::string>()(k.dst);
    return h1 ^ (h2 << 1);
  }
};

static double dist2d(double ax, double ay, double bx, double by) {
  const double dx = ax - bx;
  const double dy = ay - by;
  return std::sqrt(dx*dx + dy*dy);
}

static double angle_rad(const NodeXY& A, const NodeXY& B, const NodeXY& C) {
  const double v1x = B.x - A.x;
  const double v1y = B.y - A.y;
  const double v2x = C.x - B.x;
  const double v2y = C.y - B.y;
  const double n1 = std::hypot(v1x, v1y);
  const double n2 = std::hypot(v2x, v2y);
  if (n1 < 1e-9 || n2 < 1e-9) return 0.0;

  const double dot = v1x * v2x + v1y * v2y;
  double c = dot / (n1 * n2);
  c = std::max(-1.0, std::min(1.0, c));
  return std::acos(c);
}

static std::vector<NodeXY> chaikin_smooth(const std::vector<NodeXY>& pts, int iterations)
{
  if (pts.size() < 3 || iterations <= 0) {
    return pts;
  }
  std::vector<NodeXY> cur = pts;
  for (int it = 0; it < iterations; ++it) {
    if (cur.size() < 3) break;
    std::vector<NodeXY> next;
    next.reserve(cur.size() * 2);
    next.push_back(cur.front());
    for (size_t i = 0; i + 1 < cur.size(); ++i) {
      const auto& p0 = cur[i];
      const auto& p1 = cur[i + 1];
      NodeXY q{0.75 * p0.x + 0.25 * p1.x, 0.75 * p0.y + 0.25 * p1.y};
      NodeXY r{0.25 * p0.x + 0.75 * p1.x, 0.25 * p0.y + 0.75 * p1.y};
      next.push_back(q);
      next.push_back(r);
    }
    next.push_back(cur.back());
    cur = std::move(next);
  }
  return cur;
}

static std::vector<NodeXY> catmull_rom_spline(
  const std::vector<NodeXY>& pts,
  double sample_ds,
  double alpha)
{
  if (pts.size() < 4 || sample_ds <= 1e-6) {
    return pts;
  }

  auto tj = [&](const NodeXY& a, const NodeXY& b, double t) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double d = std::sqrt(dx * dx + dy * dy);
    return t + std::pow(d, alpha);
  };

  auto interp = [](const NodeXY& a, const NodeXY& b, double t, double ta, double tb) {
    if (std::abs(tb - ta) < 1e-9) return a;
    const double w = (t - ta) / (tb - ta);
    return NodeXY{
      a.x + (b.x - a.x) * w,
      a.y + (b.y - a.y) * w
    };
  };

  std::vector<NodeXY> out;
  out.reserve(pts.size() * 4);

  const size_t n = pts.size();
  for (size_t i = 0; i + 1 < n; ++i) {
    const NodeXY& p0 = (i == 0) ? pts[i] : pts[i - 1];
    const NodeXY& p1 = pts[i];
    const NodeXY& p2 = pts[i + 1];
    const NodeXY& p3 = (i + 2 < n) ? pts[i + 2] : pts[i + 1];

    double t0 = 0.0;
    double t1 = tj(p0, p1, t0);
    double t2 = tj(p1, p2, t1);
    double t3 = tj(p2, p3, t2);
    if (t2 - t1 < 1e-9) {
      if (out.empty()) out.push_back(p1);
      out.push_back(p2);
      continue;
    }

    const double seg_len = dist2d(p1.x, p1.y, p2.x, p2.y);
    const int num = std::max(2, static_cast<int>(std::ceil(seg_len / sample_ds)));

    for (int k = 0; k < num; ++k) {
      if (i > 0 && k == 0) continue;  // avoid duplicate at segment boundary
      const double u = static_cast<double>(k) / static_cast<double>(num - 1);
      const double t = t1 + (t2 - t1) * u;

      const NodeXY A1 = interp(p0, p1, t, t0, t1);
      const NodeXY A2 = interp(p1, p2, t, t1, t2);
      const NodeXY A3 = interp(p2, p3, t, t2, t3);

      const NodeXY B1 = interp(A1, A2, t, t0, t2);
      const NodeXY B2 = interp(A2, A3, t, t1, t3);

      const NodeXY C = interp(B1, B2, t, t1, t2);
      out.push_back(C);
    }
  }
  return out;
}

static std::vector<NodeXY> bspline_smooth(
  const std::vector<NodeXY>& pts,
  double sample_ds)
{
  if (pts.size() < 4 || sample_ds <= 1e-6) {
    return pts;
  }

  std::vector<NodeXY> ctrl;
  ctrl.reserve(pts.size() + 6);
  ctrl.push_back(pts.front());
  ctrl.push_back(pts.front());
  ctrl.push_back(pts.front());
  for (const auto& p : pts) ctrl.push_back(p);
  ctrl.push_back(pts.back());
  ctrl.push_back(pts.back());
  ctrl.push_back(pts.back());

  std::vector<NodeXY> out;
  out.reserve(pts.size() * 4);

  auto bspline_point = [](const NodeXY& p0, const NodeXY& p1,
                          const NodeXY& p2, const NodeXY& p3, double t) {
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double b0 = (-t3 + 3.0 * t2 - 3.0 * t + 1.0) / 6.0;
    const double b1 = (3.0 * t3 - 6.0 * t2 + 4.0) / 6.0;
    const double b2 = (-3.0 * t3 + 3.0 * t2 + 3.0 * t + 1.0) / 6.0;
    const double b3 = t3 / 6.0;
    return NodeXY{
      b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
      b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y
    };
  };

  for (size_t i = 0; i + 3 < ctrl.size(); ++i) {
    const NodeXY& p0 = ctrl[i];
    const NodeXY& p1 = ctrl[i + 1];
    const NodeXY& p2 = ctrl[i + 2];
    const NodeXY& p3 = ctrl[i + 3];

    const double seg_len = dist2d(p1.x, p1.y, p2.x, p2.y);
    const int num = std::max(2, static_cast<int>(std::ceil(seg_len / sample_ds)));
    for (int k = 0; k < num; ++k) {
      if (i > 0 && k == 0) continue;
      const double t = static_cast<double>(k) / static_cast<double>(num - 1);
      out.push_back(bspline_point(p0, p1, p2, p3, t));
    }
  }
  return out;
}

// ---- XML helpers (namespace/prefix-safe) ----
static std::string local_name(const char* name)
{
  if (!name) return {};
  std::string s(name);
  auto pos = s.find_last_of(':');
  if (pos != std::string::npos) return s.substr(pos + 1);
  return s;
}

static tinyxml2::XMLElement* first_child_by_local(tinyxml2::XMLElement* parent, const std::string& want)
{
  if (!parent) return nullptr;
  for (auto* e = parent->FirstChildElement(); e; e = e->NextSiblingElement()) {
    if (local_name(e->Name()) == want) return e;
  }
  return nullptr;
}

static std::vector<tinyxml2::XMLElement*> children_by_local(tinyxml2::XMLElement* parent, const std::string& want)
{
  std::vector<tinyxml2::XMLElement*> out;
  if (!parent) return out;
  for (auto* e = parent->FirstChildElement(); e; e = e->NextSiblingElement()) {
    if (local_name(e->Name()) == want) out.push_back(e);
  }
  return out;
}

static std::string resolve_graphml_path_default()
{
  namespace fs = std::filesystem;
  try {
    const auto share = ament_index_cpp::get_package_share_directory("perception");
    fs::path p = fs::path(share) / "maps" / "lab_track_v1.graphml";
    if (fs::exists(p)) {
      return p.string();
    }
  } catch (...) {
  }
  return std::string("lab_track_v1.graphml");
}

static std::string resolve_repo_relative_path(
  const std::string& config_file_path,
  const std::string& raw_path)
{
  namespace fs = std::filesystem;

  if (raw_path.empty()) {
    return raw_path;
  }

  fs::path path(raw_path);
  if (path.is_absolute() || fs::exists(path)) {
    return path.lexically_normal().string();
  }

  fs::path config_path(config_file_path);
  if (!config_path.empty()) {
    const fs::path repo_root =
      config_path.parent_path().parent_path().parent_path();
    const fs::path repo_candidate = repo_root / path;
    return repo_candidate.lexically_normal().string();
  }

  return path.lexically_normal().string();
}

// ============================
// PathProgressTracker (edge_tracker.py KEEP_LANE 1:1 이식)
// ============================
// cached_path_ + cached_node_ids_ + /global_pose 를 입력으로 받아 nearest path
// index 와 lane_change_node_ranges 멤버십 (in_lane_change_zone) 을 계산한다.
// CHANGING-mode 는 사용처가 없어 폐기 (사용시 git history 참조).
class PathProgressTracker
{
public:
  struct Config {
    int    window_size{80};
    int    jump_max{80};
    double reacquire_dist_threshold{1.0};
    std::vector<std::pair<int, int>> lane_change_node_ranges;
    std::vector<std::pair<int, int>> highway_node_ranges;
    std::vector<std::pair<int, int>> highway_enter_gate_node_ranges;
    std::vector<std::pair<int, int>> tunnel_node_ranges;
    std::vector<std::pair<int, int>> fog_node_ranges;
    std::vector<std::pair<int, int>> ramp_node_ranges;
    std::unordered_set<int> crosswalk_node_ids;
    // pose-based box 평가. 각 box = [x1, y1, x2, y2] (대각 두 꼭짓점, 순서 무관).
    std::vector<std::array<double, 4>> parking_zone_boxes;
  };

  struct ZoneResult {
    bool in_lane_change_zone{false};
    bool in_highway_zone{false};
    bool in_tunnel_zone{false};
    bool in_fog_zone{false};
    bool in_ramp_zone{false};
    bool in_crosswalk_zone{false};
    bool in_parking_zone{false};
    bool in_highway_enter_gate_zone{false};
    bool valid{false};
  };

  void set_config(const Config& cfg) { cfg_ = cfg; }

  void set_path(const std::vector<geometry_msgs::msg::Point>& pts,
                const std::vector<int>& node_ids)
  {
    points_ = pts;
    node_ids_ = node_ids;
    prev_index_.reset();
  }

  bool empty() const { return points_.empty(); }

  // returns ZoneResult{zone bools..., valid}
  ZoneResult on_pose(double x, double y)
  {
    if (points_.empty()) return {};

    auto nearest = find_nearest_index(x, y);
    int idx = nearest.first;
    double dist2 = nearest.second;
    if (idx < 0) return {};

    const double dist = std::sqrt(dist2);
    if (cfg_.reacquire_dist_threshold > 0.0 && dist > cfg_.reacquire_dist_threshold) {
      auto g = global_search(x, y);
      if (g.first < 0) return {};
      idx = g.first;
    }

    if (prev_index_.has_value() && cfg_.jump_max > 0) {
      const int prev = prev_index_.value();
      if (std::abs(idx - prev) > cfg_.jump_max) {
        idx = (idx > prev) ? (prev + cfg_.jump_max) : (prev - cfg_.jump_max);
        idx = std::max(0, std::min(idx, static_cast<int>(points_.size()) - 1));
      }
    }

    prev_index_ = idx;

    int node_id = -1;
    if (!node_ids_.empty() && node_ids_.size() == points_.size()) {
      node_id = node_ids_[static_cast<size_t>(idx)];
    }
    const bool in_lc = (node_id >= 0)
      && node_in_any_range(node_id, cfg_.lane_change_node_ranges);
    const bool in_hw = (node_id >= 0)
      && node_in_any_range(node_id, cfg_.highway_node_ranges);
    const bool in_hw_enter_gate = cfg_.highway_enter_gate_node_ranges.empty()
      || ((node_id >= 0) && node_in_any_range(node_id, cfg_.highway_enter_gate_node_ranges));
    const bool in_tunnel = (node_id >= 0)
      && node_in_any_range(node_id, cfg_.tunnel_node_ranges);
    const bool in_fog = (node_id >= 0)
      && node_in_any_range(node_id, cfg_.fog_node_ranges);
    const bool in_ramp = (node_id >= 0)
      && node_in_any_range(node_id, cfg_.ramp_node_ranges);
    const bool in_cw = (node_id >= 0) && cfg_.crosswalk_node_ids.count(node_id) > 0;
    // parking 은 path 무관 pose-based box 평가.
    const bool in_parking = point_in_any_box(x, y, cfg_.parking_zone_boxes);
    return {in_lc, in_hw, in_tunnel, in_fog, in_ramp, in_cw, in_parking, in_hw_enter_gate, true};
  }

private:
  std::pair<int, double> find_nearest_index(double x, double y) const
  {
    if (!prev_index_.has_value()) return global_search(x, y);
    const int n = static_cast<int>(points_.size());
    if (n == 0) return {-1, 0.0};
    const int w = std::max(1, cfg_.window_size);
    const int start = std::max(0, prev_index_.value() - w);
    const int end = std::min(n - 1, prev_index_.value() + w);
    return window_search(x, y, start, end);
  }

  std::pair<int, double> global_search(double x, double y) const
  {
    int best_idx = -1;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < points_.size(); ++i) {
      const double dx = points_[i].x - x;
      const double dy = points_[i].y - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) { best_d2 = d2; best_idx = static_cast<int>(i); }
    }
    return {best_idx, best_d2};
  }

  std::pair<int, double> window_search(double x, double y, int start, int end) const
  {
    int best_idx = -1;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (int i = start; i <= end; ++i) {
      const double dx = points_[static_cast<size_t>(i)].x - x;
      const double dy = points_[static_cast<size_t>(i)].y - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) { best_d2 = d2; best_idx = i; }
    }
    return {best_idx, best_d2};
  }

  static bool node_in_any_range(
    int node_id,
    const std::vector<std::pair<int, int>>& ranges)
  {
    for (const auto& r : ranges) {
      if (r.first <= node_id && node_id <= r.second) return true;
    }
    return false;
  }

  static bool point_in_any_box(
    double x, double y,
    const std::vector<std::array<double, 4>>& boxes)
  {
    for (const auto& b : boxes) {
      const double xmin = std::min(b[0], b[2]);
      const double xmax = std::max(b[0], b[2]);
      const double ymin = std::min(b[1], b[3]);
      const double ymax = std::max(b[1], b[3]);
      if (xmin <= x && x <= xmax && ymin <= y && y <= ymax) return true;
    }
    return false;
  }

  Config cfg_;
  std::vector<geometry_msgs::msg::Point> points_;
  std::vector<int> node_ids_;
  std::optional<int> prev_index_;
};

// ============================
// GraphML Loader + Planner Node
// ============================
class GlobalPlanningNode : public rclcpp::Node
{
public:
  GlobalPlanningNode()
  : Node("global_planning")
  {
    config_file_ = declare_parameter("config_file", config_file_);
    load_config();

    if (graphml_path_.empty()) {
      graphml_path_ = resolve_graphml_path_default();
    }

    planning_mode_str_ = declare_parameter("planning_mode", planning_mode_str_);
    use_gps_ = declare_parameter("use_gps", use_gps_);
    gps_topic_ = declare_parameter("gps_topic", gps_topic_);
    manual_start_enabled_ =
      declare_parameter("planning_manual_start_enabled", manual_start_enabled_);
    manual_start_x_ = declare_parameter("planning_manual_start_x", manual_start_x_);
    manual_start_y_ = declare_parameter("planning_manual_start_y", manual_start_y_);
    manual_start_node_id_ =
      declare_parameter("planning_manual_start_node_id", manual_start_node_id_);
    default_start_match_dist_m_ =
      declare_parameter("planning_default_start_match_dist_m", default_start_match_dist_m_);
    default_connector_merge_dist_m_ =
      declare_parameter("planning_default_connector_merge_dist_m", default_connector_merge_dist_m_);
    default_connector_trim_search_dist_m_ =
      declare_parameter(
        "planning_default_connector_trim_search_dist_m",
        default_connector_trim_search_dist_m_);
    gps_start_stabilize_s_ =
      declare_parameter("planning_gps_start_stabilize_s", gps_start_stabilize_s_);
    gps_start_min_samples_ =
      declare_parameter("planning_gps_start_min_samples", gps_start_min_samples_);
    gps_start_stable_radius_m_ =
      declare_parameter("planning_gps_start_stable_radius_m", gps_start_stable_radius_m_);
    gps_start_node_max_dist_m_ =
      declare_parameter("planning_gps_start_node_max_dist_m", gps_start_node_max_dist_m_);
    gps_start_sample_retention_margin_s_ =
      declare_parameter(
        "planning_gps_start_sample_retention_margin_s",
        gps_start_sample_retention_margin_s_);
    gps_start_stabilize_s_ = std::clamp(gps_start_stabilize_s_, 0.2, 5.0);
    gps_start_min_samples_ = std::max(1, gps_start_min_samples_);
    gps_start_stable_radius_m_ = std::max(0.03, gps_start_stable_radius_m_);
    gps_start_node_max_dist_m_ = std::max(0.0, gps_start_node_max_dist_m_);
    gps_start_sample_retention_margin_s_ =
      std::clamp(gps_start_sample_retention_margin_s_, 0.0, 3.0);
    publish_map_odom_tf_ = declare_parameter("publish_map_odom_tf", publish_map_odom_tf_);
    map_odom_use_path_yaw_ = declare_parameter("map_odom_use_path_yaw", map_odom_use_path_yaw_);
    map_odom_x_offset_ = declare_parameter("map_odom_x_offset", map_odom_x_offset_);
    map_odom_y_offset_ = declare_parameter("map_odom_y_offset", map_odom_y_offset_);
    map_odom_yaw_offset_ = declare_parameter("map_odom_yaw_offset", map_odom_yaw_offset_);
    publish_start_goal_markers_ = declare_parameter("publish_start_goal_markers",
                                                   publish_start_goal_markers_);

    if (publish_map_odom_tf_) {
      static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    }

    path_pub_ = create_publisher<nav_msgs::msg::Path>(GLOBAL_PATH_TOPIC, rclcpp::QoS(1).transient_local().reliable());
    control_path_pub_ = create_publisher<nav_msgs::msg::Path>(CONTROL_PATH_TOPIC, rclcpp::QoS(1).transient_local().reliable());
    track_node_ids_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("track_path_node_ids", rclcpp::QoS(1).transient_local().reliable());
    track_node_ids_republish_timer_ = create_wall_timer(
      std::chrono::seconds(2),
      std::bind(&GlobalPlanningNode::on_track_node_ids_republish_timer, this)
    );
    // Bool zone topic 통합: /zone_states (seame_msgs/ZoneStates).
    // atomicity (한 시점 zone 일관성) + 코드 가독성 + 향후 확장성.
    // 외부 소비자 0 확인 후 완전 교체 (호환층 없음).
    zone_states_pub_ = create_publisher<seame_msgs::msg::ZoneStates>(
      "/zone_states", rclcpp::QoS(10));
    start_goal_pub_ = create_publisher<std_msgs::msg::String>(
      "/global_planning/start_goal", rclcpp::QoS(1).transient_local().reliable());
    if (publish_start_goal_markers_) {
      start_goal_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/global_planning/start_goal_markers", rclcpp::QoS(1).transient_local().reliable());
    }
    start_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      start_pose_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
      std::bind(&GlobalPlanningNode::on_start_pose, this, std::placeholders::_1));
    if (use_gps_) {
      gps_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        gps_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        std::bind(&GlobalPlanningNode::on_gps_pose, this, std::placeholders::_1));
    }
    goal_sub_ = create_subscription<std_msgs::msg::String>(
      goal_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
      std::bind(&GlobalPlanningNode::on_goal_msg, this, std::placeholders::_1));
    parking_mode_enter_sub_ = create_subscription<std_msgs::msg::Bool>(
      parking_mode_enter_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
      std::bind(&GlobalPlanningNode::on_parking_mode_enter, this, std::placeholders::_1));
    parking_mode_exit_sub_ = create_subscription<std_msgs::msg::Bool>(
      parking_mode_exit_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
      std::bind(&GlobalPlanningNode::on_parking_mode_exit, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(50)).best_effort(),
      std::bind(&GlobalPlanningNode::on_odom, this, std::placeholders::_1));

    // locked_obstacle_state 직접 구독 (in-process patch 생성). 기존 patch_path
    // 구독은 제거 — obstacle_path_patcher.py 노드 의존 제거.
    // 상세 근거: 0421_research/global_planning_inline_patch_plan.md
    locked_obstacle_sub_ = create_subscription<seame_msgs::msg::ObstacleState>(
      "/planning/locked_obstacle_state",
      rclcpp::QoS(rclcpp::KeepLast(20)).reliable(),
      std::bind(&GlobalPlanningNode::on_locked_obstacle, this, std::placeholders::_1));

    // PathProgressTracker 파라미터 (edge_tracker 흡수)
    {
      PathProgressTracker::Config tcfg;
      tcfg.window_size = declare_parameter<int>("zone_window_size", 80);
      tcfg.jump_max = declare_parameter<int>("zone_jump_max", 80);
      tcfg.reacquire_dist_threshold =
        declare_parameter<double>("zone_reacquire_dist_threshold", 1.0);
      const std::string ranges_str =
        declare_parameter<std::string>("lane_change_node_ranges", "");
      tcfg.lane_change_node_ranges = parse_node_ranges(ranges_str);
      if (tcfg.lane_change_node_ranges.empty()) {
        RCLCPP_WARN(get_logger(),
          "lane_change_node_ranges is empty — in_lane_change_zone will always be false. "
          "Set parameter via lane_change yaml.");
      } else {
        std::ostringstream oss;
        for (const auto& r : tcfg.lane_change_node_ranges) {
          oss << "[" << r.first << "," << r.second << "] ";
        }
        RCLCPP_INFO(get_logger(), "lane_change_node_ranges: %s", oss.str().c_str());
      }
      const std::string hw_ranges_str =
        declare_parameter<std::string>("highway_node_ranges", "");
      tcfg.highway_node_ranges = parse_node_ranges(hw_ranges_str);
      if (tcfg.highway_node_ranges.empty()) {
        RCLCPP_INFO(get_logger(),
          "highway_node_ranges is empty — in_highway_zone will always be false. "
          "highway_mode은 표지판 감지에만 의존합니다.");
      } else {
        std::ostringstream oss;
        for (const auto& r : tcfg.highway_node_ranges) {
          oss << "[" << r.first << "," << r.second << "] ";
        }
        RCLCPP_INFO(get_logger(), "highway_node_ranges: %s", oss.str().c_str());
      }

      const std::string hw_enter_gate_ranges_str =
        declare_parameter<std::string>("highway_enter_gate_node_ranges", "");
      tcfg.highway_enter_gate_node_ranges = parse_node_ranges(hw_enter_gate_ranges_str);
      if (tcfg.highway_enter_gate_node_ranges.empty()) {
        RCLCPP_INFO(get_logger(),
          "highway_enter_gate_node_ranges is empty — HIGHWAYENTRANCE signs are not node-gated.");
      } else {
        std::ostringstream oss;
        for (const auto& r : tcfg.highway_enter_gate_node_ranges) {
          oss << "[" << r.first << "," << r.second << "] ";
        }
        RCLCPP_INFO(get_logger(), "highway_enter_gate_node_ranges: %s", oss.str().c_str());
      }

      // tunnel/fog/ramp: lane_change_node_ranges 와 동일 포맷. 빈 값이면
      // 해당 zone Bool 은 항상 false → obstacle_roi_filter 의 zone event 비활성.
      auto load_zone_ranges = [&](const char* key,
                                  std::vector<std::pair<int,int>>& out,
                                  const char* zone_name)
      {
        const std::string s = declare_parameter<std::string>(key, "");
        out = parse_node_ranges(s);
        if (out.empty()) {
          RCLCPP_INFO(get_logger(),
            "%s is empty — in_%s_zone will always be false.",
            key, zone_name);
        } else {
          std::ostringstream oss;
          for (const auto& r : out) {
            oss << "[" << r.first << "," << r.second << "] ";
          }
          RCLCPP_INFO(get_logger(), "%s: %s", key, oss.str().c_str());
        }
      };
      load_zone_ranges("tunnel_node_ranges", tcfg.tunnel_node_ranges, "tunnel");
      load_zone_ranges("fog_node_ranges",    tcfg.fog_node_ranges,    "fog");
      load_zone_ranges("ramp_node_ranges",   tcfg.ramp_node_ranges,   "ramp");

      const std::string cw_node_ids_str =
        declare_parameter<std::string>("crosswalk_node_ids", "");
      tcfg.crosswalk_node_ids = parse_node_ids(cw_node_ids_str);
      if (tcfg.crosswalk_node_ids.empty()) {
        RCLCPP_INFO(get_logger(),
          "crosswalk_node_ids is empty — in_crosswalk_zone will always be false.");
      } else {
        std::ostringstream oss;
        for (const int node_id : tcfg.crosswalk_node_ids) {
          oss << node_id << " ";
        }
        RCLCPP_INFO(get_logger(), "crosswalk_node_ids: %s", oss.str().c_str());
      }
      const std::string cw_boxes_str =
        declare_parameter<std::string>("crosswalk_zone_boxes", "");
      if (!cw_boxes_str.empty()) {
        RCLCPP_INFO(get_logger(),
          "crosswalk_zone_boxes is configured but ignored for crosswalk action; "
          "use crosswalk_node_ids instead.");
      }

      // parking 은 pose-based box. parse_zone_boxes 로 별도 파싱.
      const std::string parking_boxes_str =
        declare_parameter<std::string>("parking_zone_boxes", "");
      tcfg.parking_zone_boxes = parse_zone_boxes(parking_boxes_str);
      if (tcfg.parking_zone_boxes.empty()) {
        RCLCPP_INFO(get_logger(),
          "parking_zone_boxes is empty — in_parking_zone will always be false.");
      } else {
        std::ostringstream oss;
        for (const auto& b : tcfg.parking_zone_boxes) {
          oss << "[" << b[0] << "," << b[1] << "," << b[2] << "," << b[3] << "] ";
        }
        RCLCPP_INFO(get_logger(), "parking_zone_boxes: %s", oss.str().c_str());
      }

      path_progress_tracker_.set_config(tcfg);
    }

    // patch 파라미터 (기존 obstacle_path_patcher.yaml 이식)
    patch_target_offset_m_     = declare_parameter<double>("patch_target_offset_m",     0.34);
    patch_entry_ramp_m_        = declare_parameter<double>("patch_entry_ramp_m",        0.20);
    patch_return_ramp_m_       = declare_parameter<double>("patch_return_ramp_m",       0.20);
    patch_front_clear_m_       = declare_parameter<double>("patch_front_clear_m",       0.35);
    patch_highway_front_clear_m_ =
      declare_parameter<double>("patch_highway_front_clear_m", patch_front_clear_m_);
    patch_rear_clear_m_        = declare_parameter<double>("patch_rear_clear_m",        0.25);
    patch_ego_length_m_        = declare_parameter<double>("patch_ego_length_m",        0.37);
    patch_default_obs_len_m_   = declare_parameter<double>("patch_default_obstacle_length_m", 0.40);
    patch_min_obs_ahead_m_     = declare_parameter<double>("patch_min_obstacle_ahead_m", 0.12);
    patch_max_obs_ahead_m_     = declare_parameter<double>("patch_max_obstacle_ahead_m", 4.50);
    patch_min_window_m_        = declare_parameter<double>("patch_min_window_m",        0.80);
    patch_backtrack_allow_m_   = declare_parameter<double>("patch_backtrack_allow_m",   0.20);
    patch_extra_leadin_m_      = declare_parameter<double>("patch_extra_leadin_m",      0.50);
    patch_obstacle_timeout_sec_= declare_parameter<double>("patch_obstacle_timeout_sec", 0.60);
    patch_min_hold_sec_        = declare_parameter<double>("patch_min_hold_sec",        8.0);
    patch_max_lifetime_sec_    = declare_parameter<double>("patch_max_lifetime_sec",   12.0);
    patch_lock_loss_hold_sec_  = declare_parameter<double>("patch_lock_loss_hold_sec",  1.0);
    patch_clear_confirm_sec_   = declare_parameter<double>("patch_clear_confirm_sec",   0.8);
    patch_completion_margin_m_ = declare_parameter<double>("patch_completion_margin_m", 0.20);
    patch_force_left_for_blocking_ = declare_parameter<bool>("patch_force_left_for_blocking", true);
    patch_stop_outside_zone_enabled_ = declare_parameter<bool>("stop_outside_zone_enabled", true);

    // 주기적으로:
    // - 그래프가 아직 없으면 로드 시도
    // - 그래프가 있으면 path publish
    const double period = 1.0 / std::max(0.1, PUBLISH_RATE_HZ);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period),
      std::bind(&GlobalPlanningNode::on_timer, this)
    );

    // 로딩 실패 시 재시도용 타이머(별도)
    retry_timer_ = create_wall_timer(
      std::chrono::duration<double>(RELOAD_RETRY_SEC),
      std::bind(&GlobalPlanningNode::on_retry_timer, this)
    );

    if (replan_rate_hz_ > 0.0) {
      const double replan_period = 1.0 / std::max(0.1, replan_rate_hz_);
      replan_timer_ = create_wall_timer(
        std::chrono::duration<double>(replan_period),
        std::bind(&GlobalPlanningNode::on_replan_timer, this)
      );
    }

    planning_mode_ = parse_planning_mode(planning_mode_str_);
    const bool initial_load_ok = (planning_mode_ == PlanningMode::ClickNode)
      ? load_graphml_safe(graphml_path_)
      : load_default_path_safe(path_file_for_mode(planning_mode_));

    // planning_manual_start_node_id: graphml 노드 번호로 초기 위치 해결
    // prepare_default_mode_entry_resolution() 보다 먼저 실행해야 manual_start_enabled_=true가 반영된다.
    if (!manual_start_node_id_.empty()) {
      if (nodes_.empty()) {
        load_graph_index_only_safe(graphml_path_);
      }
      auto it = nodes_.find(manual_start_node_id_);
      if (it != nodes_.end()) {
        manual_start_x_ = it->second.x;
        manual_start_y_ = it->second.y;
        manual_start_enabled_ = true;
        RCLCPP_INFO(
          get_logger(), "manual_start_node_id='%s' → (%.3f, %.3f)",
          manual_start_node_id_.c_str(), manual_start_x_, manual_start_y_);
      } else {
        RCLCPP_ERROR(
          get_logger(), "manual_start_node_id='%s' not found in graph!",
          manual_start_node_id_.c_str());
      }
    }

    if (initial_load_ok) {
      prepare_default_mode_entry_resolution();
    }

    RCLCPP_INFO(get_logger(), "[플래닝] 노드 시작 | 모드=%s 시작노드=%s 목표노드=%s",
                planning_mode_str_.c_str(), start_node_id_.c_str(), goal_node_id_.c_str());
    if (planning_mode_ != PlanningMode::ClickNode) {
      RCLCPP_INFO(get_logger(), "[플래닝] 경로파일=%s",
                  default_path_file_.c_str());
    }
    RCLCPP_INFO(
      get_logger(),
      "[플래닝] 초기화 설정 | graph=%s use_gps=%d manual_start=%d start_match=%.2f merge=%.2f trim=%.2f gps_retention_margin=%.2f",
      graphml_path_.c_str(), use_gps_ ? 1 : 0, manual_start_enabled_ ? 1 : 0,
      default_start_match_dist_m_, default_connector_merge_dist_m_,
      default_connector_trim_search_dist_m_, gps_start_sample_retention_margin_s_);
    RCLCPP_INFO(
      get_logger(),
      "[플래닝] TF 설정 | map->odom=%d use_path_yaw=%d offset=(%.3f,%.3f,yaw=%.3f)",
      publish_map_odom_tf_ ? 1 : 0, map_odom_use_path_yaw_ ? 1 : 0,
      map_odom_x_offset_, map_odom_y_offset_, map_odom_yaw_offset_);
    if (!initial_load_ok) {
      RCLCPP_WARN(get_logger(), "[플래닝] 경로 초기 로드 실패. 재시도 타이머 작동 중.");
    }
  }

private:
  enum class PlanningMode {
    Default,
    ClickNode,
    Parking
  };

  const char* planning_mode_to_cstr(PlanningMode m) const
  {
    switch (m) {
      case PlanningMode::Default: return "default";
      case PlanningMode::ClickNode: return "click_node";
      case PlanningMode::Parking: return "parking";
      default: return "default";
    }
  }

  void set_runtime_planning_mode(PlanningMode m)
  {
    planning_mode_ = m;
    planning_mode_str_ = planning_mode_to_cstr(m);
    this->set_parameter(rclcpp::Parameter("planning_mode", planning_mode_str_));
  }

  void load_config()
  {
    try {
      const YAML::Node node = YAML::LoadFile(config_file_);

      auto load_string = [&](std::string & value,
                             std::initializer_list<const char *> keys) {
        for (const char * key : keys) {
          if (node[key]) {
            value = node[key].as<std::string>();
            return;
          }
        }
      };
      auto load_bool = [&](bool & value, std::initializer_list<const char *> keys) {
        for (const char * key : keys) {
          if (node[key]) {
            value = node[key].as<bool>();
            return;
          }
        }
      };
      auto load_int = [&](int & value, std::initializer_list<const char *> keys) {
        for (const char * key : keys) {
          if (node[key]) {
            value = node[key].as<int>();
            return;
          }
        }
      };
      auto load_double = [&](double & value, std::initializer_list<const char *> keys) {
        for (const char * key : keys) {
          if (node[key]) {
            value = node[key].as<double>();
            return;
          }
        }
      };

      load_string(start_node_id_, {"planning_start_node_id", "start_node_id"});
      load_string(goal_node_id_, {"planning_goal_node_id", "goal_node_id"});
      load_string(graphml_path_, {"planning_graphml_path", "graphml_path"});
      load_string(default_path_file_, {"planning_default_path_file", "default_path_file"});
      load_string(parking_path_file_, {"planning_parking_path_file", "parking_path_file"});
      load_string(default_path_frame_, {"planning_default_path_frame", "default_path_frame"});
      load_string(start_pose_topic_, {"planning_start_pose_topic", "start_pose_topic"});
      load_string(gps_topic_, {"planning_gps_topic", "gps_topic"});
      load_string(goal_topic_, {"planning_goal_topic", "goal_topic"});
      load_string(
        parking_mode_enter_topic_,
        {"planning_parking_mode_enter_topic", "parking_mode_enter_topic"});
      load_string(
        parking_mode_exit_topic_,
        {"planning_parking_mode_exit_topic", "parking_mode_exit_topic"});
      load_double(replan_rate_hz_, {"planning_replan_rate_hz", "replan_rate_hz"});
      load_bool(
        path_file_apply_smoothing_,
        {"planning_path_file_apply_smoothing", "path_file_apply_smoothing"});
      load_int(
        smoothing_iterations_,
        {"planning_smoothing_iterations", "smoothing_iterations"});
      load_string(smoothing_method_, {"planning_smoothing_method", "smoothing_method"});
      load_double(spline_sample_ds_, {"planning_spline_sample_ds", "spline_sample_ds"});
      load_double(spline_alpha_, {"planning_spline_alpha", "spline_alpha"});
      load_string(map_frame_, {"planning_map_frame", "map_frame"});
      load_string(odom_frame_, {"planning_odom_frame", "odom_frame"});
      load_string(odom_topic_, {"planning_odom_topic", "odom_topic"});
      load_double(max_turn_deg_, {"planning_max_turn_deg", "max_turn_deg"});
      load_bool(forbid_backtrack_, {"planning_forbid_backtrack", "forbid_backtrack"});
      load_double(turn_penalty_, {"planning_turn_penalty", "turn_penalty"});
      load_double(
        default_start_match_dist_m_,
        {"planning_default_start_match_dist_m", "default_start_match_dist_m"});
      load_double(
        default_start_direct_dist_m_,
        {"planning_default_start_direct_dist_m", "default_start_direct_dist_m"});
      load_double(
        default_connector_merge_dist_m_,
        {"planning_default_connector_merge_dist_m", "default_connector_merge_dist_m"});
      load_double(
        default_connector_trim_search_dist_m_,
        {"planning_default_connector_trim_search_dist_m", "default_connector_trim_search_dist_m"});
      load_double(
        gps_start_stabilize_s_,
        {"planning_gps_start_stabilize_s", "gps_start_stabilize_s"});
      load_int(
        gps_start_min_samples_,
        {"planning_gps_start_min_samples", "gps_start_min_samples"});
      load_double(
        gps_start_stable_radius_m_,
        {"planning_gps_start_stable_radius_m", "gps_start_stable_radius_m"});
      load_double(
        gps_start_node_max_dist_m_,
        {"planning_gps_start_node_max_dist_m", "gps_start_node_max_dist_m"});
      load_double(
        gps_start_sample_retention_margin_s_,
        {"planning_gps_start_sample_retention_margin_s", "gps_start_sample_retention_margin_s"});

      graphml_path_ = resolve_repo_relative_path(config_file_, graphml_path_);
      default_path_file_ = resolve_repo_relative_path(config_file_, default_path_file_);
      parking_path_file_ = resolve_repo_relative_path(config_file_, parking_path_file_);

      RCLCPP_INFO(
        get_logger(), "Loaded GlobalPlanning config from %s", config_file_.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(
        get_logger(),
        "Failed to load planning config: %s (use built-in defaults, path=%s)",
        e.what(), config_file_.c_str());
    }
  }

  // ---------------------------
  // Robust GraphML load (never throw)
  // ---------------------------
  bool load_graphml_safe(const std::string& path)
  {
    using namespace tinyxml2;

    if (path.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "GraphML path is empty. Set 'planning_graphml_path' in config.yaml or pass graphml_path.");
      return false;
    }

    // 파일 존재/읽기 가능 확인
    {
      std::ifstream f(path);
      if (!f.good()) {
        RCLCPP_ERROR(get_logger(), "GraphML file not readable: %s", path.c_str());
        return false;
      }
    }

    XMLDocument doc;
    XMLError ret = doc.LoadFile(path.c_str());
    if (ret != XML_SUCCESS) {
      RCLCPP_ERROR(get_logger(), "tinyxml2 LoadFile failed ret=%d msg=%s",
                   (int)ret, doc.ErrorStr());
      return false;
    }

    XMLElement* root = doc.RootElement();
    if (!root) {
      RCLCPP_ERROR(get_logger(), "RootElement() is null");
      return false;
    }

    // key_id -> attr.name
    std::unordered_map<std::string, std::string> key_attr;
    auto keys = children_by_local(root, "key");
    for (auto* key : keys) {
      const char* id = key->Attribute("id");

      // NOTE: "attr.name" may fail on some environments due to '.' in attribute name.
      // We try both:
      const char* attr_name = key->Attribute("attr.name");
      if (!attr_name) {
        // Some exporters use "attr_name" or other variants (rare)
        attr_name = key->Attribute("attr_name");
      }

      if (id && attr_name) {
        key_attr[id] = attr_name;
      }
    }

    // graph
    XMLElement* graph = first_child_by_local(root, "graph");
    if (!graph) {
      RCLCPP_ERROR(get_logger(), "[플래닝] GraphML에서 <graph> 요소를 찾을 수 없음. root=%s", root->Name());
      return false;
    }

    // clear existing
    nodes_.clear();
    adj_.clear();
    edge_id_map_.clear();

    // nodes parse
    size_t parsed_node_elems = 0;
    for (auto* node : children_by_local(graph, "node")) {
      parsed_node_elems++;
      const char* nid = node->Attribute("id");
      if (!nid) {
        RCLCPP_WARN(get_logger(), "node element without id attribute. skip.");
        continue;
      }

      double x = std::numeric_limits<double>::quiet_NaN();
      double y = std::numeric_limits<double>::quiet_NaN();

      auto datas = children_by_local(node, "data");
      for (auto* data : datas) {
        const char* key = data->Attribute("key");
        const char* txt = data->GetText();
        if (!key || !txt) continue;

        std::string k = key;

        // name mapping:
        // 1) key_attr via attr.name if available
        // 2) fallback: common GraphML ids: d0->x, d1->y
        std::string name;
        if (key_attr.count(k)) name = key_attr[k];
        else if (k == "d0") name = "x";
        else if (k == "d1") name = "y";
        else name = k;

        try {
          if (name == "x") x = std::stod(txt);
          if (name == "y") y = std::stod(txt);
        } catch (...) {
          RCLCPP_WARN(get_logger(), "Node %s data parse failed key=%s txt=%s", nid, key, txt);
        }
      }

      if (!std::isfinite(x) || !std::isfinite(y)) {
        RCLCPP_ERROR(get_logger(),
          "Node %s missing x/y. key_attr_size=%zu (likely key mapping issue).",
          nid, key_attr.size());

        // 힌트 출력: node의 data key들 보여주기
        for (auto* data : children_by_local(node, "data")) {
          const char* key = data->Attribute("key");
          const char* txt = data->GetText();
          RCLCPP_ERROR(get_logger(), "  node %s has data key=%s txt=%s",
                       nid, key ? key : "(null)", txt ? txt : "(null)");
        }
        return false;
      }

      nodes_[nid] = NodeXY{x, y};
      adj_[nid]; // ensure
    }

    RCLCPP_INFO(get_logger(), "parsed node elements=%zu, stored nodes=%zu",
                parsed_node_elems, nodes_.size());

    if (nodes_.empty()) {
      RCLCPP_ERROR(get_logger(), "No nodes parsed. GraphML format mismatch?");
      return false;
    }

    // edges parse
    size_t parsed_edge_elems = 0;
    size_t stored_edges = 0;

    int edge_idx = 0;
    for (auto* edge : children_by_local(graph, "edge")) {
      parsed_edge_elems++;

      const char* src = edge->Attribute("source");
      const char* dst = edge->Attribute("target");
      if (!src || !dst) continue;

      double length = std::numeric_limits<double>::quiet_NaN();

      for (auto* data : children_by_local(edge, "data")) {
        const char* key = data->Attribute("key");
        const char* txt = data->GetText();
        if (!key || !txt) continue;

        std::string k = key;
        std::string name;
        if (key_attr.count(k)) name = key_attr[k];
        else if (k == "d2") name = "length"; // common fallback
        else name = k;

        try {
          if (name == "length") length = std::stod(txt);
        } catch (...) {
          // ignore
        }
      }

      if (!std::isfinite(length)) {
        // fallback to euclidean
        if (nodes_.count(src) && nodes_.count(dst)) {
          const auto& A = nodes_.at(src);
          const auto& B = nodes_.at(dst);
          length = dist2d(A.x, A.y, B.x, B.y);
        } else {
          continue;
        }
      }

      adj_[src].push_back(Edge{dst, length});
      edge_id_map_[EdgeKey{src, dst}] = edge_idx;
      stored_edges++;
      edge_idx++;
    }

    RCLCPP_INFO(get_logger(), "parsed edge elements=%zu, stored edges=%zu",
                parsed_edge_elems, stored_edges);

    // validate start/goal existence
    if (!nodes_.count(start_node_id_)) {
      RCLCPP_ERROR(get_logger(), "Start node id not found: %s", start_node_id_.c_str());
      return false;
    }
    if (!nodes_.count(goal_node_id_)) {
      RCLCPP_ERROR(get_logger(), "Goal node id not found: %s", goal_node_id_.c_str());
      return false;
    }

    // Build path now
    return build_path_cached_safe(start_node_id_, goal_node_id_);
  }

  // ---------------------------
  // A* path on adjacency list
  // ---------------------------
  bool load_graph_index_only_safe(const std::string& path)
  {
    if (!nodes_.empty() && !edge_id_map_.empty()) {
      return true;
    }

    using namespace tinyxml2;

    if (path.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "graphml_path is empty. cannot remap default path ids from graph.");
      return false;
    }

    std::ifstream f(path);
    if (!f.good()) {
      RCLCPP_WARN(get_logger(), "graphml file not readable for id remap: %s", path.c_str());
      return false;
    }

    XMLDocument doc;
    XMLError ret = doc.LoadFile(path.c_str());
    if (ret != XML_SUCCESS) {
      RCLCPP_WARN(get_logger(), "graphml parse failed for id remap. ret=%d msg=%s",
                  static_cast<int>(ret), doc.ErrorStr());
      return false;
    }

    XMLElement* root = doc.RootElement();
    if (!root) {
      RCLCPP_WARN(get_logger(), "graphml root is null for id remap.");
      return false;
    }

    std::unordered_map<std::string, std::string> key_attr;
    auto keys = children_by_local(root, "key");
    for (auto* key : keys) {
      const char* id = key->Attribute("id");
      const char* attr_name = key->Attribute("attr.name");
      if (!attr_name) {
        attr_name = key->Attribute("attr_name");
      }
      if (id && attr_name) {
        key_attr[id] = attr_name;
      }
    }

    XMLElement* graph = first_child_by_local(root, "graph");
    if (!graph) {
      RCLCPP_WARN(get_logger(), "graph element missing in graphml for id remap.");
      return false;
    }

    nodes_.clear();
    adj_.clear();
    edge_id_map_.clear();

    for (auto* node : children_by_local(graph, "node")) {
      const char* nid = node->Attribute("id");
      if (!nid) continue;

      double x = std::numeric_limits<double>::quiet_NaN();
      double y = std::numeric_limits<double>::quiet_NaN();
      for (auto* data : children_by_local(node, "data")) {
        const char* key = data->Attribute("key");
        const char* txt = data->GetText();
        if (!key || !txt) continue;

        std::string k = key;
        std::string name;
        if (key_attr.count(k)) name = key_attr[k];
        else if (k == "d0") name = "x";
        else if (k == "d1") name = "y";
        else name = k;

        try {
          if (name == "x") x = std::stod(txt);
          if (name == "y") y = std::stod(txt);
        } catch (...) {
          continue;
        }
      }

      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      nodes_[nid] = NodeXY{x, y};
      adj_[nid];
    }

    int edge_idx = 0;
    for (auto* edge : children_by_local(graph, "edge")) {
      const char* src = edge->Attribute("source");
      const char* dst = edge->Attribute("target");
      if (!src || !dst) continue;
      if (!nodes_.count(src) || !nodes_.count(dst)) continue;

      const auto& A = nodes_.at(src);
      const auto& B = nodes_.at(dst);
      const double length = dist2d(A.x, A.y, B.x, B.y);
      adj_[src].push_back(Edge{dst, length});
      edge_id_map_[EdgeKey{src, dst}] = edge_idx++;
    }

    if (nodes_.empty() || edge_id_map_.empty()) {
      RCLCPP_WARN(get_logger(), "graph index load failed for id remap. nodes=%zu edges=%zu",
                  nodes_.size(), edge_id_map_.size());
      return false;
    }

    RCLCPP_INFO(get_logger(), "graph index loaded for default id remap. nodes=%zu edges=%zu",
                nodes_.size(), edge_id_map_.size());
    return true;
  }

  bool infer_raw_ids_from_graph(const std::vector<NodeXY>& raw_pts,
                                std::vector<int>& raw_edge_ids,
                                std::vector<int>& raw_node_ids) const
  {
    raw_edge_ids.clear();
    raw_node_ids.clear();
    if (raw_pts.empty() || nodes_.empty() || edge_id_map_.empty()) {
      return false;
    }

    struct SegInfo {
      NodeXY a;
      NodeXY b;
      int edge_id;
      int node_a;
      int node_b;
    };

    std::vector<SegInfo> segs;
    segs.reserve(edge_id_map_.size());
    for (const auto& kv : edge_id_map_) {
      const auto it_a = nodes_.find(kv.first.src);
      const auto it_b = nodes_.find(kv.first.dst);
      if (it_a == nodes_.end() || it_b == nodes_.end()) continue;
      segs.push_back(SegInfo{
        it_a->second, it_b->second, kv.second, to_int_id(kv.first.src), to_int_id(kv.first.dst)});
    }

    if (segs.empty()) return false;

    raw_edge_ids.reserve(raw_pts.size());
    raw_node_ids.reserve(raw_pts.size());
    for (const auto& p : raw_pts) {
      double best_d2 = std::numeric_limits<double>::infinity();
      double best_t = 0.0;
      size_t best_i = 0;

      for (size_t i = 0; i < segs.size(); ++i) {
        double t = 0.0;
        const double d2 = point_seg_dist2(p, segs[i].a, segs[i].b, t);
        if (d2 < best_d2) {
          best_d2 = d2;
          best_t = t;
          best_i = i;
        }
      }

      raw_edge_ids.push_back(segs[best_i].edge_id);
      raw_node_ids.push_back(best_t <= 0.5 ? segs[best_i].node_a : segs[best_i].node_b);
    }
    return true;
  }

  bool astar_safe(const std::string& start, const std::string& goal, std::vector<std::string>& out_path)
  {
    out_path.clear();
    if (!nodes_.count(start) || !nodes_.count(goal)) return false;

    struct StateKey {
      std::string prev;
      std::string cur;
      bool operator==(const StateKey& o) const {
        return prev == o.prev && cur == o.cur;
      }
    };
    struct StateKeyHash {
      std::size_t operator()(const StateKey& k) const noexcept {
        return std::hash<std::string>()(k.prev) ^ (std::hash<std::string>()(k.cur) << 1);
      }
    };

    struct QItem {
      double f;
      double g;
      StateKey st;
      bool operator<(const QItem& o) const { return f > o.f; } // min-heap
    };

    auto h = [&](const std::string& a) {
      const auto& A = nodes_.at(a);
      const auto& G = nodes_.at(goal);
      return dist2d(A.x, A.y, G.x, G.y);
    };

    std::priority_queue<QItem> pq;
    std::unordered_map<StateKey, double, StateKeyHash> best_g;
    std::unordered_map<StateKey, StateKey, StateKeyHash> parent;

    const double max_turn = max_turn_deg_ * M_PI / 180.0;
    StateKey start_st{"", start};
    best_g[start_st] = 0.0;
    parent[start_st] = start_st;
    pq.push(QItem{h(start), 0.0, start_st});

    size_t iter = 0;
    const size_t kMaxIter = 800000; // 안전장치

    while (!pq.empty() && iter++ < kMaxIter) {
      auto top = pq.top();
      pq.pop();

      // stale
      auto itbg = best_g.find(top.st);
      if (itbg != best_g.end() && top.g > itbg->second + 1e-12) continue;

      const std::string& prev = top.st.prev;
      const std::string& cur = top.st.cur;

      if (cur == goal) {
        // reconstruct
        std::vector<std::string> rev;
        StateKey s = top.st;
        while (true) {
          rev.push_back(s.cur);
          auto itp = parent.find(s);
          if (itp == parent.end()) break;
          StateKey ps = itp->second;
          if (ps.prev == s.prev && ps.cur == s.cur) break;
          s = ps;
        }
        out_path.assign(rev.rbegin(), rev.rend());
        return true;
      }

      auto it = adj_.find(cur);
      if (it == adj_.end()) continue;

      for (const auto& e : it->second) {
        const std::string& nxt = e.to;
        if (!nodes_.count(nxt)) continue;

        if (forbid_backtrack_ && !prev.empty() && nxt == prev) {
          continue; // prev로 바로 되돌아가기 금지
        }

        double extra = 0.0;
        if (!prev.empty()) {
          const double ang = angle_rad(nodes_.at(prev), nodes_.at(cur), nodes_.at(nxt));
          if (ang >= max_turn) {
            continue; // 유턴급 급회전 금지
          }
          if (turn_penalty_ > 1e-9) {
            extra = turn_penalty_ * (ang / M_PI);
          }
        }

        const double ng = top.g + e.w + extra;
        StateKey ns{cur, nxt};
        auto it2 = best_g.find(ns);
        if (it2 == best_g.end() || ng < it2->second) {
          best_g[ns] = ng;
          parent[ns] = top.st;
          pq.push(QItem{ng + h(nxt), ng, ns});
        }
      }
    }

    RCLCPP_ERROR(get_logger(), "A* failed or exceeded iteration limit. iter=%zu", iter);
    return false;
  }

  // ---------------------------
  // resample polyline
  // ---------------------------
  static std::vector<NodeXY> resample(const std::vector<NodeXY>& pts, double ds)
  {
    if (ds <= 1e-6 || pts.size() < 2) return pts;

    std::vector<NodeXY> out;
    out.reserve(pts.size() * 2);
    out.push_back(pts.front());

    double acc = 0.0;
    for (size_t i = 1; i < pts.size(); ++i) {
      double x0 = pts[i-1].x, y0 = pts[i-1].y;
      double x1 = pts[i].x,   y1 = pts[i].y;
      double seg = dist2d(x0, y0, x1, y1);
      if (seg < 1e-12) continue;

      while (acc + seg >= ds) {
        const double t = (ds - acc) / seg;
        const double nx = x0 + t * (x1 - x0);
        const double ny = y0 + t * (y1 - y0);
        out.push_back(NodeXY{nx, ny});

        x0 = nx; y0 = ny;
        seg = dist2d(x0, y0, x1, y1);
        acc = 0.0;
        if (seg < 1e-12) break;
      }
      acc += seg;
    }

    const auto& last = pts.back();
    if (dist2d(out.back().x, out.back().y, last.x, last.y) > 1e-6) {
      out.push_back(last);
    }
    return out;
  }

  static bool compute_start_yaw(const std::vector<NodeXY>& pts, double& yaw_out)
  {
    if (pts.size() < 2) return false;
    const auto& p0 = pts.front();
    for (size_t i = 1; i < pts.size(); ++i) {
      const double dx = pts[i].x - p0.x;
      const double dy = pts[i].y - p0.y;
      if (std::hypot(dx, dy) > 1e-3) {
        yaw_out = std::atan2(dy, dx);
        return true;
      }
    }
    return false;
  }

  static double normalize_angle(double a)
  {
    constexpr double kPi = 3.14159265358979323846;
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
  }

  static double yaw_from_quat(const geometry_msgs::msg::Quaternion & q)
  {
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  static bool parse_double(const std::string& s, double& out)
  {
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0') return false;
    out = v;
    return true;
  }

  static std::vector<std::string> split_tokens(std::string line)
  {
    for (auto& c : line) {
      if (c == ',' || c == '\t') c = ' ';
    }
    std::istringstream iss(line);
    std::vector<std::string> tokens;
    std::string t;
    while (iss >> t) {
      tokens.push_back(t);
    }
    return tokens;
  }

  static std::string lower_copy(std::string s)
  {
    for (auto& c : s) {
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
  }

  bool load_default_path_safe(const std::string& path)
  {
    if (path.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "default_path_file is empty (planning_mode=default/parking). "
        "Set 'planning_default_path_file' in config.yaml.");
      return false;
    }

    std::ifstream f(path);
    if (!f.good()) {
      RCLCPP_ERROR(get_logger(), "default_path_file not readable: %s", path.c_str());
      return false;
    }

    std::vector<NodeXY> pts;
    std::vector<double> yaws;
    std::vector<int> node_ids;
    std::vector<int> edge_ids;

    bool header_parsed = false;
    int ix = -1, iy = -1, iyaw = -1, inode = -1, iedge = -1;

    std::string line;
    while (std::getline(f, line)) {
      if (line.empty()) continue;
      if (line.rfind("#", 0) == 0 || line.rfind("//", 0) == 0) continue;

      auto tokens = split_tokens(line);
      if (tokens.empty()) continue;

      if (!header_parsed) {
        double tx = 0.0, ty = 0.0;
        const bool is_data = (tokens.size() >= 2 &&
                              parse_double(tokens[0], tx) &&
                              parse_double(tokens[1], ty));
        if (!is_data) {
          header_parsed = true;
          for (size_t i = 0; i < tokens.size(); ++i) {
            const std::string key = lower_copy(tokens[i]);
            if (key == "x") ix = static_cast<int>(i);
            else if (key == "y") iy = static_cast<int>(i);
            else if (key == "yaw" || key == "theta") iyaw = static_cast<int>(i);
            else if (key == "node_id" || key == "node") inode = static_cast<int>(i);
            else if (key == "edge_id" || key == "edge") iedge = static_cast<int>(i);
          }
          if (ix < 0 || iy < 0) {
            RCLCPP_ERROR(get_logger(), "default_path_file header missing x/y columns.");
            return false;
          }
          continue;
        } else {
          header_parsed = true;
          ix = 0; iy = 1;
          if (tokens.size() >= 3) iyaw = 2;
          if (tokens.size() >= 4) inode = 3;
          if (tokens.size() >= 5) iedge = 4;
          // fallthrough to parse this line as data
        }
      }

      if (ix < 0 || iy < 0 || static_cast<int>(tokens.size()) <= std::max(ix, iy)) {
        continue;
      }

      double x = 0.0, y = 0.0;
      if (!parse_double(tokens[ix], x) || !parse_double(tokens[iy], y)) {
        continue;
      }

      NodeXY p{ x, y };
      pts.push_back(p);

      if (iyaw >= 0 && iyaw < static_cast<int>(tokens.size())) {
        double yaw = 0.0;
        if (parse_double(tokens[iyaw], yaw)) {
          yaws.push_back(yaw);
        } else {
          yaws.push_back(0.0);
        }
      }

      if (inode >= 0 && inode < static_cast<int>(tokens.size())) {
        int nid = -1;
        try {
          nid = std::stoi(tokens[inode]);
        } catch (...) {
          nid = -1;
        }
        node_ids.push_back(nid);
      }

      if (iedge >= 0 && iedge < static_cast<int>(tokens.size())) {
        int eid = -1;
        try {
          eid = std::stoi(tokens[iedge]);
        } catch (...) {
          eid = -1;
        }
        edge_ids.push_back(eid);
      }
    }

    if (pts.size() < 2) {
      RCLCPP_ERROR(get_logger(), "default_path_file has too few points: %zu", pts.size());
      return false;
    }

    // file-backed path는 이미 오프라인에서 정제된 경우가 많아서
    // 기본값으로는 추가 smoothing 없이 resample만 적용한다.
    const std::vector<NodeXY> raw_pts = pts;
    std::string applied_smoothing = "none";
    if (path_file_apply_smoothing_) {
      if (smoothing_method_ == "chaikin" && smoothing_iterations_ > 0) {
        pts = chaikin_smooth(pts, smoothing_iterations_);
        applied_smoothing = "chaikin";
      } else if (smoothing_method_ == "catmull") {
        pts = catmull_rom_spline(pts, spline_sample_ds_, spline_alpha_);
        applied_smoothing = "catmull";
      } else if (smoothing_method_ == "bspline" || smoothing_method_ == "cubic") {
        pts = bspline_smooth(pts, spline_sample_ds_);
        applied_smoothing = smoothing_method_;
      }
    }
    pts = resample(pts, RESAMPLE_DS);

    if (pts.size() < 2) {
      RCLCPP_ERROR(get_logger(), "default path became too short after smoothing/resample: %zu", pts.size());
      return false;
    }

    nav_msgs::msg::Path msg;
    msg.header.frame_id = default_path_frame_.empty() ? FRAME_ID : default_path_frame_;
    msg.header.stamp = now();
    msg.poses.reserve(pts.size());

    for (size_t i = 0; i < pts.size(); ++i) {
      const auto& p = pts[i];
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = msg.header.frame_id;
      ps.header.stamp = msg.header.stamp;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = 0.0;
      // click_node 모드와 동일하게 orientation은 사용하지 않음
      ps.pose.orientation.w = 1.0;
      msg.poses.push_back(ps);
    }

    cached_path_ = msg;
    cached_edge_ids_.clear();
    cached_node_ids_.clear();
    last_track_node_ids_msg_.data.clear();
    track_node_ids_dirty_ = true;

    auto remap_dense_ids = [&](const std::vector<int>& raw_ids, std::vector<int>& out_ids) -> bool {
      out_ids.clear();
      if (raw_ids.size() != raw_pts.size() || raw_pts.empty() || pts.empty()) {
        return false;
      }

      std::vector<double> s_raw(raw_pts.size(), 0.0);
      for (size_t i = 1; i < raw_pts.size(); ++i) {
        s_raw[i] = s_raw[i - 1] + dist2d(raw_pts[i - 1].x, raw_pts[i - 1].y, raw_pts[i].x, raw_pts[i].y);
      }
      std::vector<double> s_new(pts.size(), 0.0);
      for (size_t i = 1; i < pts.size(); ++i) {
        s_new[i] = s_new[i - 1] + dist2d(pts[i - 1].x, pts[i - 1].y, pts[i].x, pts[i].y);
      }

      out_ids.resize(pts.size(), -1);
      size_t j = 0;
      for (size_t i = 0; i < pts.size(); ++i) {
        const double s = s_new[i];
        while (j + 1 < s_raw.size() && s_raw[j + 1] < s) {
          ++j;
        }
        size_t best = j;
        if (j + 1 < s_raw.size() &&
            std::abs(s_raw[j + 1] - s) < std::abs(s_raw[j] - s)) {
          best = j + 1;
        }
        out_ids[i] = raw_ids[best];
      }
      return true;
    };

    if (!remap_dense_ids(edge_ids, cached_edge_ids_) && !edge_ids.empty()) {
      RCLCPP_WARN(get_logger(), "default path edge_ids could not be remapped to dense path.");
    }
    if (!remap_dense_ids(node_ids, cached_node_ids_) && !node_ids.empty()) {
      RCLCPP_WARN(get_logger(), "default path node_ids could not be remapped to dense path.");
    }

    auto has_any_valid_id = [](const std::vector<int>& ids) {
      return std::any_of(ids.begin(), ids.end(), [](int v) { return v >= 0; });
    };

    const bool need_edge_from_graph = !has_any_valid_id(cached_edge_ids_);
    const bool need_node_from_graph = !has_any_valid_id(cached_node_ids_);
    if (need_edge_from_graph || need_node_from_graph) {
      if (load_graph_index_only_safe(graphml_path_)) {
        std::vector<int> raw_edge_ids_graph;
        std::vector<int> raw_node_ids_graph;
        if (infer_raw_ids_from_graph(raw_pts, raw_edge_ids_graph, raw_node_ids_graph)) {
          if (need_edge_from_graph && remap_dense_ids(raw_edge_ids_graph, cached_edge_ids_)) {
            RCLCPP_INFO(get_logger(), "default path edge_ids remapped from graphml (csv ids missing/invalid).");
          }
          if (need_node_from_graph && remap_dense_ids(raw_node_ids_graph, cached_node_ids_)) {
            RCLCPP_INFO(get_logger(), "default path node_ids remapped from graphml (csv ids missing/invalid).");
          }
        } else {
          RCLCPP_WARN(get_logger(), "failed to infer graph-based node/edge ids for default path.");
        }
      } else {
        RCLCPP_WARN(get_logger(), "graph index unavailable. default path node/edge ids may stay empty.");
      }
    }

    // TF 앵커는 원본 첫 점 사용 (click_node의 raw start anchor와 동일 의도)
    path_start_ = raw_pts.front();
    path_start_valid_ = true;
    path_start_yaw_valid_ = compute_start_yaw(pts, path_start_yaw_);

    map_tf_initialized_ = false;
    map_odom_published_ = false;
    graph_loaded_ = true;
    set_active_path_from_global();

    RCLCPP_INFO(get_logger(), "Loaded default path file: %s (raw=%zu -> poses=%zu, smooth=%s)",
                path.c_str(), raw_pts.size(), cached_path_.poses.size(), applied_smoothing.c_str());
    if (!cached_edge_ids_.empty() && cached_edge_ids_.size() != cached_path_.poses.size()) {
      RCLCPP_WARN(get_logger(), "edge_ids size(%zu) != path poses(%zu)",
                  cached_edge_ids_.size(), cached_path_.poses.size());
    }
    if (!cached_node_ids_.empty() && cached_node_ids_.size() != cached_path_.poses.size()) {
      RCLCPP_WARN(get_logger(), "node_ids size(%zu) != path poses(%zu)",
                  cached_node_ids_.size(), cached_path_.poses.size());
    }
    return true;
  }

  PlanningMode parse_planning_mode(const std::string& s) const
  {
    std::string m = lower_copy(trim_copy(s));
    if (m == "default" || m == "fixed" || m == "static") {
      return PlanningMode::Default;
    }
    if (m == "click_node" || m == "clicknode" || m == "click") {
      return PlanningMode::ClickNode;
    }
    if (m == "parking" || m == "park") {
      return PlanningMode::Parking;
    }
    RCLCPP_WARN(get_logger(), "Unknown planning_mode='%s' -> fallback to default", s.c_str());
    return PlanningMode::Default;
  }

  const std::string& path_file_for_mode(PlanningMode mode) const
  {
    if (mode == PlanningMode::Parking && !parking_path_file_.empty()) {
      return parking_path_file_;
    }
    return default_path_file_;
  }

  static int to_int_id(const std::string& s)
  {
    try {
      return std::stoi(s);
    } catch (...) {
      return -1;
    }
  }

  static double point_seg_dist2(const NodeXY& p, const NodeXY& a, const NodeXY& b, double& t_out)
  {
    const double vx = b.x - a.x;
    const double vy = b.y - a.y;
    const double wx = p.x - a.x;
    const double wy = p.y - a.y;
    const double vv = vx * vx + vy * vy;
    if (vv < 1e-12) {
      t_out = 0.0;
      const double dx = p.x - a.x;
      const double dy = p.y - a.y;
      return dx * dx + dy * dy;
    }
    double t = (wx * vx + wy * vy) / vv;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    t_out = t;
    const double projx = a.x + t * vx;
    const double projy = a.y + t * vy;
    const double dx = p.x - projx;
    const double dy = p.y - projy;
    return dx * dx + dy * dy;
  }

  int find_edge_id(const std::string& src, const std::string& dst) const
  {
    const EdgeKey key{src, dst};
    const auto it = edge_id_map_.find(key);
    if (it == edge_id_map_.end()) return -1;
    return it->second;
  }

  bool build_dense_ids_from_path(const std::vector<std::string>& node_ids,
                                 const std::vector<NodeXY>& pts,
                                 std::vector<int>& out_edge_ids,
                                 std::vector<int>& out_node_ids) const
  {
    out_edge_ids.clear();
    out_node_ids.clear();
    if (pts.empty() || node_ids.empty()) return false;

    if (node_ids.size() == 1) {
      const int nid = to_int_id(node_ids.front());
      out_edge_ids.assign(pts.size(), -1);
      out_node_ids.assign(pts.size(), nid);
      return true;
    }

    struct SegInfo {
      NodeXY a;
      NodeXY b;
      int edge_id;
      int node_a;
      int node_b;
    };

    std::vector<SegInfo> segs;
    segs.reserve(node_ids.size() - 1);
    for (size_t i = 0; i + 1 < node_ids.size(); ++i) {
      const auto& n0 = nodes_.at(node_ids[i]);
      const auto& n1 = nodes_.at(node_ids[i + 1]);
      const int edge_id = find_edge_id(node_ids[i], node_ids[i + 1]);
      segs.push_back(SegInfo{n0, n1, edge_id, to_int_id(node_ids[i]), to_int_id(node_ids[i + 1])});
    }

    const size_t seg_count = segs.size();
    if (seg_count == 0) return false;

    size_t seg_idx = 0;
    constexpr size_t kWindow = 30;

    out_edge_ids.reserve(pts.size());
    out_node_ids.reserve(pts.size());

    for (const auto& p : pts) {
      size_t begin = seg_idx;
      size_t end = std::min(seg_idx + kWindow, seg_count - 1);
      double best_d2 = std::numeric_limits<double>::infinity();
      double best_t = 0.0;
      size_t best_i = begin;

      for (size_t i = begin; i <= end; ++i) {
        double t = 0.0;
        const double d2 = point_seg_dist2(p, segs[i].a, segs[i].b, t);
        if (d2 < best_d2) {
          best_d2 = d2;
          best_t = t;
          best_i = i;
        }
      }

      seg_idx = best_i;
      out_edge_ids.push_back(segs[best_i].edge_id);
      out_node_ids.push_back(best_t <= 0.5 ? segs[best_i].node_a : segs[best_i].node_b);
    }

    return true;
  }

  void init_map_tf_if_needed(const nav_msgs::msg::Odometry & odom)
  {
    if (map_tf_initialized_) return;
    if (!graph_loaded_ || !path_start_valid_) return;
    if (planning_mode_ == PlanningMode::Default && !default_connector_resolved_) return;

    const double odom_x = odom.pose.pose.position.x;
    const double odom_y = odom.pose.pose.position.y;
    const double odom_yaw = yaw_from_quat(odom.pose.pose.orientation);

    NodeXY anchor = path_start_;
    double anchor_yaw = path_start_yaw_;
    bool anchor_yaw_valid = path_start_yaw_valid_;
    resolve_map_odom_anchor(anchor, anchor_yaw, anchor_yaw_valid);

    double yaw_offset = 0.0;
    if (map_odom_use_path_yaw_ && anchor_yaw_valid) {
      yaw_offset = normalize_angle(anchor_yaw - odom_yaw);
    }

    map_tf_yaw_ = normalize_angle(yaw_offset + map_odom_yaw_offset_);
    map_tf_c_ = std::cos(map_tf_yaw_);
    map_tf_s_ = std::sin(map_tf_yaw_);
    map_tf_x_ = anchor.x + map_odom_x_offset_ - (map_tf_c_ * odom_x - map_tf_s_ * odom_y);
    map_tf_y_ = anchor.y + map_odom_y_offset_ - (map_tf_s_ * odom_x + map_tf_c_ * odom_y);
    map_tf_initialized_ = true;

    if (publish_map_odom_tf_ && static_tf_broadcaster_ && !map_odom_published_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = now();
      tf.header.frame_id = map_frame_;
      tf.child_frame_id = odom_frame_;
      tf.transform.translation.x = map_tf_x_;
      tf.transform.translation.y = map_tf_y_;
      tf.transform.translation.z = 0.0;
      tf.transform.rotation.x = 0.0;
      tf.transform.rotation.y = 0.0;
      tf.transform.rotation.z = std::sin(map_tf_yaw_ * 0.5);
      tf.transform.rotation.w = std::cos(map_tf_yaw_ * 0.5);

      static_tf_broadcaster_->sendTransform(tf);
      map_odom_published_ = true;
      RCLCPP_INFO(get_logger(),
                  "Published static map->odom at (%.3f, %.3f, yaw=%.3f) from path start + odom",
                  tf.transform.translation.x, tf.transform.translation.y, map_tf_yaw_);
    }
  }

  geometry_msgs::msg::PoseStamped make_pose_xy(double x, double y) const
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = map_frame_;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    return pose;
  }

  double pose_point_distance(const geometry_msgs::msg::PoseStamped& pose, const NodeXY& point) const
  {
    return dist2d(pose.pose.position.x, pose.pose.position.y, point.x, point.y);
  }

  bool compute_path_start_yaw(const nav_msgs::msg::Path& path, double& yaw_out) const
  {
    if (path.poses.size() < 2) return false;
    const auto& p0 = path.poses.front().pose.position;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto& p = path.poses[i].pose.position;
      const double dx = p.x - p0.x;
      const double dy = p.y - p0.y;
      if (std::hypot(dx, dy) > 1e-3) {
        yaw_out = std::atan2(dy, dx);
        return true;
      }
    }
    return false;
  }

  void resolve_map_odom_anchor(NodeXY& anchor, double& yaw, bool& yaw_valid) const
  {
    if (planning_mode_ != PlanningMode::Default || selected_path_.poses.empty()) {
      return;
    }

    const auto& p = selected_path_.poses.front().pose.position;
    anchor = NodeXY{p.x, p.y};

    double selected_yaw = 0.0;
    if (compute_path_start_yaw(selected_path_, selected_yaw)) {
      yaw = selected_yaw;
      yaw_valid = true;
    }
  }

  std::string resolve_default_path_start_node_id()
  {
    if (!default_path_start_node_id_.empty() && nodes_.count(default_path_start_node_id_)) {
      return default_path_start_node_id_;
    }

    if (!load_graph_index_only_safe(graphml_path_)) {
      return {};
    }

    if (!cached_node_ids_.empty() && cached_node_ids_.front() >= 0) {
      const std::string candidate = std::to_string(cached_node_ids_.front());
      if (nodes_.count(candidate)) {
        default_path_start_node_id_ = candidate;
        return default_path_start_node_id_;
      }
    }

    if (!path_start_valid_) {
      return {};
    }

    default_path_start_node_id_ = find_nearest_node_id(path_start_.x, path_start_.y);
    return default_path_start_node_id_;
  }

  bool build_path_message_from_nodes(
    const std::string& start,
    const std::string& goal,
    nav_msgs::msg::Path& out_path,
    std::vector<int>& out_edge_ids,
    std::vector<int>& out_node_ids,
    NodeXY* out_start_raw = nullptr)
  {
    std::vector<std::string> node_ids;
    if (!astar_safe(start, goal, node_ids)) {
      RCLCPP_ERROR(get_logger(), "No path found: %s -> %s", start.c_str(), goal.c_str());
      return false;
    }

    const NodeXY start_raw = nodes_.at(start);

    std::vector<NodeXY> pts;
    pts.reserve(node_ids.size());
    for (const auto& nid : node_ids) {
      const auto& n = nodes_.at(nid);
      pts.push_back(n);
    }

    if (smoothing_method_ == "chaikin" && smoothing_iterations_ > 0) {
      pts = chaikin_smooth(pts, smoothing_iterations_);
    } else if (smoothing_method_ == "catmull") {
      pts = catmull_rom_spline(pts, spline_sample_ds_, spline_alpha_);
    } else if (smoothing_method_ == "bspline" || smoothing_method_ == "cubic") {
      pts = bspline_smooth(pts, spline_sample_ds_);
    }
    pts = resample(pts, RESAMPLE_DS);

    std::vector<int> edge_ids;
    std::vector<int> node_ids_dense;
    if (!build_dense_ids_from_path(node_ids, pts, edge_ids, node_ids_dense)) {
      RCLCPP_WARN(get_logger(), "Failed to build dense edge/node id arrays (sizes may be empty).");
    }

    nav_msgs::msg::Path msg;
    msg.header.frame_id = FRAME_ID;
    msg.header.stamp = now();

    msg.poses.reserve(pts.size());
    for (const auto& p : pts) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = FRAME_ID;
      ps.header.stamp = msg.header.stamp;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = 0.0;
      ps.pose.orientation.w = 1.0;
      msg.poses.push_back(ps);
    }

    out_path = std::move(msg);
    out_edge_ids = std::move(edge_ids);
    out_node_ids = std::move(node_ids_dense);
    if (out_start_raw) {
      *out_start_raw = start_raw;
    }
    return true;
  }

  void clear_selected_path()
  {
    selected_path_ = nav_msgs::msg::Path{};
    selected_edge_ids_.clear();
    selected_node_ids_.clear();
    default_connector_active_ = false;
    default_connector_activation_stamp_valid_ = false;
    default_connector_fresh_pose_updates_ = 0;
    connector_offset_idx_ = 0;
  }

  struct GpsStartSample
  {
    rclcpp::Time received_stamp;
    double x{0.0};
    double y{0.0};
  };

  bool find_nearest_node_id_with_distance(
    double x,
    double y,
    std::string& out_id,
    double& out_dist) const
  {
    out_id.clear();
    out_dist = std::numeric_limits<double>::infinity();
    for (const auto& kv : nodes_) {
      const double d = dist2d(kv.second.x, kv.second.y, x, y);
      if (d < out_dist) {
        out_dist = d;
        out_id = kv.first;
      }
    }
    return !out_id.empty() && std::isfinite(out_dist);
  }

  void update_gps_start_node_resolution(const geometry_msgs::msg::PoseStamped& gps_pose)
  {
    if (!use_gps_ || gps_start_node_resolved_) {
      return;
    }

    const rclcpp::Time received_stamp = now();
    gps_start_samples_.push_back(GpsStartSample{
      received_stamp,
      gps_pose.pose.position.x,
      gps_pose.pose.position.y});

    const double sample_retention_s =
      gps_start_stabilize_s_ + gps_start_sample_retention_margin_s_;
    while (!gps_start_samples_.empty()) {
      const double age = (received_stamp - gps_start_samples_.front().received_stamp).seconds();
      if (std::isfinite(age) && age > sample_retention_s) {
        gps_start_samples_.pop_front();
      } else {
        break;
      }
    }

    if (gps_start_samples_.size() < static_cast<std::size_t>(gps_start_min_samples_)) {
      return;
    }

    const double duration =
      (gps_start_samples_.back().received_stamp -
       gps_start_samples_.front().received_stamp).seconds();
    if (!std::isfinite(duration) || duration < gps_start_stabilize_s_) {
      return;
    }

    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const auto& sample : gps_start_samples_) {
      mean_x += sample.x;
      mean_y += sample.y;
    }
    mean_x /= static_cast<double>(gps_start_samples_.size());
    mean_y /= static_cast<double>(gps_start_samples_.size());

    double max_radius = 0.0;
    double rms_acc = 0.0;
    for (const auto& sample : gps_start_samples_) {
      const double d = dist2d(sample.x, sample.y, mean_x, mean_y);
      max_radius = std::max(max_radius, d);
      rms_acc += d * d;
    }
    const double rms =
      std::sqrt(rms_acc / static_cast<double>(gps_start_samples_.size()));

    if (max_radius > gps_start_stable_radius_m_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "[플래닝] GPS 시작점 안정화 중: samples=%zu duration=%.2fs mean=(%.3f,%.3f) max_r=%.3f rms=%.3f limit=%.3f",
        gps_start_samples_.size(), duration, mean_x, mean_y, max_radius, rms,
        gps_start_stable_radius_m_);
      return;
    }

    if (nodes_.empty() && !load_graph_index_only_safe(graphml_path_)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "[플래닝] GPS 시작 노드 결정 대기: graph index unavailable");
      return;
    }

    std::string nearest_id;
    double nearest_dist = 0.0;
    if (!find_nearest_node_id_with_distance(mean_x, mean_y, nearest_id, nearest_dist)) {
      return;
    }

    if (gps_start_node_max_dist_m_ > 0.0 && nearest_dist > gps_start_node_max_dist_m_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "[플래닝] GPS 시작 노드 결정 보류: nearest=%s dist=%.3f > %.3f mean=(%.3f,%.3f)",
        nearest_id.c_str(), nearest_dist, gps_start_node_max_dist_m_, mean_x, mean_y);
      return;
    }

    const auto it = nodes_.find(nearest_id);
    if (it == nodes_.end()) {
      return;
    }

    const std::size_t sample_count = gps_start_samples_.size();
    gps_start_node_id_ = nearest_id;
    gps_resolved_start_pose_ = make_pose_xy(it->second.x, it->second.y);
    gps_start_node_resolved_ = true;
    gps_start_samples_.clear();

    RCLCPP_INFO(
      get_logger(),
      "[플래닝] GPS 시작점 안정화 완료: node=%s node_xy=(%.3f,%.3f) mean=(%.3f,%.3f) dist=%.3f duration=%.2fs samples=%d",
      gps_start_node_id_.c_str(), it->second.x, it->second.y,
      mean_x, mean_y, nearest_dist, duration, static_cast<int>(sample_count));
  }

  bool resolve_default_entry_start_pose(geometry_msgs::msg::PoseStamped& out_pose) const
  {
    if (use_gps_) {
      if (!gps_start_node_resolved_ || !gps_resolved_start_pose_.has_value()) {
        return false;
      }
      out_pose = gps_resolved_start_pose_.value();
      return true;
    }

    if (!manual_start_enabled_) {
      return false;
    }

    out_pose = make_pose_xy(manual_start_x_, manual_start_y_);
    return true;
  }

  bool resolve_default_entry_monitor_pose(geometry_msgs::msg::PoseStamped& out_pose) const
  {
    if (has_external_start_pose_ && latest_start_pose_.has_value()) {
      out_pose = latest_start_pose_.value();
      return true;
    }

    if (use_gps_) {
      if (!latest_gps_start_pose_.has_value()) {
        return false;
      }
      out_pose = latest_gps_start_pose_.value();
      return true;
    }

    if (!latest_start_pose_.has_value()) {
      return false;
    }

    out_pose = latest_start_pose_.value();
    return true;
  }

  bool combine_entry_path_with_default(
    const geometry_msgs::msg::PoseStamped& start_pose,
    const nav_msgs::msg::Path& connector_path,
    const std::vector<int>& connector_node_ids)
  {
    if (cached_path_.poses.size() < 2) {
      return false;
    }

    nav_msgs::msg::Path merged;
    merged.header.frame_id = cached_path_.header.frame_id;
    merged.header.stamp = now();
    merged.poses.reserve(
      connector_path.poses.size() + cached_path_.poses.size() + 2);
    std::vector<int> merged_node_ids;
    merged_node_ids.reserve(
      connector_path.poses.size() + cached_path_.poses.size() + 2);

    geometry_msgs::msg::PoseStamped start_ps = start_pose;
    start_ps.header = merged.header;
    start_ps.pose.position.z = 0.0;
    start_ps.pose.orientation.x = 0.0;
    start_ps.pose.orientation.y = 0.0;
    start_ps.pose.orientation.z = 0.0;
    start_ps.pose.orientation.w = 1.0;

    auto append_linear_segment =
      [&](const geometry_msgs::msg::PoseStamped& from,
          const geometry_msgs::msg::PoseStamped& to) {
        const double dx = to.pose.position.x - from.pose.position.x;
        const double dy = to.pose.position.y - from.pose.position.y;
        const double len = std::hypot(dx, dy);
        if (len <= 1e-6) {
          return;
        }

        const double step = std::max(0.02, RESAMPLE_DS);
        const int segments = std::max(1, static_cast<int>(std::ceil(len / step)));
        for (int i = 0; i < segments; ++i) {
          const double t = static_cast<double>(i) / static_cast<double>(segments);
          geometry_msgs::msg::PoseStamped ps = from;
          ps.header = merged.header;
          ps.pose.position.x = from.pose.position.x + t * dx;
          ps.pose.position.y = from.pose.position.y + t * dy;
          ps.pose.position.z = 0.0;
          ps.pose.orientation.x = 0.0;
          ps.pose.orientation.y = 0.0;
          ps.pose.orientation.z = 0.0;
          ps.pose.orientation.w = 1.0;
          if (merged.poses.empty() ||
              dist2d(merged.poses.back().pose.position.x,
                     merged.poses.back().pose.position.y,
                     ps.pose.position.x,
                     ps.pose.position.y) > 1e-6) {
            merged.poses.push_back(ps);
            // start_seg 보간점은 graphML 외부 → -1 sentinel.
            merged_node_ids.push_back(-1);
          }
        }
      };

    if (connector_path.poses.empty()) {
      merged.poses.push_back(start_ps);
      merged_node_ids.push_back(-1);
    } else {
      append_linear_segment(start_ps, connector_path.poses.front());
    }

    for (size_t i = 0; i < connector_path.poses.size(); ++i) {
      auto ps = connector_path.poses[i];
      ps.header = merged.header;
      if (!merged.poses.empty() &&
          dist2d(merged.poses.back().pose.position.x,
                 merged.poses.back().pose.position.y,
                 ps.pose.position.x,
                 ps.pose.position.y) <= 1e-6) {
        continue;
      }
      merged.poses.push_back(ps);
      const int nid =
        (i < connector_node_ids.size()) ? connector_node_ids[i] : -1;
      merged_node_ids.push_back(nid);
    }

    size_t default_begin = 0;
    if (!merged.poses.empty() && !cached_path_.poses.empty()) {
      const auto& last = merged.poses.back().pose.position;
      const auto& first_default = cached_path_.poses.front().pose.position;
      if (dist2d(last.x, last.y, first_default.x, first_default.y) < 1e-3) {
        default_begin = 1;
      }
    }

    for (size_t i = default_begin; i < cached_path_.poses.size(); ++i) {
      auto ps = cached_path_.poses[i];
      ps.header = merged.header;
      merged.poses.push_back(ps);
      const int nid =
        (i < cached_node_ids_.size()) ? cached_node_ids_[i] : -1;
      merged_node_ids.push_back(nid);
    }

    if (merged.poses.size() < 2) {
      return false;
    }

    if (merged_node_ids.size() != merged.poses.size()) {
      RCLCPP_ERROR(
        get_logger(),
        "combine_entry_path_with_default: node_id size mismatch (poses=%zu node_ids=%zu). fallback to clear().",
        merged.poses.size(), merged_node_ids.size());
      merged_node_ids.clear();
    }

    selected_path_ = std::move(merged);
    selected_edge_ids_.clear();
    selected_node_ids_ = std::move(merged_node_ids);
    default_connector_active_ = true;
    default_connector_activation_stamp_ = now();
    default_connector_activation_stamp_valid_ = true;
    default_connector_fresh_pose_updates_ = 0;
    // selected_path_ 안에서 cached_path_ 시작 인덱스. 이후 connector 절단 시
    // patch nearest search 의 lower bound 로 사용된다.
    connector_offset_idx_ = (selected_path_.poses.size() > cached_path_.poses.size())
                              ? (selected_path_.poses.size() - cached_path_.poses.size())
                              : 0;
    return true;
  }

  bool try_start_from_near_default_path(const geometry_msgs::msg::PoseStamped& start_pose)
  {
    if (cached_path_.poses.size() < 2) {
      return false;
    }

    size_t idx = 0;
    if (!nearest_path_index_from_pose(cached_path_, start_pose, 0, idx)) {
      return false;
    }

    const auto& nearest = cached_path_.poses[idx].pose.position;
    const double nearest_dist =
      std::hypot(nearest.x - start_pose.pose.position.x,
                 nearest.y - start_pose.pose.position.y);
    if (nearest_dist > default_start_match_dist_m_) {
      return false;
    }

    if (idx + 2 >= cached_path_.poses.size()) {
      idx = (cached_path_.poses.size() > 2) ? (cached_path_.poses.size() - 2) : 0;
    }

    selected_path_ = cached_path_;
    selected_path_.poses.erase(
      selected_path_.poses.begin(),
      selected_path_.poses.begin() + static_cast<std::ptrdiff_t>(idx));

    if (!cached_edge_ids_.empty() && cached_edge_ids_.size() == cached_path_.poses.size()) {
      selected_edge_ids_.assign(cached_edge_ids_.begin() + idx, cached_edge_ids_.end());
    } else {
      selected_edge_ids_.clear();
    }

    if (!cached_node_ids_.empty() && cached_node_ids_.size() == cached_path_.poses.size()) {
      selected_node_ids_.assign(cached_node_ids_.begin() + idx, cached_node_ids_.end());
    } else {
      selected_node_ids_.clear();
    }

    default_connector_active_ = false;
    default_connector_activation_stamp_valid_ = false;
    default_connector_fresh_pose_updates_ = 0;
    connector_offset_idx_ = 0;
    default_connector_resolved_ = true;

    RCLCPP_INFO(
      get_logger(),
      "default mode: start pose is on default path (idx=%zu/%zu dist=%.3f <= %.3f). resume path forward.",
      idx,
      cached_path_.poses.size(),
      nearest_dist,
      default_start_match_dist_m_);
    return true;
  }

  bool try_build_default_entry_connector(const geometry_msgs::msg::PoseStamped& start_pose)
  {
    const double start_dist = pose_point_distance(start_pose, path_start_);
    const double direct_dist = std::max(0.0, default_start_direct_dist_m_);
    if (start_dist <= direct_dist) {
      set_active_path_from_global();
      default_connector_resolved_ = true;
      RCLCPP_INFO(
        get_logger(),
        "default mode: current pose already at path start (dist=%.3f <= %.3f). use default path directly.",
        start_dist,
        direct_dist);
      return true;
    }

    const std::string default_start_id = resolve_default_path_start_node_id();
    if (default_start_id.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "default mode: failed to resolve default path start node. fallback to default path.");
      set_active_path_from_global();
      default_connector_resolved_ = true;
      return false;
    }

    std::string connector_start_id;
    nav_msgs::msg::Path connector_path;
    std::vector<int> connector_edge_ids;
    std::vector<int> connector_node_ids;
    if (!resolve_default_connector_start(
          start_pose,
          default_start_id,
          connector_start_id,
          connector_path,
          connector_edge_ids,
          connector_node_ids)) {
      RCLCPP_WARN(
        get_logger(),
        "default mode: failed to resolve connector start node from start pose. fallback to default path.");
      set_active_path_from_global();
      default_connector_resolved_ = true;
      return false;
    }

    if (connector_start_id == default_start_id &&
        start_dist <= direct_dist) {
      set_active_path_from_global();
      default_connector_resolved_ = true;
      RCLCPP_INFO(
        get_logger(),
        "default mode: current pose already at path start (dist=%.3f <= %.3f, start_node=%s). use default path directly.",
        start_dist,
        direct_dist,
        default_start_id.c_str());
      return true;
    }

    if (connector_start_id == default_start_id) {
      nav_msgs::msg::Path direct_connector;
      direct_connector.header.frame_id = cached_path_.header.frame_id;
      direct_connector.header.stamp = now();
      auto first_default = cached_path_.poses.front();
      first_default.header = direct_connector.header;
      direct_connector.poses.push_back(first_default);

      // direct_connector 는 cached_path_ 의 첫 점만 1 개 담음 → node_id 도 cached_node_ids_[0].
      std::vector<int> direct_connector_node_ids;
      if (!cached_node_ids_.empty()) {
        direct_connector_node_ids.push_back(cached_node_ids_.front());
      } else {
        direct_connector_node_ids.push_back(-1);
      }

      if (!combine_entry_path_with_default(start_pose, direct_connector, direct_connector_node_ids)) {
        RCLCPP_WARN(
          get_logger(),
          "default mode: failed to build direct connector to default path start. fallback to default path.");
        set_active_path_from_global();
        default_connector_resolved_ = true;
        return false;
      }

      default_connector_resolved_ = true;
      RCLCPP_INFO(
        get_logger(),
        "default mode: built direct connector to default path start pose (start_node=%s, dist=%.3f).",
        default_start_id.c_str(),
        start_dist);
      return true;
    }

    if (!combine_entry_path_with_default(start_pose, connector_path, connector_node_ids)) {
      RCLCPP_WARN(
        get_logger(),
        "default mode: failed to combine connector path with default path. fallback to default path.");
      set_active_path_from_global();
      default_connector_resolved_ = true;
      return false;
    }

    default_connector_resolved_ = true;
    RCLCPP_INFO(
      get_logger(),
      "default mode: built connector path from current pose to default path start. start_dist=%.3f start_node=%s target_node=%s merged_poses=%zu",
      start_dist,
      connector_start_id.c_str(),
      default_start_id.c_str(),
      selected_path_.poses.size());
    return true;
  }

  void maybe_finish_default_entry_connector()
  {
    if (planning_mode_ != PlanningMode::Default || !default_connector_active_) {
      return;
    }
    if (!path_start_valid_) {
      return;
    }

    if (default_connector_activation_stamp_valid_) {
      const rclcpp::Duration active_for = now() - default_connector_activation_stamp_;
      if (active_for.seconds() < default_connector_min_active_s_) {
        return;
      }
      if (default_connector_fresh_pose_updates_ < default_connector_min_fresh_pose_updates_) {
        return;
      }
    }

    geometry_msgs::msg::PoseStamped monitor_pose;
    if (!resolve_default_entry_monitor_pose(monitor_pose)) {
      return;
    }

    const double d = pose_point_distance(monitor_pose, path_start_);

    if (d > default_connector_merge_dist_m_) {
      return;
    }

    // selected_path_ 통째 교체하지 않음 — control 측 size_changed reseed 회피.
    // selected_path_ = [connector + cached] 그대로 유지하면 control_path size 가
    // 불변이라 last_nearest_idx_/last_target_idx_ 가 연속 갱신되어 lookahead 끊김
    // 없음. connector 부분 (selected_path_[0..connector_offset_idx_-1]) 은 차량이
    // 이미 통과 → windowed forward search 영향 0. patch nearest search 만
    // connector_offset_idx_ 로 lower bound 적용 (build_local_patch_from_locked).
    default_connector_active_ = false;
    default_connector_activation_stamp_valid_ = false;
    default_connector_fresh_pose_updates_ = 0;
    RCLCPP_INFO(
      get_logger(),
      "default mode: connector merge confirmed (size unchanged, connector_offset=%zu) dist=%.3f",
      connector_offset_idx_, d);
  }

  void prepare_default_mode_entry_resolution()
  {
    if (planning_mode_ != PlanningMode::Default || !graph_loaded_) {
      return;
    }

    default_connector_resolved_ = false;
    default_connector_active_ = false;
    default_path_start_node_id_.clear();
    connector_offset_idx_ = 0;

    geometry_msgs::msg::PoseStamped start_pose;
    if (!resolve_default_entry_start_pose(start_pose)) {
      if (use_gps_) {
        clear_selected_path();
        RCLCPP_INFO_THROTTLE(
          get_logger(),
          *get_clock(),
          3000 /*ms*/,
          "[플래닝] GPS 시작 노드 안정화 대기 중 (%s) — 진입 커넥터 보류",
          gps_topic_.c_str());
      } else {
        RCLCPP_WARN(
          get_logger(),
          "default mode: manual start pose not provided while use_gps=false. fallback to default path.");
        set_active_path_from_global();
        default_connector_resolved_ = true;
      }
      return;
    }

    try_build_default_entry_connector(start_pose);
  }

  // ---------------------------
  // Build cached nav_msgs/Path (never throw)
  // ---------------------------
  bool build_path_cached_safe(const std::string& start, const std::string& goal)
  {
    NodeXY start_raw{0.0, 0.0};
    nav_msgs::msg::Path path_msg;
    std::vector<int> edge_ids;
    std::vector<int> node_ids_dense;
    if (!build_path_message_from_nodes(
          start, goal, path_msg, edge_ids, node_ids_dense, &start_raw)) {
      return false;
    }

    cached_path_ = std::move(path_msg);
    cached_edge_ids_ = std::move(edge_ids);
    cached_node_ids_ = std::move(node_ids_dense);
    last_track_node_ids_msg_.data.clear();
    track_node_ids_dirty_ = true;
    graph_loaded_ = true;
    set_active_path_from_global();

    path_start_ = start_raw;
    path_start_valid_ = true;
    std::vector<NodeXY> cached_pts;
    cached_pts.reserve(cached_path_.poses.size());
    for (const auto& ps : cached_path_.poses) {
      cached_pts.push_back(NodeXY{ps.pose.position.x, ps.pose.position.y});
    }
    path_start_yaw_valid_ = compute_start_yaw(cached_pts, path_start_yaw_);

    RCLCPP_INFO(get_logger(), "Cached path built. poses=%zu",
                cached_path_.poses.size());
    if (!cached_edge_ids_.empty() && cached_edge_ids_.size() != cached_path_.poses.size()) {
      RCLCPP_WARN(get_logger(), "edge_ids size(%zu) != path poses(%zu)",
                  cached_edge_ids_.size(), cached_path_.poses.size());
    }
    if (!cached_node_ids_.empty() && cached_node_ids_.size() != cached_path_.poses.size()) {
      RCLCPP_WARN(get_logger(), "node_ids size(%zu) != path poses(%zu)",
                  cached_node_ids_.size(), cached_path_.poses.size());
    }
    publish_start_goal_info();
    return true;
  }

  static std::string trim_copy(const std::string& s)
  {
    const char* ws = " \t\r\n";
    const auto b = s.find_first_not_of(ws);
    if (b == std::string::npos) return {};
    const auto e = s.find_last_not_of(ws);
    return s.substr(b, e - b + 1);
  }

  std::string find_nearest_node_id(double x, double y) const
  {
    std::string best_id;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (const auto& kv : nodes_) {
      const double dx = kv.second.x - x;
      const double dy = kv.second.y - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_id = kv.first;
      }
    }
    return best_id;
  }

  std::vector<std::pair<std::string, double>> collect_nearest_node_candidates(
    double x,
    double y,
    std::size_t max_count) const
  {
    std::vector<std::pair<std::string, double>> candidates;
    candidates.reserve(nodes_.size());
    for (const auto& kv : nodes_) {
      const double dx = kv.second.x - x;
      const double dy = kv.second.y - y;
      candidates.emplace_back(kv.first, dx * dx + dy * dy);
    }

    std::sort(
      candidates.begin(),
      candidates.end(),
      [](const auto& a, const auto& b) { return a.second < b.second; });

    if (candidates.size() > max_count) {
      candidates.resize(max_count);
    }
    return candidates;
  }

  double compute_path_length_2d(const nav_msgs::msg::Path& path) const
  {
    if (path.poses.size() < 2) {
      return 0.0;
    }
    double len = 0.0;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto& a = path.poses[i - 1].pose.position;
      const auto& b = path.poses[i].pose.position;
      len += std::hypot(b.x - a.x, b.y - a.y);
    }
    return len;
  }

  bool resolve_default_connector_start(
    const geometry_msgs::msg::PoseStamped& start_pose,
    const std::string& default_start_id,
    std::string& out_start_id,
    nav_msgs::msg::Path& out_path,
    std::vector<int>& out_edge_ids,
    std::vector<int>& out_node_ids)
  {
    const double sx = start_pose.pose.position.x;
    const double sy = start_pose.pose.position.y;
    const auto candidates = collect_nearest_node_candidates(sx, sy, 24);
    if (candidates.empty()) {
      return false;
    }

    bool best_valid = false;
    double best_score = std::numeric_limits<double>::infinity();

    for (const auto& candidate : candidates) {
      nav_msgs::msg::Path candidate_path;
      std::vector<int> candidate_edge_ids;
      std::vector<int> candidate_node_ids;
      if (!build_path_message_from_nodes(
            candidate.first,
            default_start_id,
            candidate_path,
            candidate_edge_ids,
            candidate_node_ids,
            nullptr)) {
        continue;
      }

      size_t attach_idx = 0;
      if (!nearest_path_index_from_pose_prefix(
            candidate_path,
            start_pose,
            default_connector_trim_search_dist_m_,
            attach_idx)) {
        continue;
      }

      if (attach_idx > 0 && attach_idx < candidate_path.poses.size()) {
        candidate_path.poses.erase(
          candidate_path.poses.begin(),
          candidate_path.poses.begin() + static_cast<std::ptrdiff_t>(attach_idx));
        if (!candidate_edge_ids.empty() && candidate_edge_ids.size() > attach_idx) {
          candidate_edge_ids.erase(
            candidate_edge_ids.begin(),
            candidate_edge_ids.begin() + static_cast<std::ptrdiff_t>(attach_idx));
        } else {
          candidate_edge_ids.clear();
        }
        if (!candidate_node_ids.empty() && candidate_node_ids.size() > attach_idx) {
          candidate_node_ids.erase(
            candidate_node_ids.begin(),
            candidate_node_ids.begin() + static_cast<std::ptrdiff_t>(attach_idx));
        } else {
          candidate_node_ids.clear();
        }
      }

      if (candidate_path.poses.empty()) {
        continue;
      }

      const auto& attach_pose = candidate_path.poses.front().pose.position;
      const double entry_dist = std::hypot(attach_pose.x - sx, attach_pose.y - sy);
      const double path_len = compute_path_length_2d(candidate_path);
      double score = 3.0 * entry_dist + 0.10 * path_len;
      if (candidate.first == default_start_id &&
          entry_dist > default_start_match_dist_m_) {
        score += 100.0;
      }

      if (!best_valid || score < best_score) {
        best_valid = true;
        best_score = score;
        out_start_id = candidate.first;
        out_path = std::move(candidate_path);
        out_edge_ids = std::move(candidate_edge_ids);
        out_node_ids = std::move(candidate_node_ids);
      }
    }

    return best_valid;
  }

  bool replan_from_current_pose(bool force)
  {
    if (!graph_loaded_ || !latest_start_pose_) {
      if (!graph_loaded_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000 /*ms*/,
                             "Cannot replan: graph/path not loaded yet.");
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000 /*ms*/,
                             "Cannot replan: start_pose_topic has no message yet.");
      }
      return false;
    }
    const auto& p = latest_start_pose_.value();
    const std::string start_id = find_nearest_node_id(p.pose.position.x, p.pose.position.y);
    if (start_id.empty() || goal_node_id_.empty()) {
      return false;
    }
    if (!force && start_id == last_planned_start_ && goal_node_id_ == last_planned_goal_) {
      return false;
    }
    start_node_id_ = start_id;
    if (!build_path_cached_safe(start_node_id_, goal_node_id_)) {
      RCLCPP_WARN(get_logger(), "Replan failed: start=%s goal=%s",
                  start_node_id_.c_str(), goal_node_id_.c_str());
      return false;
    }
    last_planned_start_ = start_node_id_;
    last_planned_goal_ = goal_node_id_;
    return true;
  }

  void set_active_path_from_global()
  {
    selected_path_ = cached_path_;
    selected_edge_ids_ = cached_edge_ids_;
    selected_node_ids_ = cached_node_ids_;
    default_connector_active_ = false;
    default_connector_activation_stamp_valid_ = false;
    default_connector_fresh_pose_updates_ = 0;
    // selected_path_ 가 cached 만이라 connector 영역 없음.
    connector_offset_idx_ = 0;
  }

  bool nearest_path_index_from_pose(const nav_msgs::msg::Path& path,
                                    const geometry_msgs::msg::PoseStamped& pose,
                                    size_t min_index,
                                    size_t& out_idx) const
  {
    if (path.poses.empty()) return false;
    const size_t begin = std::min(min_index, path.poses.size() - 1);
    const double px = pose.pose.position.x;
    const double py = pose.pose.position.y;

    size_t best = begin;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (size_t i = begin; i < path.poses.size(); ++i) {
      const double dx = path.poses[i].pose.position.x - px;
      const double dy = path.poses[i].pose.position.y - py;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }
    out_idx = best;
    return std::isfinite(best_d2);
  }

  bool nearest_path_index_from_pose_prefix(const nav_msgs::msg::Path& path,
                                           const geometry_msgs::msg::PoseStamped& pose,
                                           double prefix_dist_m,
                                           size_t& out_idx) const
  {
    if (path.poses.empty()) return false;

    size_t end_exclusive = path.poses.size();
    if (prefix_dist_m > 0.0 && path.poses.size() > 1) {
      double acc = 0.0;
      end_exclusive = 1;
      for (size_t i = 1; i < path.poses.size(); ++i) {
        const auto& a = path.poses[i - 1].pose.position;
        const auto& b = path.poses[i].pose.position;
        acc += std::hypot(b.x - a.x, b.y - a.y);
        end_exclusive = i + 1;
        if (acc >= prefix_dist_m) {
          break;
        }
      }
    }

    const double px = pose.pose.position.x;
    const double py = pose.pose.position.y;
    size_t best = 0;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < end_exclusive; ++i) {
      const double dx = path.poses[i].pose.position.x - px;
      const double dy = path.poses[i].pose.position.y - py;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }

    out_idx = best;
    return std::isfinite(best_d2);
  }

  void set_active_path_global_trimmed_from_pose()
  {
    if (!latest_start_pose_.has_value() || cached_path_.poses.size() < 2) {
      set_active_path_from_global();
      return;
    }

    size_t idx = 0;
    if (!nearest_path_index_from_pose(cached_path_, latest_start_pose_.value(), global_resume_min_index_, idx)) {
      set_active_path_from_global();
      return;
    }
    if (idx + 2 >= cached_path_.poses.size()) {
      idx = (cached_path_.poses.size() > 2) ? (cached_path_.poses.size() - 2) : 0;
    }

    global_resume_min_index_ = idx;
    selected_path_ = cached_path_;
    selected_path_.poses.erase(selected_path_.poses.begin(),
                               selected_path_.poses.begin() + idx);

    if (!cached_edge_ids_.empty() && cached_edge_ids_.size() == cached_path_.poses.size()) {
      selected_edge_ids_.assign(cached_edge_ids_.begin() + idx, cached_edge_ids_.end());
    } else {
      selected_edge_ids_.clear();
    }
    if (!cached_node_ids_.empty() && cached_node_ids_.size() == cached_path_.poses.size()) {
      selected_node_ids_.assign(cached_node_ids_.begin() + idx, cached_node_ids_.end());
    } else {
      selected_node_ids_.clear();
    }
    default_connector_active_ = false;
    default_connector_activation_stamp_valid_ = false;
    default_connector_fresh_pose_updates_ = 0;
    connector_offset_idx_ = 0;
    RCLCPP_INFO(get_logger(), "Switched to global path from nearest index=%zu/%zu",
                idx, cached_path_.poses.size());
  }

  bool set_selected_path_trimmed_from_pose(const nav_msgs::msg::Path& source_path,
                                           const std::vector<int>& source_edge_ids,
                                           const std::vector<int>& source_node_ids,
                                           size_t min_index,
                                           size_t& out_idx)
  {
    if (!latest_start_pose_.has_value() || source_path.poses.size() < 2) {
      return false;
    }

    size_t idx = 0;
    if (!nearest_path_index_from_pose(source_path, latest_start_pose_.value(), min_index, idx)) {
      return false;
    }
    if (idx + 2 >= source_path.poses.size()) {
      idx = (source_path.poses.size() > 2) ? (source_path.poses.size() - 2) : 0;
    }

    selected_path_ = source_path;
    selected_path_.poses.erase(selected_path_.poses.begin(),
                               selected_path_.poses.begin() + idx);

    if (!source_edge_ids.empty() && source_edge_ids.size() == source_path.poses.size()) {
      selected_edge_ids_.assign(source_edge_ids.begin() + idx, source_edge_ids.end());
    } else {
      selected_edge_ids_.clear();
    }
    if (!source_node_ids.empty() && source_node_ids.size() == source_path.poses.size()) {
      selected_node_ids_.assign(source_node_ids.begin() + idx, source_node_ids.end());
    } else {
      selected_node_ids_.clear();
    }

    out_idx = idx;
    return true;
  }

  // 즉시 /control_path 발행 (on_timer 2Hz 주기 대기 없이). on_patch_path 콜백과
  // on_timer 양쪽에서 호출해 동일 경로를 통해 publish 가능.
  // graph 미로드 / cached_path_ 미준비 시 noop.
  void publish_control_path_now()
  {
    if (!graph_loaded_) return;
    if (cached_path_.poses.empty()) return;

    if (planning_mode_ == PlanningMode::Parking) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "[플래닝] 주차 모드 — /control_path 발행 스킵");
      return;
    }

    // default 모드에서 connector 해결 전엔 /control_path 발행 보류.
    // pf_localizer가 /control_path를 구독(launch remapping)해 첫 메시지의 poses[0]을
    // path_start로 latch하는데, connector 미해결 상태에서 발행하면 selected_path_ =
    // cached_path_이라 CSV 시작점으로 latch → manual_start 무시되는 회귀 재발.
    if (planning_mode_ == PlanningMode::Default && !default_connector_resolved_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "[플래닝] 진입 커넥터 미해결 — /control_path 발행 대기 중");
      return;
    }

    if (selected_path_.poses.empty()) {
      set_active_path_from_global();
    }
    if (selected_path_.poses.empty()) return;  // safety

    // 첫 publish 진단 로그 (한 번만)
    static bool first_publish_logged = false;
    if (!first_publish_logged && !selected_path_.poses.empty()) {
      const auto& p0 = selected_path_.poses.front().pose.position;
      const auto& pn = selected_path_.poses.back().pose.position;
      RCLCPP_INFO(get_logger(),
        "control_path first publish: patch_active=%d selected_size=%zu "
        "poses[0]=(%.3f,%.3f) poses[last]=(%.3f,%.3f) manual_start=(%.3f,%.3f) "
        "connector_active=%d connector_resolved=%d",
        int(patch_path_active_), selected_path_.poses.size(),
        p0.x, p0.y, pn.x, pn.y,
        manual_start_x_, manual_start_y_,
        int(default_connector_active_), int(default_connector_resolved_));
      first_publish_logged = true;
    }

    const rclcpp::Time t = now();

    if (patch_path_active_ && !patch_path_cache_.poses.empty()) {
      patch_path_cache_.header.stamp = t;
      if (patch_path_cache_.header.frame_id.empty()) {
        patch_path_cache_.header.frame_id = FRAME_ID;
      }
      for (auto& ps : patch_path_cache_.poses) {
        ps.header.stamp = t;
      }
      control_path_pub_->publish(patch_path_cache_);
    } else {
      selected_path_.header.stamp = t;
      if (selected_path_.header.frame_id.empty()) {
        selected_path_.header.frame_id = FRAME_ID;
      }
      for (auto& ps : selected_path_.poses) {
        ps.header.stamp = t;
      }
      control_path_pub_->publish(selected_path_);
    }
  }

  // ======================================================================
  // In-process patch (obstacle_path_patcher.py에서 이전)
  // 근거: 0421_research/global_planning_inline_patch_plan.md
  // ======================================================================

  static inline double smootherstep01(double x)
  {
    if (x <= 0.0) return 0.0;
    if (x >= 1.0) return 1.0;
    return x * x * x * (x * (x * 6.0 - 15.0) + 10.0);
  }

  std::vector<double> build_arc_length_from_path(const nav_msgs::msg::Path& p) const
  {
    std::vector<double> s(p.poses.size(), 0.0);
    for (size_t i = 1; i < p.poses.size(); ++i) {
      const auto& a = p.poses[i - 1].pose.position;
      const auto& b = p.poses[i].pose.position;
      s[i] = s[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
    }
    return s;
  }

  static size_t index_from_s_bisect(const std::vector<double>& s_list, double target_s)
  {
    if (s_list.empty()) return 0;
    auto it = std::lower_bound(s_list.begin(), s_list.end(), target_s);
    if (it == s_list.end()) return s_list.size() - 1;
    size_t idx = static_cast<size_t>(std::distance(s_list.begin(), it));
    if (idx > 0 &&
        (target_s - s_list[idx - 1]) < (s_list[idx] - target_s)) {
      idx -= 1;
    }
    return idx;
  }

  struct Vec2D { double x; double y; };

  static Vec2D path_normal_at_index(const nav_msgs::msg::Path& p, size_t i)
  {
    if (p.poses.empty()) return {0.0, 1.0};
    const size_t i_prev = (i == 0) ? 0 : i - 1;
    const size_t i_next = std::min(p.poses.size() - 1, i + 1);
    const double dx = p.poses[i_next].pose.position.x - p.poses[i_prev].pose.position.x;
    const double dy = p.poses[i_next].pose.position.y - p.poses[i_prev].pose.position.y;
    const double len = std::hypot(dx, dy);
    if (len < 1e-9) return {0.0, 1.0};
    // tangent (dx,dy)를 90° CCW 회전 → left normal (-dy, dx)
    return { -dy / len, dx / len };
  }

  bool project_obstacle_to_path(
    const nav_msgs::msg::Path& path,
    const std::vector<double>& s_list,
    const seame_msgs::msg::ObstacleState& obs,
    size_t seed_idx,
    size_t& out_idx) const
  {
    if (path.poses.empty()) return false;
    // Prefer s_obs from msg if valid
    if (std::isfinite(obs.s_obs) && obs.s_obs >= 0.0 && !s_list.empty()) {
      out_idx = index_from_s_bisect(s_list, static_cast<double>(obs.s_obs));
      if (out_idx >= path.poses.size()) out_idx = path.poses.size() - 1;
      return true;
    }
    // Fallback: nearest point by x_local/y_local (map frame 가정)
    if (!std::isfinite(obs.x_local) || !std::isfinite(obs.y_local)) return false;
    double best_d2 = std::numeric_limits<double>::infinity();
    size_t best = seed_idx < path.poses.size() ? seed_idx : 0;
    for (size_t i = (seed_idx < path.poses.size() ? seed_idx : 0);
         i < path.poses.size(); ++i) {
      const double dx = path.poses[i].pose.position.x - obs.x_local;
      const double dy = path.poses[i].pose.position.y - obs.y_local;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }
    out_idx = best;
    return std::isfinite(best_d2);
  }

  uint64_t compute_path_uid(const nav_msgs::msg::Path& p) const
  {
    if (p.poses.size() < 2) return 0;
    // FNV-1a-like 단순 해시 (size + 첫/끝 점)
    uint64_t h = 0xcbf29ce484222325ULL;
    auto mix = [&](double v) {
      uint64_t u = 0;
      std::memcpy(&u, &v, sizeof(v));
      h ^= u;
      h *= 0x100000001b3ULL;
    };
    const auto& a = p.poses.front().pose.position;
    const auto& b = p.poses.back().pose.position;
    mix(a.x); mix(a.y); mix(b.x); mix(b.y);
    mix(static_cast<double>(p.poses.size()));
    return h;
  }

  void on_locked_obstacle(const seame_msgs::msg::ObstacleState::SharedPtr msg)
  {
    if (!msg) return;
    latest_locked_obstacle_ = msg;
    last_locked_obstacle_stamp_ = now();

    // 진단: 받은 msg 매번 기록 (throttled)
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 500,
      "[장애물] id=%d s=%.2f d=%.2f patch=%d zone=%d",
      int(msg->track_id), float(msg->s_obs), float(msg->d_obs),
      int(patch_path_active_), int(in_lane_change_zone_));

    // 비활성 신호 (track_id < 0) — 즉시 clear하지 않는다.
    // 이유: patch 시작 직후 차량이 옆 차선으로 들어가는 순간, obstacle이
    // 차량 측면으로 밀려나 obstacle_roi_filter의 forward-detection 필터를
    // 통과 못 하고 track_id=-1 발행되는 경우가 있음. 이때 즉시 clear하면
    // patch가 개시되자마자 꺼져 실제 회피가 안 됨.
    // lifecycle은 update_active_patch_state의 lock_lost + min_hold_sec(8s)에
    // 맡긴다: lock이 1초 이상 stale이면 lock_lost 사유 기록, min_hold 경과
    // 후에만 clear. 사용자 직관 "patch 후 몇 초간 noise 무시"와 일치.
    if (msg->track_id < 0) {
      return;
    }

    // 이미 활성 — timer가 lifecycle 관리. refresh stamp만 기록되고 리턴.
    if (patch_path_active_) {
      patch_last_lock_valid_stamp_ = last_locked_obstacle_stamp_;
      return;
    }

    // Zone 밖이면 patch 생성 안 함 (stop_path 기능은 버림 — LongitudinalCommand STOP으로 대체)
    if (patch_stop_outside_zone_enabled_ && !in_lane_change_zone_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "locked obstacle received but outside lane_change_zone; patch skipped");
      return;
    }

    if (!graph_loaded_ || cached_path_.poses.empty() || !latest_start_pose_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "locked obstacle received but base/pose not ready");
      return;
    }

    if (build_local_patch_from_locked(*msg)) {
      patch_path_active_ = true;
      patch_applied_stamp_ = now();
      patch_last_lock_valid_stamp_ = last_locked_obstacle_stamp_;
      patch_track_id_ = static_cast<int>(msg->track_id);
      patch_clear_pending_ = false;
      patch_clear_reason_.clear();
      publish_control_path_now();
      RCLCPP_INFO(get_logger(),
        "patch activated (in-process): track_id=%d poses=%zu",
        patch_track_id_, patch_path_cache_.poses.size());
    }
  }

  bool build_local_patch_from_locked(const seame_msgs::msg::ObstacleState& obs)
  {
    const auto& base = selected_path_;  // connector/cached 반영된 active 경로
    if (base.poses.size() < 2) return false;

    // connector 절단 후엔 nearest search 가 connector 영역 (0..connector_offset_idx_-1)
    // 로 점프하는 것을 차단. closed loop 트랙에서 path_start ≈ path_end 라 차량이
    // cached 끝쯤일 때 nearest 가 connector 시작 인덱스로 떨어질 수 있음.
    const size_t patch_search_min =
      default_connector_active_ ? 0 : connector_offset_idx_;
    size_t ego_idx = patch_search_min;
    if (!nearest_path_index_from_pose(base, latest_start_pose_.value(), patch_search_min, ego_idx)) {
      return false;
    }

    const auto s_list = build_arc_length_from_path(base);
    if (s_list.empty()) return false;
    const double ego_s = s_list[ego_idx];

    size_t obs_idx = ego_idx;
    if (!project_obstacle_to_path(base, s_list, obs, ego_idx, obs_idx)) {
      return false;
    }
    if (obs_idx >= base.poses.size()) return false;

    const double obs_s = s_list[obs_idx];
    const double s_ahead = obs_s - ego_s;
    if (s_ahead < -patch_backtrack_allow_m_) return false;
    if (s_ahead < patch_min_obs_ahead_m_) return false;
    if (patch_max_obs_ahead_m_ > 0.0 && s_ahead > patch_max_obs_ahead_m_) return false;

    double obs_len = patch_default_obs_len_m_;
    if (std::isfinite(obs.length_est) && obs.length_est > 0.05) {
      obs_len = static_cast<double>(obs.length_est);
    }

    const double front_clear = in_highway_zone_
      ? patch_highway_front_clear_m_
      : patch_front_clear_m_;
    const double front_ext = std::max(
      0.05, front_clear + 0.5 * obs_len + 0.5 * patch_ego_length_m_);
    const double rear_ext = std::max(
      0.05, patch_rear_clear_m_ + 0.5 * obs_len + 0.5 * patch_ego_length_m_);

    // ramp 시작점을 차량 쪽으로 extra_leadin_m만큼 당겨 lookahead가 즉시 반응.
    double start_s_target = std::max(ego_s,
      obs_s - rear_ext - std::max(0.0, patch_extra_leadin_m_));
    double end_s_target = obs_s + front_ext;

    size_t start_idx = index_from_s_bisect(s_list, start_s_target);
    size_t end_idx = index_from_s_bisect(s_list, end_s_target);
    if (end_idx <= start_idx + 1) return false;

    // min_window_m 보장
    const double window_len = s_list[end_idx] - s_list[start_idx];
    if (window_len < patch_min_window_m_) {
      const double end_min_s = s_list[start_idx] + patch_min_window_m_;
      size_t end_idx_min = index_from_s_bisect(s_list, end_min_s);
      if (end_idx_min > end_idx) end_idx = end_idx_min;
      if (end_idx >= base.poses.size()) end_idx = base.poses.size() - 1;
      if (end_idx <= start_idx + 1) return false;
    }

    // shift 방향
    double shift_sign = (obs.d_obs >= 0.0) ? -1.0 : 1.0;
    if (patch_force_left_for_blocking_ && obs.blocking_candidate) {
      shift_sign = 1.0;
    }
    const double target_offset = shift_sign * std::max(0.01, patch_target_offset_m_);

    // patch_path_cache_ 준비. 새로 활성화되는 경우만 full copy (C++로 빠름).
    if (!patch_path_active_ ||
        patch_path_cache_.poses.size() != base.poses.size()) {
      patch_path_cache_ = base;
      prev_patched_range_ = std::nullopt;
    } else {
      // 기존 캐시 재사용: (A) 이전 자국 원복
      if (prev_patched_range_.has_value()) {
        auto [p_start, p_end] = *prev_patched_range_;
        p_end = std::min(p_end, base.poses.size() - 1);
        for (size_t i = p_start; i <= p_end; ++i) {
          patch_path_cache_.poses[i].pose.position = base.poses[i].pose.position;
          patch_path_cache_.poses[i].pose.orientation = base.poses[i].pose.orientation;
        }
      }
    }

    // (B) 이번 window만 shift (20~80 iterations)
    const double total_len = s_list[end_idx] - s_list[start_idx];
    const double entry_len = std::min(std::max(0.01, patch_entry_ramp_m_), 0.5 * total_len);
    const double return_len = std::min(std::max(0.01, patch_return_ramp_m_), 0.5 * total_len);

    for (size_t i = start_idx; i <= end_idx; ++i) {
      const double s_rel = s_list[i] - s_list[start_idx];
      double weight = 1.0;
      if (s_rel < entry_len) {
        weight = smootherstep01(s_rel / entry_len);
      } else if (s_rel > total_len - return_len) {
        weight = smootherstep01((total_len - s_rel) / return_len);
      }
      const double offset = target_offset * weight;
      const Vec2D n = path_normal_at_index(base, i);
      patch_path_cache_.poses[i].pose.position.x =
        base.poses[i].pose.position.x + n.x * offset;
      patch_path_cache_.poses[i].pose.position.y =
        base.poses[i].pose.position.y + n.y * offset;
      // orientation은 base 유지
    }

    prev_patched_range_ = std::make_pair(start_idx, end_idx);
    patch_end_s_ = s_list[end_idx];
    patch_base_path_uid_ = selected_path_uid_;
    return true;
  }

  bool is_locked_obstacle_patchable(const rclcpp::Time& now_t) const
  {
    if (!latest_locked_obstacle_) return false;
    if (latest_locked_obstacle_->track_id < 0) return false;
    rclcpp::Time ref = last_locked_obstacle_stamp_;
    // header stamp가 더 최신이면 그걸 사용
    const auto& hs = latest_locked_obstacle_->header.stamp;
    if (hs.sec > 0 || hs.nanosec > 0) {
      rclcpp::Time hs_t(hs);
      if (hs_t > ref) ref = hs_t;
    }
    if (ref.nanoseconds() <= 0) return false;
    const double age = (now_t - ref).seconds();
    if (patch_obstacle_timeout_sec_ > 0.0 && age > patch_obstacle_timeout_sec_) {
      return false;
    }
    return true;
  }

  void update_active_patch_state()
  {
    if (!patch_path_active_) return;
    const rclcpp::Time now_t = now();
    const double held_sec = (patch_applied_stamp_.nanoseconds() > 0)
      ? (now_t - patch_applied_stamp_).seconds() : 0.0;

    const bool min_hold_elapsed =
      (patch_min_hold_sec_ <= 0.0) || (held_sec >= patch_min_hold_sec_);
    const bool max_lifetime_elapsed =
      (patch_max_lifetime_sec_ > 0.0) && (held_sec >= patch_max_lifetime_sec_);

    if (max_lifetime_elapsed) {
      clear_active_patch("max_lifetime");
      return;
    }

    if (!latest_start_pose_ || selected_path_.poses.empty()) {
      maybe_clear_with_confirm("reference_missing", min_hold_elapsed, now_t);
      return;
    }

    size_t ego_idx = 0;
    if (!nearest_path_index_from_pose(selected_path_, latest_start_pose_.value(), 0, ego_idx)) {
      maybe_clear_with_confirm("pose_projection_failed", min_hold_elapsed, now_t);
      return;
    }

    // ego_s는 선형으로 쉽게 구할 수 있지만 s_list 빌드는 매 tick 부담 —
    // 간단히 점들 누적 거리로 필요한 만큼만 계산
    double ego_s = 0.0;
    for (size_t i = 1; i <= ego_idx && i < selected_path_.poses.size(); ++i) {
      const auto& a = selected_path_.poses[i - 1].pose.position;
      const auto& b = selected_path_.poses[i].pose.position;
      ego_s += std::hypot(b.x - a.x, b.y - a.y);
    }

    const bool lock_valid_now = is_locked_obstacle_patchable(now_t);
    if (lock_valid_now) {
      patch_last_lock_valid_stamp_ = now_t;
    }

    const bool base_path_changed = (patch_base_path_uid_ != selected_path_uid_);
    const bool patch_completed =
      ego_s > (patch_end_s_ + std::max(0.0, patch_completion_margin_m_));

    bool lock_loss_elapsed = false;
    if (!lock_valid_now) {
      const rclcpp::Time ref = (patch_last_lock_valid_stamp_.nanoseconds() > 0)
        ? patch_last_lock_valid_stamp_ : patch_applied_stamp_;
      if (ref.nanoseconds() <= 0) {
        lock_loss_elapsed = true;
      } else {
        const double loss_sec = (now_t - ref).seconds();
        lock_loss_elapsed = loss_sec >= patch_lock_loss_hold_sec_;
      }
    }

    std::string reason;
    if (base_path_changed) reason = "base_path_changed";
    else if (patch_completed) reason = "patch_completed";
    else if (lock_loss_elapsed) reason = "lock_lost";

    // 진단: lifecycle tick마다 상태 요약 (1초 throttled)
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "[회피] 경과=%.1fs 위치=%.2f/%.2f 상태=%s",
      held_sec, ego_s, patch_end_s_,
      reason.empty() ? "유지중" : reason.c_str());

    if (!reason.empty()) {
      maybe_clear_with_confirm(reason, min_hold_elapsed, now_t);
    } else {
      patch_clear_pending_ = false;
      patch_clear_reason_.clear();
    }
  }

  void maybe_clear_with_confirm(const std::string& reason,
                                bool min_hold_elapsed,
                                const rclcpp::Time& now_t)
  {
    if (!min_hold_elapsed) {
      patch_clear_pending_ = false;
      patch_clear_reason_.clear();
      return;
    }
    if (patch_clear_confirm_sec_ <= 0.0) {
      clear_active_patch(reason);
      return;
    }
    if (!patch_clear_pending_ || patch_clear_reason_ != reason) {
      patch_clear_pending_ = true;
      patch_clear_candidate_stamp_ = now_t;
      patch_clear_reason_ = reason;
      return;
    }
    const double elapsed = (now_t - patch_clear_candidate_stamp_).seconds();
    if (elapsed >= patch_clear_confirm_sec_) {
      clear_active_patch(reason);
    }
  }

  void clear_active_patch(const std::string& reason)
  {
    if (!patch_path_active_) {
      patch_clear_pending_ = false;
      patch_clear_reason_.clear();
      return;
    }
    const double held = (patch_applied_stamp_.nanoseconds() > 0)
      ? (now() - patch_applied_stamp_).seconds() : 0.0;
    RCLCPP_INFO(get_logger(),
      "patch cleared (in-process): %s (held=%.2fs)", reason.c_str(), held);
    patch_path_active_ = false;
    patch_path_cache_.poses.clear();
    patch_track_id_ = -1;
    prev_patched_range_ = std::nullopt;
    patch_clear_pending_ = false;
    patch_clear_reason_.clear();
    publish_control_path_now();
  }

  void on_parking_mode_enter(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (!msg || !msg->data) return;
    if (planning_mode_ == PlanningMode::Parking) return;

    pre_parking_mode_ = planning_mode_;
    pre_parking_global_resume_min_index_ = global_resume_min_index_;
    pre_parking_selected_path_ = selected_path_;
    pre_parking_selected_edge_ids_ = selected_edge_ids_;
    pre_parking_selected_node_ids_ = selected_node_ids_;
    pre_parking_selected_resume_min_index_ = 0;
    if (latest_start_pose_.has_value() && selected_path_.poses.size() >= 2) {
      size_t entry_idx = 0;
      if (nearest_path_index_from_pose(selected_path_, latest_start_pose_.value(), 0, entry_idx)) {
        pre_parking_selected_resume_min_index_ = entry_idx;
      }
    }
    set_runtime_planning_mode(PlanningMode::Parking);
    const std::string& parking_path = path_file_for_mode(PlanningMode::Parking);
    if (!load_default_path_safe(parking_path)) {
      RCLCPP_WARN(get_logger(),
                  "parking_mode_enter: failed to load parking/default path (%s). keep current path.",
                  parking_path.c_str());
      set_active_path_global_trimmed_from_pose();
    } else {
      global_resume_min_index_ = 0;
      set_active_path_global_trimmed_from_pose();
      RCLCPP_INFO(get_logger(), "parking_mode_enter: switched path file to %s", parking_path.c_str());
    }
    RCLCPP_INFO(get_logger(),
                "parking_mode_enter=true -> runtime planning_mode switched to parking");
  }

  void on_parking_mode_exit(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (!msg || !msg->data) return;
    if (planning_mode_ != PlanningMode::Parking && !pre_parking_mode_.has_value()) {
      return;
    }

    const PlanningMode restore_mode =
      pre_parking_mode_.has_value() ? pre_parking_mode_.value() : PlanningMode::Default;
    if (restore_mode == PlanningMode::ClickNode) {
      if (!load_graphml_safe(graphml_path_)) {
        RCLCPP_WARN(get_logger(),
                    "parking_mode_exit: failed to load graph for click_node restore (%s).",
                    graphml_path_.c_str());
      } else {
        if (!replan_from_current_pose(true)) {
          RCLCPP_WARN(get_logger(),
                      "parking_mode_exit: click_node restore replan failed. using last cached graph path.");
        }
      }
      set_active_path_from_global();
      global_resume_min_index_ = 0;
    } else {
      const std::string& restore_path = path_file_for_mode(restore_mode);
      const bool restore_loaded = load_default_path_safe(restore_path);
      if (!restore_loaded) {
        RCLCPP_WARN(get_logger(),
                    "parking_mode_exit: failed to load restore path (%s). keep current path.",
                    restore_path.c_str());
      }

      if (pre_parking_selected_path_.has_value() &&
          pre_parking_selected_path_->poses.size() >= 2) {
        size_t resume_idx = 0;
        if (set_selected_path_trimmed_from_pose(
              pre_parking_selected_path_.value(),
              pre_parking_selected_edge_ids_,
              pre_parking_selected_node_ids_,
              pre_parking_selected_resume_min_index_,
              resume_idx)) {
          default_connector_active_ = false;
          default_connector_activation_stamp_valid_ = false;
          default_connector_fresh_pose_updates_ = 0;
          connector_offset_idx_ = 0;
          RCLCPP_INFO(
            get_logger(),
            "parking_mode_exit: resumed pre-parking active path from index=%zu/%zu",
            resume_idx,
            pre_parking_selected_path_->poses.size());
        } else if (restore_loaded) {
          global_resume_min_index_ = pre_parking_global_resume_min_index_.value_or(0);
          set_active_path_global_trimmed_from_pose();
        }
      } else if (restore_loaded) {
        global_resume_min_index_ = pre_parking_global_resume_min_index_.value_or(0);
        set_active_path_global_trimmed_from_pose();
      }
      if (restore_loaded) {
        RCLCPP_INFO(get_logger(), "parking_mode_exit: restored path file %s", restore_path.c_str());
      }
    }

    set_runtime_planning_mode(restore_mode);
    pre_parking_mode_.reset();
    pre_parking_global_resume_min_index_.reset();
    pre_parking_selected_path_.reset();
    pre_parking_selected_edge_ids_.clear();
    pre_parking_selected_node_ids_.clear();
    pre_parking_selected_resume_min_index_ = 0;
    publish_control_path_now();
    RCLCPP_INFO(get_logger(),
                "parking_mode_exit=true -> runtime planning_mode restored to %s",
                planning_mode_str_.c_str());
  }

  // "151 163 165 176 ..." (whitespace/comma 구분, pair 단위) → vector<pair<int,int>>
  static std::vector<std::pair<int, int>> parse_node_ranges(const std::string& s)
  {
    std::vector<std::pair<int, int>> ranges;
    std::vector<int> tokens;
    std::string buf;
    buf.reserve(s.size());
    for (char c : s) {
      if (c == ',' || c == '\n' || c == '\t' || c == '\r') buf.push_back(' ');
      else buf.push_back(c);
    }
    std::istringstream iss(buf);
    int v;
    while (iss >> v) tokens.push_back(v);
    if (tokens.size() % 2 != 0) {
      tokens.pop_back();  // trailing odd token discarded
    }
    for (size_t i = 0; i + 1 < tokens.size(); i += 2) {
      int a = tokens[i], b = tokens[i + 1];
      if (a > b) std::swap(a, b);
      ranges.emplace_back(a, b);
    }
    return ranges;
  }

  // "40 41 42 ..." (whitespace/comma 구분) → unordered_set<int>
  static std::unordered_set<int> parse_node_ids(const std::string& s)
  {
    std::unordered_set<int> ids;
    std::string buf;
    buf.reserve(s.size());
    for (char c : s) {
      if (c == ',' || c == '\n' || c == '\t' || c == '\r') buf.push_back(' ');
      else buf.push_back(c);
    }
    std::istringstream iss(buf);
    int v;
    while (iss >> v) ids.insert(v);
    return ids;
  }

  // zone box 파서. 4 의 배수로 묶인 double 그룹 = box 1 개.
  // 브래킷 / 콤마 / 세미콜론 / 공백 모두 separator. 4 의 배수 미만 trailing 값은 무시.
  static std::vector<std::array<double, 4>> parse_zone_boxes(const std::string& s)
  {
    std::vector<std::array<double, 4>> boxes;
    std::string buf;
    buf.reserve(s.size());
    for (char c : s) {
      if (c == ',' || c == '\n' || c == '\t' || c == '\r' ||
          c == '[' || c == ']' || c == '(' || c == ')' || c == ';') {
        buf.push_back(' ');
      } else {
        buf.push_back(c);
      }
    }
    std::istringstream iss(buf);
    std::vector<double> tokens;
    double v;
    while (iss >> v) tokens.push_back(v);
    const size_t n = tokens.size() - (tokens.size() % 4);
    for (size_t i = 0; i + 3 < n; i += 4) {
      boxes.push_back({tokens[i], tokens[i + 1], tokens[i + 2], tokens[i + 3]});
    }
    return boxes;
  }

  void on_start_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!msg) return;
    latest_start_pose_ = *msg;
    has_external_start_pose_ = true;
    if (planning_mode_ == PlanningMode::Default &&
        default_connector_active_ &&
        default_connector_activation_stamp_valid_) {
      const rclcpp::Time pose_stamp(msg->header.stamp);
      if (pose_stamp > default_connector_activation_stamp_) {
        ++default_connector_fresh_pose_updates_;
      }
    }
    if (planning_mode_ == PlanningMode::Default) {
      if (!default_connector_resolved_) {
        prepare_default_mode_entry_resolution();
      }
      maybe_finish_default_entry_connector();
    }

    // Zone 계산 + 발행 (edge_tracker 흡수). on_timer 가 cached_path_ 변경 시
    // path_progress_tracker_.set_path 를 호출해 둠.
    if (!path_progress_tracker_.empty()) {
      const auto res = path_progress_tracker_.on_pose(
        msg->pose.position.x, msg->pose.position.y);
      in_lane_change_zone_ = res.in_lane_change_zone;
      in_highway_zone_ = res.in_highway_zone;
      in_tunnel_zone_ = res.in_tunnel_zone;
      in_fog_zone_ = res.in_fog_zone;
      in_ramp_zone_ = res.in_ramp_zone;
      in_crosswalk_zone_ = res.in_crosswalk_zone;
      in_parking_zone_ = res.in_parking_zone;

      seame_msgs::msg::ZoneStates zs;
      zs.header.stamp = msg->header.stamp;
      zs.header.frame_id = "map";
      zs.in_lane_change_zone = res.in_lane_change_zone;
      zs.in_highway_zone     = res.in_highway_zone;
      zs.in_tunnel_zone      = res.in_tunnel_zone;
      zs.in_fog_zone         = res.in_fog_zone;
      zs.in_ramp_zone        = res.in_ramp_zone;
      zs.in_crosswalk_zone   = res.in_crosswalk_zone;
      zs.in_parking_zone     = res.in_parking_zone;
      zs.in_highway_enter_gate_zone = res.in_highway_enter_gate_zone;
      zone_states_pub_->publish(zs);
    }
  }

  void on_gps_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (!msg) return;

    geometry_msgs::msg::PoseStamped gps_pose = make_pose_xy(
      msg->pose.pose.position.x,
      msg->pose.pose.position.y);
    gps_pose.header = msg->header;
    gps_pose.pose.orientation.x = 0.0;
    gps_pose.pose.orientation.y = 0.0;
    gps_pose.pose.orientation.z = 0.0;
    gps_pose.pose.orientation.w = 1.0;
    latest_gps_start_pose_ = gps_pose;
    update_gps_start_node_resolution(gps_pose);

    if (planning_mode_ == PlanningMode::Default) {
      // Keep re-evaluating startup entry from the latest GPS fix until the
      // localizer has published its first external start pose. This avoids
      // locking into a wrong "already near path start" decision from an early
      // stale GPS sample.
      if (!has_external_start_pose_ && !gps_start_node_resolved_) {
        default_connector_resolved_ = false;
      }
      if (!default_connector_resolved_) {
        prepare_default_mode_entry_resolution();
      }
    }
  }

  void on_goal_msg(const std_msgs::msg::String::SharedPtr msg)
  {
    if (!msg) return;
    const bool allow_goal_update =
      (planning_mode_ == PlanningMode::ClickNode || planning_mode_ == PlanningMode::Parking);
    if (!allow_goal_update) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000 /*ms*/,
                           "Ignoring goal update (planning_mode is not click_node/parking).");
      return;
    }
    if (planning_mode_ == PlanningMode::Parking && nodes_.empty()) {
      const bool graph_ok = load_graphml_safe(graphml_path_);
      if (!graph_ok) {
        RCLCPP_WARN(get_logger(),
                    "Ignoring parking goal update: graph is unavailable (%s)",
                    graphml_path_.c_str());
        return;
      }
      set_active_path_global_trimmed_from_pose();
    }
    const std::string raw_goal = trim_copy(msg->data);
    RCLCPP_INFO(get_logger(), "Goal message received: '%s'", raw_goal.c_str());
    if (raw_goal.empty()) return;

    std::string goal = raw_goal;
    if (!nodes_.count(goal)) {
      // Accept payloads like "47", "'47'", "\"47\"", "node:47", etc.
      std::string digits;
      bool collecting = false;
      for (char c : raw_goal) {
        if (std::isdigit(static_cast<unsigned char>(c))) {
          digits.push_back(c);
          collecting = true;
        } else if (collecting) {
          break;
        }
      }
      if (!digits.empty() && nodes_.count(digits)) {
        goal = digits;
      }
    }

    if (!nodes_.count(goal)) {
      RCLCPP_WARN(get_logger(),
                  "Ignoring goal update: unknown node id payload='%s'",
                  raw_goal.c_str());
      return;
    }

    goal_node_id_ = goal;
    const bool ok = replan_from_current_pose(true);
    if (!ok) {
      // Fallback: if current pose is not ready yet, keep last planned start.
      if (!nodes_.count(start_node_id_)) {
        start_node_id_ = DEFAULT_START_NODE_ID;
      }
      if (!build_path_cached_safe(start_node_id_, goal_node_id_)) {
        RCLCPP_WARN(get_logger(),
                    "Goal received but path build failed (fallback): start=%s goal=%s",
                    start_node_id_.c_str(), goal_node_id_.c_str());
      } else {
        last_planned_start_ = start_node_id_;
        last_planned_goal_ = goal_node_id_;
      }
    } else {
      RCLCPP_INFO(get_logger(), "Goal updated: %s", goal_node_id_.c_str());
    }
  }

  void publish_start_goal_info()
  {
    if (start_goal_pub_) {
      std_msgs::msg::String msg;
      msg.data = "start=" + start_node_id_ + " goal=" + goal_node_id_;
      start_goal_pub_->publish(msg);
    }

    if (!start_goal_marker_pub_) {
      return;
    }

    auto it_s = nodes_.find(start_node_id_);
    auto it_g = nodes_.find(goal_node_id_);
    if (it_s == nodes_.end() || it_g == nodes_.end()) {
      return;
    }

    visualization_msgs::msg::MarkerArray arr;
    const rclcpp::Time stamp = now();

    auto make_marker = [&](int id, const NodeXY& p, float r, float g, float b) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = stamp;
      m.ns = "global_planning_start_goal";
      m.id = id;
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = p.x;
      m.pose.position.y = p.y;
      m.pose.position.z = 0.0;
      m.pose.orientation.w = 1.0;
      m.scale.x = 0.20;
      m.scale.y = 0.20;
      m.scale.z = 0.20;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = 0.9f;
      return m;
    };

    arr.markers.push_back(make_marker(0, it_s->second, 0.0f, 1.0f, 0.0f));
    arr.markers.push_back(make_marker(1, it_g->second, 1.0f, 0.0f, 0.0f));
    start_goal_marker_pub_->publish(arr);
  }

  // ---------------------------
  // timers
  // ---------------------------
  void on_retry_timer()
  {
    if (graph_loaded_) return;

    // 계속 재시도 (죽지 않게)
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000 /*ms*/,
                         "Graph not loaded yet. Retrying load...");

    const std::string retry_path = path_file_for_mode(planning_mode_);
    const bool ok = (planning_mode_ == PlanningMode::ClickNode)
      ? load_graphml_safe(graphml_path_)
      : load_default_path_safe(retry_path);
    if (!ok) {
      // 실패해도 그냥 살아있기
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000 /*ms*/,
                            "Failed to load path (will retry): %s",
                            (planning_mode_ == PlanningMode::ClickNode)
                              ? graphml_path_.c_str()
                              : default_path_file_.c_str());
      return;
    }
    prepare_default_mode_entry_resolution();
  }

  void on_replan_timer()
  {
    if (replan_rate_hz_ <= 0.0) {
      return;
    }
    if (planning_mode_ != PlanningMode::ClickNode) {
      return;
    }
    replan_from_current_pose(false);
  }

  void on_track_node_ids_republish_timer()
  {
    if (last_track_node_ids_msg_.data.empty()) {
      return;
    }
    track_node_ids_pub_->publish(last_track_node_ids_msg_);
  }

  void on_timer()
  {
    if (!graph_loaded_) {
      // 아직 로드 안 됐으면 publish 안 함
      return;
    }

    if (planning_mode_ == PlanningMode::Default) {
      if (!default_connector_resolved_) {
        prepare_default_mode_entry_resolution();
      }
      if (!default_connector_resolved_) {
        return;
      }
      maybe_finish_default_entry_connector();
    }

    if (selected_path_.poses.empty()) {
      set_active_path_from_global();
    }

    // selected_path_ uid 갱신 (교체 감지용 — patch lifecycle에서 사용)
    const uint64_t new_uid = compute_path_uid(selected_path_);
    if (new_uid != selected_path_uid_) {
      selected_path_uid_ = new_uid;
    }

    // Patch lifecycle (hold/clear timer) — in-process patch 전환 후 추가
    update_active_patch_state();

    const rclcpp::Time t = now();

    // ─── 1) /global_path 발행 — cached_path_ 직접 발행 (CSV 원본, 불변) ───
    //     selected_path_ 는 connector/trim/local 변경에 노출되므로 여기선 쓰지 않음.
    //     obstacle_path_patcher 등 perception 측이 안정된 s-d 좌표계를 갖도록 cached_path_
    //     을 직접 발행한다. 자세한 논거는 0421_research/global_path_truncation_root_cause.md.
    if (!cached_path_.poses.empty()) {
      cached_path_.header.stamp = t;
      cached_path_.header.frame_id = FRAME_ID;
      for (auto& ps : cached_path_.poses) {
        ps.header.stamp = t;
      }
      path_pub_->publish(cached_path_);

      if (track_node_ids_dirty_ &&
          !cached_node_ids_.empty() &&
          cached_node_ids_.size() == cached_path_.poses.size()) {
        std_msgs::msg::Int32MultiArray node_ids_msg;
        node_ids_msg.data.assign(cached_node_ids_.begin(), cached_node_ids_.end());
        last_track_node_ids_msg_ = node_ids_msg;
        track_node_ids_pub_->publish(node_ids_msg);
        track_node_ids_dirty_ = false;
      }
    }

    // ─── 2) /control_path 발행 — publish_control_path_now() 헬퍼로 통합 ───
    //     동일 헬퍼가 on_patch_path 콜백에서도 즉시 호출되어, patch 상태 전이 시
    //     on_timer 2Hz 주기 대기 없이 바로 반영된다. 타이머 호출은 주기적
    //     stamp refresh + late subscriber 대응용 안전망.
    publish_control_path_now();

    // ─── 3) PathProgressTracker 갱신 — selected_path_ 우선, cached fallback ───
    //     selected_path_ 가 connector + cached 합쳐진 경우, selected_node_ids_ 도
    //     동기화되어 있으면 selected 사용 → connector 위에서 ego 의 실제 위치
    //     기준으로 zone 판정. 그렇지 않으면 cached 로 fallback.
    const bool selected_usable =
      (!selected_path_.poses.empty() &&
       !selected_node_ids_.empty() &&
       selected_node_ids_.size() == selected_path_.poses.size());
    const bool cached_usable =
      (!cached_path_.poses.empty() &&
       !cached_node_ids_.empty() &&
       cached_node_ids_.size() == cached_path_.poses.size());

    const nav_msgs::msg::Path* src_path = nullptr;
    const std::vector<int>* src_node_ids = nullptr;
    if (selected_usable) {
      src_path = &selected_path_;
      src_node_ids = &selected_node_ids_;
    } else if (cached_usable) {
      src_path = &cached_path_;
      src_node_ids = &cached_node_ids_;
    }

    if (src_path != nullptr) {
      const uint64_t src_uid = compute_path_uid(*src_path);
      if (src_uid != path_progress_tracker_uid_) {
        path_progress_tracker_uid_ = src_uid;
        std::vector<geometry_msgs::msg::Point> pts;
        pts.reserve(src_path->poses.size());
        for (const auto& ps : src_path->poses) {
          pts.push_back(ps.pose.position);
        }
        path_progress_tracker_.set_path(pts, *src_node_ids);
      }
    }
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!msg) return;
    latest_odom_ = *msg;

    if (!graph_loaded_) return;
    init_map_tf_if_needed(*msg);
    if (!map_tf_initialized_) return;

    const double odom_x = msg->pose.pose.position.x;
    const double odom_y = msg->pose.pose.position.y;
    const double odom_yaw = yaw_from_quat(msg->pose.pose.orientation);

    const double map_x = map_tf_c_ * odom_x - map_tf_s_ * odom_y + map_tf_x_;
    const double map_y = map_tf_s_ * odom_x + map_tf_c_ * odom_y + map_tf_y_;
    const double map_yaw = normalize_angle(odom_yaw + map_tf_yaw_);

    geometry_msgs::msg::PoseStamped out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = map_frame_;
    out.pose.position.x = map_x;
    out.pose.position.y = map_y;
    out.pose.position.z = msg->pose.pose.position.z;
    out.pose.orientation.x = 0.0;
    out.pose.orientation.y = 0.0;
    out.pose.orientation.z = std::sin(map_yaw * 0.5);
    out.pose.orientation.w = std::cos(map_yaw * 0.5);

    // Fallback source for click-node replanning if external start pose is absent.
    if (!has_external_start_pose_) {
      latest_start_pose_ = out;
    }
  }

private:
  // graph
  std::unordered_map<std::string, NodeXY> nodes_;
  std::unordered_map<std::string, std::vector<Edge>> adj_;
  std::unordered_map<EdgeKey, int, EdgeKeyHash> edge_id_map_;

  // state
  bool graph_loaded_{false};
  nav_msgs::msg::Path cached_path_;
  std::vector<int> cached_edge_ids_;
  std::vector<int> cached_node_ids_;
  nav_msgs::msg::Path selected_path_;
  std::vector<int> selected_edge_ids_;
  std::vector<int> selected_node_ids_;
  size_t global_resume_min_index_{0};
  std::optional<size_t> pre_parking_global_resume_min_index_;
  std::optional<nav_msgs::msg::Path> pre_parking_selected_path_;
  std::vector<int> pre_parking_selected_edge_ids_;
  std::vector<int> pre_parking_selected_node_ids_;
  size_t pre_parking_selected_resume_min_index_{0};

  // selected_path_ 안에서 cached_path_ 가 시작되는 인덱스 (connector merge 후 갱신).
  // connector 절단 시 selected_path_ 를 통째 교체하는 대신 size 를 유지하기 위해
  // 이 offset 으로 patch nearest search 의 lower bound 를 잡는다. closed loop 트랙
  // (path_start ≈ path_end) 에서 nearest 가 connector 영역으로 점프하는 것을 차단.
  size_t connector_offset_idx_{0};

  // patch path state — in-process patch 생성 (obstacle_path_patcher.py에서 이전됨).
  // locked_obstacle_state를 직접 구독해 selected_path_ 위에 window shift 적용.
  // 상세 근거: 0421_research/global_planning_inline_patch_plan.md
  nav_msgs::msg::Path patch_path_cache_;
  bool patch_path_active_{false};

  // patch 파라미터 (기존 obstacle_path_patcher.yaml 이식)
  double patch_target_offset_m_{0.34};
  double patch_entry_ramp_m_{0.20};
  double patch_return_ramp_m_{0.20};
  double patch_front_clear_m_{0.35};
  double patch_highway_front_clear_m_{0.35};
  double patch_rear_clear_m_{0.25};
  double patch_ego_length_m_{0.37};
  double patch_default_obs_len_m_{0.40};
  double patch_min_obs_ahead_m_{0.12};
  double patch_max_obs_ahead_m_{4.50};
  double patch_min_window_m_{0.80};
  double patch_backtrack_allow_m_{0.20};
  double patch_extra_leadin_m_{0.50};
  double patch_obstacle_timeout_sec_{0.60};
  double patch_min_hold_sec_{8.0};
  double patch_max_lifetime_sec_{12.0};
  double patch_lock_loss_hold_sec_{1.0};
  double patch_clear_confirm_sec_{0.8};
  double patch_completion_margin_m_{0.20};
  bool patch_force_left_for_blocking_{true};
  bool patch_stop_outside_zone_enabled_{true};

  // patch 런타임 상태
  int patch_track_id_{-1};
  double patch_end_s_{0.0};
  uint64_t patch_base_path_uid_{0};
  rclcpp::Time patch_applied_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time patch_last_lock_valid_stamp_{0, 0, RCL_ROS_TIME};
  bool patch_clear_pending_{false};
  rclcpp::Time patch_clear_candidate_stamp_{0, 0, RCL_ROS_TIME};
  std::string patch_clear_reason_;
  std::optional<std::pair<size_t, size_t>> prev_patched_range_;

  // locked_obstacle + zone (in-process patch용). zone 은 path_progress_tracker_
  // 가 매 pose 마다 갱신.
  seame_msgs::msg::ObstacleState::SharedPtr latest_locked_obstacle_;
  rclcpp::Time last_locked_obstacle_stamp_{0, 0, RCL_ROS_TIME};
  bool in_lane_change_zone_{false};
  bool in_highway_zone_{false};
  bool in_tunnel_zone_{false};
  bool in_fog_zone_{false};
  bool in_ramp_zone_{false};
  bool in_crosswalk_zone_{false};
  bool in_parking_zone_{false};

  // PathProgressTracker (edge_tracker 흡수)
  PathProgressTracker path_progress_tracker_;
  uint64_t path_progress_tracker_uid_{0};

  // selected_path_ uid (교체 감지)
  uint64_t selected_path_uid_{0};

  std::optional<PlanningMode> pre_parking_mode_;
  bool map_tf_initialized_{false};
  double map_tf_x_{0.0};
  double map_tf_y_{0.0};
  double map_tf_yaw_{0.0};
  double map_tf_c_{1.0};
  double map_tf_s_{0.0};
  bool path_start_valid_{false};
  bool path_start_yaw_valid_{false};
  NodeXY path_start_{0.0, 0.0};
  double path_start_yaw_{0.0};
  std::optional<nav_msgs::msg::Odometry> latest_odom_;
  bool publish_map_odom_tf_{true};
  bool map_odom_use_path_yaw_{true};
  double map_odom_x_offset_{0.0};
  double map_odom_y_offset_{0.0};
  double map_odom_yaw_offset_{0.0};
  std::string map_frame_{"map"};
  std::string odom_frame_{"odom"};
  std::string odom_topic_{"/odometry/filtered"};
  bool use_gps_{false};
  std::string gps_topic_{"/gps"};
  bool manual_start_enabled_{false};
  double manual_start_x_{0.0};
  double manual_start_y_{0.0};
  std::string manual_start_node_id_;
  double default_start_match_dist_m_{0.30};
  double default_start_direct_dist_m_{0.05};
  double default_connector_merge_dist_m_{0.35};
  double default_connector_trim_search_dist_m_{2.00};
  double gps_start_stabilize_s_{2.00};
  int gps_start_min_samples_{3};
  double gps_start_stable_radius_m_{0.18};
  double gps_start_node_max_dist_m_{0.60};
  double gps_start_sample_retention_margin_s_{1.00};
  bool default_connector_resolved_{false};
  bool default_connector_active_{false};
  rclcpp::Time default_connector_activation_stamp_{0, 0, RCL_ROS_TIME};
  bool default_connector_activation_stamp_valid_{false};
  int default_connector_fresh_pose_updates_{0};
  double default_connector_min_active_s_{0.30};
  int default_connector_min_fresh_pose_updates_{2};
  std::string default_path_start_node_id_;
  bool publish_start_goal_markers_{true};
  std::string start_pose_topic_{"/global_pose"};
  std::string goal_topic_{"/global_planning/goal_node_id"};
  std::string parking_mode_enter_topic_{"/parking/mode_enter"};
  std::string parking_mode_exit_topic_{"/parking/mode_exit"};
  double replan_rate_hz_{0.0};
  bool path_file_apply_smoothing_{false};
  int smoothing_iterations_{1};
  std::string smoothing_method_{"cubic"};
  double spline_sample_ds_{0.03};
  double spline_alpha_{0.5};
  double max_turn_deg_{120.0};
  bool forbid_backtrack_{true};
  double turn_penalty_{0.0};
  std::string start_node_id_{DEFAULT_START_NODE_ID};
  std::string goal_node_id_{DEFAULT_GOAL_NODE_ID};
  std::string planning_mode_str_{"default"};
  PlanningMode planning_mode_{PlanningMode::Default};
  std::string default_path_file_{};
  std::string parking_path_file_{};
  std::string default_path_frame_{FRAME_ID};
  std::string graphml_path_{};
  std::string config_file_{"src/Params/config.yaml"};
  bool map_odom_published_{false};
  std::string last_planned_start_;
  std::string last_planned_goal_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_start_pose_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_gps_start_pose_;
  std::optional<geometry_msgs::msg::PoseStamped> gps_resolved_start_pose_;
  std::deque<GpsStartSample> gps_start_samples_;
  bool gps_start_node_resolved_{false};
  std::string gps_start_node_id_;
  bool has_external_start_pose_{false};

  // ros
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;               // /global_path
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr control_path_pub_;       // /control_path
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr track_node_ids_pub_;  // track_path_node_ids
  std_msgs::msg::Int32MultiArray last_track_node_ids_msg_;
  bool track_node_ids_dirty_{false};
  rclcpp::Publisher<seame_msgs::msg::ZoneStates>::SharedPtr zone_states_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr start_goal_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr start_goal_marker_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr start_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr gps_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_mode_enter_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_mode_exit_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  // /planning/patch_path 구독은 제거됨. global_planning이 locked_obstacle을 직접 구독해
  // in-process로 patch를 생성하므로 외부 patcher 노드가 더 이상 필요 없음.
  rclcpp::Subscription<seame_msgs::msg::ObstacleState>::SharedPtr locked_obstacle_sub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
  rclcpp::TimerBase::SharedPtr replan_timer_;
  rclcpp::TimerBase::SharedPtr track_node_ids_republish_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalPlanningNode>());
  rclcpp::shutdown();
  return 0;
}
