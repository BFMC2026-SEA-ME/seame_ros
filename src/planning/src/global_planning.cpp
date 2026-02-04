#include "planning/global_planning.hpp"

#include <tinyxml2.h>

#include <cmath>
#include <queue>
#include <limits>
#include <algorithm>

namespace control
{

// ================= CONFIG: 여기만 수정하면 됨 =================
static const char* GRAPHML_PATH = "/home/team1/cmh/seame_ros/src/map/lab/lab_track_v1.graphml";
static const char* FRAME_ID     = "map";
static const char* START_ID     = "1";
static const char* GOAL_ID      = "167";
static constexpr double RESAMPLE_DS      = 0.10; // m, 0이면 끔
static constexpr double PUBLISH_RATE_HZ  = 2.0;
static constexpr bool   LATCHED_LIKE     = true;
static const char* TOPIC_NAME  = "/global_path";
// ============================================================

GlobalPlanningNode::GlobalPlanningNode()
: rclcpp::Node("global_planning")
{
  // set config
  graphml_path_   = GRAPHML_PATH;
  frame_id_       = FRAME_ID;
  start_node_id_  = START_ID;
  goal_node_id_   = GOAL_ID;
  resample_ds_    = RESAMPLE_DS;
  publish_rate_hz_= PUBLISH_RATE_HZ;
  latched_like_   = LATCHED_LIKE;
  topic_name_     = TOPIC_NAME;

  // publisher
  pub_ = create_publisher<nav_msgs::msg::Path>(topic_name_, 10);

  // load graph
  if (!load_graphml(graphml_path_)) {
    RCLCPP_FATAL(get_logger(), "Failed to load graphml: %s", graphml_path_.c_str());
    throw std::runtime_error("GraphML load failed");
  }

  if (nodes_.find(start_node_id_) == nodes_.end()) {
    throw std::runtime_error("START_NODE_ID not in graph: " + start_node_id_);
  }
  if (nodes_.find(goal_node_id_) == nodes_.end()) {
    throw std::runtime_error("GOAL_NODE_ID not in graph: " + goal_node_id_);
  }

  RCLCPP_INFO(get_logger(),
    "Loaded graphml: %s | nodes=%zu",
    graphml_path_.c_str(), nodes_.size());

  RCLCPP_INFO(get_logger(),
    "Config: start=%s goal=%s frame=%s ds=%.3f topic=%s",
    start_node_id_.c_str(), goal_node_id_.c_str(),
    frame_id_.c_str(), resample_ds_, topic_name_.c_str());

  // timer
  const double period = 1.0 / std::max(0.1, publish_rate_hz_);
  timer_ = create_wall_timer(std::chrono::duration<double>(period),
                            std::bind(&GlobalPlanningNode::on_timer, this));
}

double GlobalPlanningNode::dist(double ax, double ay, double bx, double by)
{
  const double dx = ax - bx;
  const double dy = ay - by;
  return std::hypot(dx, dy);
}

bool GlobalPlanningNode::load_graphml(const std::string & path)
{
  using namespace tinyxml2;

  XMLDocument doc;
  if (doc.LoadFile(path.c_str()) != XML_SUCCESS) {
    return false;
  }

  // key_id -> attr.name (ex: d0->x, d1->y, ...)
  std::unordered_map<std::string, std::string> key_attr;

  XMLElement* root = doc.RootElement(); // graphml
  if (!root) return false;

  // Parse <key ...>
  for (XMLElement* key = root->FirstChildElement("key"); key; key = key->NextSiblingElement("key")) {
    const char* id = key->Attribute("id");
    const char* attr_name = key->Attribute("attr.name");
    if (id && attr_name) key_attr[id] = attr_name;
  }

  // Find <graph>
  XMLElement* graph = root->FirstChildElement("graph");
  if (!graph) {
    // some files have namespaces; try to find any element named "graph"
    for (XMLElement* e = root->FirstChildElement(); e; e = e->NextSiblingElement()) {
      if (std::string(e->Name()) == "graph") { graph = e; break; }
    }
  }
  if (!graph) return false;

  // -------- Parse nodes --------
  for (XMLElement* node = graph->FirstChildElement("node"); node; node = node->NextSiblingElement("node")) {
    const char* nid = node->Attribute("id");
    if (!nid) continue;

    double x = std::numeric_limits<double>::quiet_NaN();
    double y = std::numeric_limits<double>::quiet_NaN();

    for (XMLElement* data = node->FirstChildElement("data"); data; data = data->NextSiblingElement("data")) {
      const char* key = data->Attribute("key");
      const char* txt = data->GetText();
      if (!key || !txt) continue;

      std::string k = key;
      std::string name = (key_attr.count(k) ? key_attr[k] : k); // if no mapping, use key itself

      if (name == "x") x = std::stod(txt);
      if (name == "y") y = std::stod(txt);
    }

    if (!std::isfinite(x) || !std::isfinite(y)) {
      // Some graphml store x/y as attributes directly (rare)
      const char* ax = node->Attribute("x");
      const char* ay = node->Attribute("y");
      if (ax && ay) {
        x = std::stod(ax);
        y = std::stod(ay);
      }
    }

    if (!std::isfinite(x) || !std::isfinite(y)) {
      RCLCPP_ERROR(get_logger(), "Node %s missing x/y", nid);
      return false;
    }

    nodes_[nid] = NodeXY{x, y};
    adj_[nid]; // ensure key exists
  }

  // -------- Parse edges --------
  for (XMLElement* edge = graph->FirstChildElement("edge"); edge; edge = edge->NextSiblingElement("edge")) {
    const char* src = edge->Attribute("source");
    const char* dst = edge->Attribute("target");
    if (!src || !dst) continue;

    double length = std::numeric_limits<double>::quiet_NaN();

    for (XMLElement* data = edge->FirstChildElement("data"); data; data = data->NextSiblingElement("data")) {
      const char* key = data->Attribute("key");
      const char* txt = data->GetText();
      if (!key || !txt) continue;

      std::string k = key;
      std::string name = (key_attr.count(k) ? key_attr[k] : k);

      if (name == "length") {
        length = std::stod(txt);
      }
    }

    // if no length -> compute
    if (!std::isfinite(length)) {
      if (nodes_.count(src) && nodes_.count(dst)) {
        length = dist(nodes_.at(src).x, nodes_.at(src).y, nodes_.at(dst).x, nodes_.at(dst).y);
      } else {
        continue;
      }
    }

    adj_[src].push_back(Edge{dst, length});
  }

  return !nodes_.empty();
}

std::vector<std::string> GlobalPlanningNode::astar_path(const std::string & start, const std::string & goal) const
{
  struct QItem {
    double f;
    double g;
    std::string node;
  };
  struct Cmp {
    bool operator()(const QItem& a, const QItem& b) const { return a.f > b.f; }
  };

  auto h = [&](const std::string& n) -> double {
    const auto & a = nodes_.at(n);
    const auto & b = nodes_.at(goal);
    return dist(a.x, a.y, b.x, b.y);
  };

  std::priority_queue<QItem, std::vector<QItem>, Cmp> pq;

  std::unordered_map<std::string, double> best_g;
  std::unordered_map<std::string, std::string> parent;

  best_g[start] = 0.0;
  pq.push(QItem{h(start), 0.0, start});
  parent[start] = "";

  while (!pq.empty()) {
    auto cur = pq.top();
    pq.pop();

    if (cur.node == goal) {
      // reconstruct
      std::vector<std::string> path;
      std::string n = goal;
      while (!n.empty()) {
        path.push_back(n);
        n = parent[n];
      }
      std::reverse(path.begin(), path.end());
      return path;
    }

    if (best_g.count(cur.node) && cur.g > best_g[cur.node] + 1e-12) continue;

    auto it = adj_.find(cur.node);
    if (it == adj_.end()) continue;

    for (const auto & e : it->second) {
      const double ng = cur.g + e.length;
      if (!best_g.count(e.to) || ng < best_g[e.to]) {
        best_g[e.to] = ng;
        parent[e.to] = cur.node;
        pq.push(QItem{ng + h(e.to), ng, e.to});
      }
    }
  }

  throw std::runtime_error("No path " + start + " -> " + goal);
}

std::vector<std::pair<double,double>> GlobalPlanningNode::resample_polyline(
  const std::vector<std::pair<double,double>> & pts, double ds)
{
  if (ds <= 1e-6 || pts.size() < 2) return pts;

  std::vector<std::pair<double,double>> out;
  out.reserve(pts.size());
  out.push_back(pts.front());

  double acc = 0.0;

  for (size_t i = 1; i < pts.size(); ++i) {
    double x0 = pts[i-1].first;
    double y0 = pts[i-1].second;
    const double x1 = pts[i].first;
    const double y1 = pts[i].second;

    double seg_len = std::hypot(x1 - x0, y1 - y0);
    if (seg_len < 1e-9) continue;

    while (acc + seg_len >= ds) {
      const double t = (ds - acc) / seg_len;
      const double nx = x0 + t * (x1 - x0);
      const double ny = y0 + t * (y1 - y0);
      out.emplace_back(nx, ny);

      x0 = nx; y0 = ny;
      seg_len = std::hypot(x1 - x0, y1 - y0);
      acc = 0.0;
      if (seg_len < 1e-9) break;
    }
    acc += seg_len;
  }

  const auto & last = pts.back();
  const auto & out_last = out.back();
  if (std::hypot(last.first - out_last.first, last.second - out_last.second) > 1e-6) {
    out.push_back(last);
  }

  return out;
}

nav_msgs::msg::Path GlobalPlanningNode::make_path_msg(const std::vector<std::pair<double,double>> & pts)
{
  nav_msgs::msg::Path msg;
  msg.header.frame_id = frame_id_;
  msg.header.stamp = now();

  msg.poses.reserve(pts.size());
  for (const auto & p : pts) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame_id_;
    ps.header.stamp = msg.header.stamp;
    ps.pose.position.x = p.first;
    ps.pose.position.y = p.second;
    ps.pose.position.z = 0.0;
    ps.pose.orientation.w = 1.0;
    msg.poses.push_back(ps);
  }
  return msg;
}

bool GlobalPlanningNode::build_path_once()
{
  auto nodes = astar_path(start_node_id_, goal_node_id_);

  std::vector<std::pair<double,double>> pts;
  pts.reserve(nodes.size());
  for (const auto & n : nodes) {
    const auto & xy = nodes_.at(n);
    pts.emplace_back(xy.x, xy.y);
  }

  pts = resample_polyline(pts, resample_ds_);
  cached_path_ = make_path_msg(pts);

  RCLCPP_INFO(get_logger(), "Built path poses=%zu", cached_path_.poses.size());
  return true;
}

void GlobalPlanningNode::on_timer()
{
  if (!built_once_ || !latched_like_) {
    try {
      build_path_once();
      built_once_ = true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Path build failed: %s", e.what());
      return;
    }
  }

  // stamp 갱신
  const auto stamp = now();
  cached_path_.header.stamp = stamp;
  for (auto & ps : cached_path_.poses) {
    ps.header.stamp = stamp;
  }

  pub_->publish(cached_path_);
}

} // namespace control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<control::GlobalPlanningNode>());
  rclcpp::shutdown();
  return 0;
}
