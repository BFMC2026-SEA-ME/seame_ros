#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>

namespace control
{

class GlobalPlanningNode : public rclcpp::Node
{
public:
  GlobalPlanningNode();

private:
  struct NodeXY
  {
    double x{0.0};
    double y{0.0};
  };

  struct Edge
  {
    std::string to;
    double length{0.0};
  };

  using Adj = std::unordered_map<std::string, std::vector<Edge>>;

  // ===== core steps =====
  void on_timer();
  bool load_graphml(const std::string & path);
  bool build_path_once();
  std::vector<std::string> astar_path(const std::string & start, const std::string & goal) const;

  // ===== utils =====
  static double dist(double ax, double ay, double bx, double by);
  static std::vector<std::pair<double,double>> resample_polyline(
    const std::vector<std::pair<double,double>> & pts, double ds);

  nav_msgs::msg::Path make_path_msg(const std::vector<std::pair<double,double>> & pts);

private:
  // ===== CONFIG (코드 상수) =====
  std::string graphml_path_;
  std::string frame_id_;
  std::string start_node_id_;
  std::string goal_node_id_;
  double resample_ds_;
  double publish_rate_hz_;
  bool latched_like_;
  std::string topic_name_;

  // ===== graph data =====
  std::unordered_map<std::string, NodeXY> nodes_;
  Adj adj_;

  // ===== ROS =====
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool built_once_{false};
  nav_msgs::msg::Path cached_path_;
};

} // namespace control
