#include "control/global_control_node.hpp"

#include <algorithm>
#include <cmath>

namespace control
{

GlobalControlNode::GlobalControlNode()
: rclcpp::Node("global_control_node")
{
  config_file_ = declare_parameter("config_file", config_file_);
  LoadParam();

  // 파라미터도 ROS param으로 한번 더 덮어쓸 수 있게(원하면)
  steer_debug_ = declare_parameter("steer_debug", steer_debug_);
  path_topic_  = declare_parameter("path_topic",  path_topic_);
  pose_topic_  = declare_parameter("pose_topic",  pose_topic_);
  cmd_topic_   = declare_parameter("cmd_topic",   cmd_topic_);
  steer_sign_  = declare_parameter("steer_sign",  steer_sign_);
  align_to_path_start_ = declare_parameter("align_to_path_start", align_to_path_start_);
  align_yaw_to_path_   = declare_parameter("align_yaw_to_path", align_yaw_to_path_);

  auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  auto pose_qos = rclcpp::QoS(rclcpp::KeepLast(10));      // reliable
  auto cmd_qos  = rclcpp::QoS(rclcpp::KeepLast(10));      // reliable

  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    path_topic_, path_qos,
    std::bind(&GlobalControlNode::on_path, this, std::placeholders::_1));

  pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    pose_topic_, pose_qos,
    std::bind(&GlobalControlNode::on_pose, this, std::placeholders::_1));

  cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(cmd_topic_, cmd_qos);

  target_marker_pub_ =
    create_publisher<visualization_msgs::msg::Marker>("/control/global_lookahead_target", 1);
  pose_marker_pub_ =
    create_publisher<visualization_msgs::msg::Marker>("/control/global_robot_pose", 1);

  const double period = 1.0 / std::max(1.0, control_rate_hz_);
  timer_ = create_wall_timer(std::chrono::duration<double>(period),
    std::bind(&GlobalControlNode::on_timer, this));

  RCLCPP_INFO(get_logger(),
    "GlobalControl node ready | path=%s pose=%s ackermann_cmd=%s | Ld=%.2f wheelbase=%.2f v=%.2f",
    path_topic_.c_str(), pose_topic_.c_str(), cmd_topic_.c_str(),
    lookahead_distance_, car_L, base_speed_);
}

void GlobalControlNode::on_path(const nav_msgs::msg::Path::SharedPtr msg)
{
  if (!msg || msg->poses.empty()) return;
  latest_path_ = *msg;
}

void GlobalControlNode::on_pose(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!msg) return;
  latest_pose_ = *msg;
}

double GlobalControlNode::yaw_from_quat(const geometry_msgs::msg::Quaternion & q)
{
  // yaw only
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double GlobalControlNode::normalize_angle(double a)
{
  constexpr double kPi = 3.14159265358979323846;
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

bool GlobalControlNode::compute_path_start_yaw(const nav_msgs::msg::Path & path, double & yaw_out) const
{
  if (path.poses.size() < 2) return false;
  const auto & p0 = path.poses.front().pose.position;
  for (size_t i = 1; i < path.poses.size(); ++i)
  {
    const auto & pi = path.poses[i].pose.position;
    const double dx = pi.x - p0.x;
    const double dy = pi.y - p0.y;
    if (std::hypot(dx, dy) > 1e-3)
    {
      yaw_out = std::atan2(dy, dx);
      return true;
    }
  }
  return false;
}

bool GlobalControlNode::compute_lookahead_target_base(
  const nav_msgs::msg::Path & path_map,
  double map_x, double map_y, double map_yaw,
  double lookahead_dist,
  Point2D & target_base,
  geometry_msgs::msg::Point & target_map_out,
  double & actual_ld) const
{
  if (path_map.poses.size() < 2) return false;

  // clamp Ld
  const double Ld = std::clamp(lookahead_dist, min_lookahead_, max_lookahead_);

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
    if (pb.y <= 0.05) continue; // forward too small -> skip (behind/near)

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

void GlobalControlNode::publish_target_marker_map(const geometry_msgs::msg::Point & p_map, const std::string & frame_id)
{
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
  if (!latest_path_.has_value() || !latest_pose_.has_value()) return;

  const auto & path = latest_path_.value();
  const auto & pose = latest_pose_.value();

  // pose in odom frame -> align to path start (map frame)
  const double odom_x = pose.pose.pose.position.x;
  const double odom_y = pose.pose.pose.position.y;
  const double odom_yaw = yaw_from_quat(pose.pose.pose.orientation);

  if ((align_to_path_start_ || align_yaw_to_path_) && !map_tf_initialized_ && !path.poses.empty())
  {
    const auto & first = path.poses.front().pose.position;
    double yaw_offset = 0.0;
    if (align_yaw_to_path_)
    {
      double path_yaw = 0.0;
      if (compute_path_start_yaw(path, path_yaw))
      {
        yaw_offset = normalize_angle(path_yaw - odom_yaw);
      }
    }

    map_tf_yaw_ = yaw_offset;
    map_tf_c_ = std::cos(map_tf_yaw_);
    map_tf_s_ = std::sin(map_tf_yaw_);
    map_tf_x_ = first.x - (map_tf_c_ * odom_x - map_tf_s_ * odom_y);
    map_tf_y_ = first.y - (map_tf_s_ * odom_x + map_tf_c_ * odom_y);
    map_tf_initialized_ = true;
    RCLCPP_INFO(get_logger(),
      "Align odom->map: t=(%.3f, %.3f), yaw=%.3f | odom=(%.3f, %.3f, %.3f) -> map_start=(%.3f, %.3f)",
      map_tf_x_, map_tf_y_, map_tf_yaw_, odom_x, odom_y, odom_yaw, first.x, first.y);
  }

  const double x = map_tf_c_ * odom_x - map_tf_s_ * odom_y + map_tf_x_;
  const double y = map_tf_s_ * odom_x + map_tf_c_ * odom_y + map_tf_y_;
  const double yaw = normalize_angle(odom_yaw + map_tf_yaw_);

  Point2D target_base{};
  geometry_msgs::msg::Point target_map{};
  double actual_ld = 0.0;

  if (!compute_lookahead_target_base(
        path, x, y, yaw,
        lookahead_distance_,
        target_base, target_map, actual_ld))
  {
    return;
  }

  // marker in map frame
  const std::string frame_id = path.header.frame_id.empty() ? "map" : path.header.frame_id;
  publish_target_marker_map(target_map, frame_id);
  publish_robot_pose_marker_map(x, y, yaw, frame_id);

  // Pure Pursuit curvature: 2*lateral / L^2
  // here target_base.x = lateral, target_base.y = forward, L = sqrt(x^2+y^2)
  const double L = std::max(1e-3, actual_ld);
  const double curvature = (2.0 * target_base.x) / (L * L);

  double raw_steer = std::atan(car_L * curvature);
  double steer_cmd = raw_steer * g_steergain * steer_sign_;

  steer_cmd = std::clamp(steer_cmd, -max_angular_z_, max_angular_z_);

  // 속도는 일단 고정(원하면 curvature 기반 감속 추가 가능)
  double v = std::clamp(base_speed_, min_speed_, max_speed_);

  ackermann_msgs::msg::AckermannDriveStamped cmd;
  cmd.header.stamp = this->now();
  cmd.drive.speed = v;
  cmd.drive.steering_angle = steer_cmd;
  cmd_pub_->publish(cmd);

  steer_debug_ = get_parameter("steer_debug").as_bool();
  if (steer_debug_)
  {
    RCLCPP_INFO(get_logger(),
      "PP(map): pose=(%.3f,%.3f, yaw=%.3f) target_base(l=%.3f,f=%.3f) L=%.3f steer=%.3f v=%.2f",
      x, y, yaw, target_base.x, target_base.y, L, steer_cmd, v);
  }
}

void GlobalControlNode::LoadParam()
{
  try
  {
    YAML::Node node = YAML::LoadFile(config_file_);
    std::cout << "Loading GlobalControl Parameter from YAML File: "
              << config_file_ << std::endl;

    if (node["lookahead_distance"])
      lookahead_distance_ = node["lookahead_distance"].as<double>();
    if (node["min_lookahead"])
      min_lookahead_      = node["min_lookahead"].as<double>();
    if (node["max_lookahead"])
      max_lookahead_      = node["max_lookahead"].as<double>();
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

    if (node["g_steergain"])
      g_steergain         = node["g_steergain"].as<double>();

    if (node["steer_debug"])
      steer_debug_        = node["steer_debug"].as<bool>();

    if (node["steer_sign"])
      steer_sign_         = node["steer_sign"].as<double>();

    if (node["align_to_path_start"])
      align_to_path_start_ = node["align_to_path_start"].as<bool>();
    if (node["align_yaw_to_path"])
      align_yaw_to_path_   = node["align_yaw_to_path"].as<bool>();

    // (선택) topic override도 yaml에 넣고 싶으면
    if (node["global_path_topic"])
      path_topic_         = node["global_path_topic"].as<std::string>();
    if (node["odom_base_topic"])
      pose_topic_         = node["odom_base_topic"].as<std::string>();
    if (node["cmd_topic"])
      cmd_topic_          = node["cmd_topic"].as<std::string>();

    if (node["control_rate_hz"])
      control_rate_hz_    = node["control_rate_hz"].as<double>();

    std::cout << "Success to Load GlobalControl Parameter!" << std::endl;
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
