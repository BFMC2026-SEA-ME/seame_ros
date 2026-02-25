#pragma once

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include <yaml-cpp/yaml.h>

#include <optional>
#include <string>
#include <vector>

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

  // ===== ROS callbacks / loop =====
  void on_path(const nav_msgs::msg::Path::SharedPtr msg);
  void on_pose(const nav_msgs::msg::Odometry::SharedPtr msg);
  void on_timer();

  // ===== Pure pursuit helpers =====
  bool compute_lookahead_target_base(
    const nav_msgs::msg::Path & path_map,
    double map_x, double map_y, double map_yaw,
    double lookahead_dist,
    Point2D & target_base,
    geometry_msgs::msg::Point & target_map_out,
    double & actual_ld) const;

  static double yaw_from_quat(const geometry_msgs::msg::Quaternion & q);
  static double normalize_angle(double a);
  bool compute_path_start_yaw(const nav_msgs::msg::Path & path, double & yaw_out) const;

  void publish_target_marker_map(const geometry_msgs::msg::Point & p_map, const std::string & frame_id);
  void publish_robot_pose_marker_map(double x, double y, double yaw, const std::string & frame_id);

  // ===== Params =====
  void LoadParam();

private:
  // --- topics ---
  std::string path_topic_ = "/global_path";
  std::string pose_topic_ = "/odometry/filtered";
  std::string cmd_topic_  = "/ackermann_cmd";
  std::string config_file_ = "src/Params/config.yaml";

  // --- pure pursuit params ---
  double lookahead_distance_ = 0.6;
  double min_lookahead_      = 0.3;
  double max_lookahead_      = 1.2;

  double car_L               = 0.26;  // wheelbase
  double base_speed_         = 0.6;
  double min_speed_          = 0.2;
  double max_speed_          = 1.2;

  double max_angular_z_      = 1.0; // now used as max steering angle (rad)
  double g_steergain         = 1.0;
  double steer_sign_         = 1.0; // +1 normal, -1 invert

  double control_rate_hz_    = 30.0;

  bool steer_debug_          = false;

  // --- start pose alignment (odom -> path frame) ---
  bool align_to_path_start_  = true;
  bool align_yaw_to_path_    = true;
  bool map_tf_initialized_   = false;
  double map_tf_x_           = 0.0;
  double map_tf_y_           = 0.0;
  double map_tf_yaw_         = 0.0;
  double map_tf_c_           = 1.0;
  double map_tf_s_           = 0.0;

  // --- stored latest data ---
  std::optional<nav_msgs::msg::Path> latest_path_;
  std::optional<nav_msgs::msg::Odometry> latest_pose_;

  // --- ROS interface ---
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;

  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr target_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pose_marker_pub_;

  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace control
