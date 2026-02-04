#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Matrix3x3.h>

class OdomImuToBasePoseNode : public rclcpp::Node {
public:
  OdomImuToBasePoseNode()
  : Node("odomimu_to_base_pose_node")
  {
    // =========================
    // Topics (코드 기본값)
    // =========================
    odom_in_topic_  = "/ov_msckf/odomimu";
    pose_out_topic_ = "/odom_base";

    // =========================
    // 시작점 고정 map 정렬(초기 1회)
    // =========================
    map_alignment_ready_ = false;

    // graphml start node (id=1) in map frame
    start_map_x_ = 0.4273;
    start_map_y_ = 0.5203;
    start_map_z_ = 0.0;

    // =========================
    // Fixed extrinsics (CODE CONSTANTS)
    // =========================
    // 1) base_link -> camera_link (URDF 확정값)
    // <origin xyz="0.07 0.0 0.2742" rpy="0 0.421149 0"/>
    const double base_to_cam_x = 0.07;
    const double base_to_cam_y = 0.0;
    const double base_to_cam_z = 0.2742;
    const double base_to_cam_roll  = 0.0;
    const double base_to_cam_pitch = 0.421149; // rad
    const double base_to_cam_yaw   = 0.0;

    T_base_cam_ = make_tf(base_to_cam_x, base_to_cam_y, base_to_cam_z,
                          base_to_cam_roll, base_to_cam_pitch, base_to_cam_yaw);

    // 2) camera_link -> camera_imu_optical_frame (RealSense에서 측정된 TF)
    // from tf2_echo camera_link camera_imu_optical_frame:
    //  t = [-0.016, -0.030, 0.007]
    //  rpy = [-1.571, 0.0, -1.571]
    const double cam_to_imu_x = -0.016;
    const double cam_to_imu_y = -0.030;
    const double cam_to_imu_z =  0.007;

    const double cam_to_imu_roll  = -1.571;
    const double cam_to_imu_pitch =  0.0;
    const double cam_to_imu_yaw   = -1.571;

    T_cam_imu_opt_ = make_tf(cam_to_imu_x, cam_to_imu_y, cam_to_imu_z,
                             cam_to_imu_roll, cam_to_imu_pitch, cam_to_imu_yaw);

    // =========================
    // Compute imu -> base once
    // =========================
    // base -> imu = base->cam * cam->imu
    const tf2::Transform T_base_imu = T_base_cam_ * T_cam_imu_opt_;
    // imu -> base
    T_imu_base_ = T_base_imu.inverse();

    // =========================
    // ROS I/O
    // =========================
    sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_in_topic_, rclcpp::QoS(50),
      std::bind(&OdomImuToBasePoseNode::odom_cb, this, std::placeholders::_1)
    );

    pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      pose_out_topic_, rclcpp::QoS(50)
    );

    // Debug print extrinsic
    print_tf("T_base_cam", T_base_cam_);
    print_tf("T_cam_imu_opt", T_cam_imu_opt_);
    print_tf("T_imu_base (computed)", T_imu_base_);

    RCLCPP_INFO(this->get_logger(),
      "Subscribing: %s (global->imu) | Publishing: %s (map->base_link) PoseStamped",
      odom_in_topic_.c_str(), pose_out_topic_.c_str()
    );

    RCLCPP_INFO(this->get_logger(),
      "Start node(map frame): (%.4f, %.4f, %.4f)",
      start_map_x_, start_map_y_, start_map_z_
    );
  }

private:
  static tf2::Transform make_tf(double x, double y, double z,
                                double roll, double pitch, double yaw)
  {
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();

    tf2::Transform T;
    T.setOrigin(tf2::Vector3(x, y, z));
    T.setRotation(q);
    return T;
  }

  static tf2::Transform pose_to_tf(const geometry_msgs::msg::Pose &p)
  {
    tf2::Quaternion q(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
    tf2::Transform T;
    T.setOrigin(tf2::Vector3(p.position.x, p.position.y, p.position.z));
    T.setRotation(q);
    return T;
  }

  static geometry_msgs::msg::Pose tf_to_pose(const tf2::Transform &T)
  {
    geometry_msgs::msg::Pose p;
    p.position.x = T.getOrigin().x();
    p.position.y = T.getOrigin().y();
    p.position.z = T.getOrigin().z();

    const tf2::Quaternion q = T.getRotation();
    p.orientation.x = q.x();
    p.orientation.y = q.y();
    p.orientation.z = q.z();
    p.orientation.w = q.w();
    return p;
  }

  void print_tf(const std::string &name, const tf2::Transform &T)
  {
    const auto t = T.getOrigin();
    const auto q = T.getRotation();
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);

    RCLCPP_INFO(this->get_logger(),
      "%s: t=[%.4f %.4f %.4f], rpy=[%.4f %.4f %.4f]",
      name.c_str(), t.x(), t.y(), t.z(), r, p, y
    );
  }

  void setup_map_alignment_once(const tf2::Transform &T_global_base0)
  {
    // 원하는 map->base0 : 위치는 시작노드, 회전은 첫 VIO 회전 유지
    tf2::Transform T_map_base0;
    T_map_base0.setOrigin(tf2::Vector3(start_map_x_, start_map_y_, start_map_z_));
    T_map_base0.setRotation(T_global_base0.getRotation());

    // map->global = map->base0 * inv(global->base0)
    T_map_global_ = T_map_base0 * T_global_base0.inverse();
    map_alignment_ready_ = true;

    print_tf("T_global_base0", T_global_base0);
    print_tf("T_map_base0 (desired)", T_map_base0);
    print_tf("T_map_global (computed)", T_map_global_);

    RCLCPP_INFO(this->get_logger(),
      "Map alignment fixed. /odom_base is now published in frame 'map'."
    );
  }

  void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // msg pose: global -> imu (VIO가 정의한 imu 프레임)
    const tf2::Transform T_global_imu = pose_to_tf(msg->pose.pose);

    // global -> base = global->imu * imu->base
    const tf2::Transform T_global_base = T_global_imu * T_imu_base_;

    // 첫 메시지에서만 map 정렬 변환 계산
    if (!map_alignment_ready_) {
      setup_map_alignment_once(T_global_base);
    }

    // map -> base = map->global * global->base
    const tf2::Transform T_map_base = T_map_global_ * T_global_base;

    geometry_msgs::msg::PoseStamped out;
    out.header = msg->header;
    out.header.frame_id = "map";     // ★ 출력 프레임은 map
    out.pose = tf_to_pose(T_map_base);

    pub_->publish(out);
  }

private:
  std::string odom_in_topic_;
  std::string pose_out_topic_;

  // ===== map alignment =====
  bool map_alignment_ready_;
  tf2::Transform T_map_global_;
  double start_map_x_;
  double start_map_y_;
  double start_map_z_;

  // ===== extrinsics =====
  tf2::Transform T_base_cam_;
  tf2::Transform T_cam_imu_opt_;
  tf2::Transform T_imu_base_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomImuToBasePoseNode>());
  rclcpp::shutdown();
  return 0;
}
