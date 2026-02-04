#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>

class OdomImuToBasePoseNode : public rclcpp::Node {
public:
  OdomImuToBasePoseNode() : Node("odomimu_to_base_pose_node") {
    // ===== Topics (코드 기본값) =====
    odom_in_topic_  = "/ov_msckf/odomimu";
    pose_out_topic_ = "/odom_base";

    // ===== Fixed extrinsic: imu -> base_link (코드 기본값) =====
    // TODO: 너 차량에 맞게 여기 기본값을 바꾸면 "CLI 없이"도 그대로 동작함.
    // - xyz: IMU 프레임에서 본 base_link 위치 [m]
    // - rpy: IMU 프레임에서 본 base_link 자세 [rad]
    //
    // 아래는 예시(0). 실측/TF로 계산한 값으로 교체 권장.
    imu_to_base_xyz_ = {0.0, 0.0, 0.0};
    imu_to_base_rpy_ = {0.0, 0.0, 0.0};

    // (선택) 파라미터로도 덮어쓸 수 있게 해둠. CLI 지양해도 “나중에 필요하면” 활용 가능.
    this->declare_parameter<std::string>("odom_in_topic", odom_in_topic_);
    this->declare_parameter<std::string>("pose_out_topic", pose_out_topic_);
    this->declare_parameter<std::vector<double>>("imu_to_base_xyz", imu_to_base_xyz_);
    this->declare_parameter<std::vector<double>>("imu_to_base_rpy", imu_to_base_rpy_);

    odom_in_topic_  = this->get_parameter("odom_in_topic").as_string();
    pose_out_topic_ = this->get_parameter("pose_out_topic").as_string();
    imu_to_base_xyz_ = this->get_parameter("imu_to_base_xyz").as_double_array();
    imu_to_base_rpy_ = this->get_parameter("imu_to_base_rpy").as_double_array();

    if (imu_to_base_xyz_.size() != 3 || imu_to_base_rpy_.size() != 3) {
      throw std::runtime_error("imu_to_base_xyz and imu_to_base_rpy must be size 3.");
    }

    build_imu_to_base_tf();

    // QoS: odom은 보통 reliable이므로 기본 QoS(10)로 충분
    sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_in_topic_, rclcpp::QoS(50),
      std::bind(&OdomImuToBasePoseNode::odom_cb, this, std::placeholders::_1)
    );

    pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(pose_out_topic_, rclcpp::QoS(50));

    RCLCPP_INFO(this->get_logger(),
      "Subscribing: %s | Publishing PoseStamped: %s",
      odom_in_topic_.c_str(), pose_out_topic_.c_str()
    );
  }

private:
  void build_imu_to_base_tf() {
    const double roll  = imu_to_base_rpy_[0];
    const double pitch = imu_to_base_rpy_[1];
    const double yaw   = imu_to_base_rpy_[2];

    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();

    tf2::Vector3 t(imu_to_base_xyz_[0], imu_to_base_xyz_[1], imu_to_base_xyz_[2]);

    T_imu_base_.setOrigin(t);
    T_imu_base_.setRotation(q);
  }

  static tf2::Transform pose_to_tf(const geometry_msgs::msg::Pose &p) {
    tf2::Quaternion q(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
    tf2::Vector3 t(p.position.x, p.position.y, p.position.z);
    tf2::Transform T;
    T.setOrigin(t);
    T.setRotation(q);
    return T;
  }

  static geometry_msgs::msg::Pose tf_to_pose(const tf2::Transform &T) {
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

  void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // msg: global -> imu (pose of imu in global)
    const tf2::Transform T_global_imu = pose_to_tf(msg->pose.pose);

    // global -> base = (global->imu) * (imu->base)
    const tf2::Transform T_global_base = T_global_imu * T_imu_base_;

    geometry_msgs::msg::PoseStamped out;
    out.header = msg->header;     // stamp + frame_id 그대로 사용 (frame_id: global)
    out.pose = tf_to_pose(T_global_base);

    pub_->publish(out);
  }

private:
  std::string odom_in_topic_;
  std::string pose_out_topic_;

  std::vector<double> imu_to_base_xyz_;
  std::vector<double> imu_to_base_rpy_;

  tf2::Transform T_imu_base_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomImuToBasePoseNode>());
  rclcpp::shutdown();
  return 0;
}
