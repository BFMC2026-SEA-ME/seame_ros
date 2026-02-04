#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

qos_imu = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=50
)



def quat_to_R(x, y, z, w):
    xx, yy, zz = x*x, y*y, z*z
    xy, xz, yz = x*y, x*z, y*z
    wx, wy, wz = w*x, w*y, w*z
    return np.array([
        [1 - 2*(yy+zz),     2*(xy - wz),     2*(xz + wy)],
        [    2*(xy + wz), 1 - 2*(xx+zz),     2*(yz - wx)],
        [    2*(xz - wy),     2*(yz + wx), 1 - 2*(xx+yy)]
    ], dtype=float)

class ImuToBaseLink(Node):
    def __init__(self):
        super().__init__('imu_to_base_link')

        self.in_topic = '/d455f/d455f/imu'
        self.out_topic = '/imu_base'

        self.target_frame = 'base_link'                 # 출력 기준
        self.source_frame = 'camera_imu_optical_frame'  # 입력 frame_id와 일치해야 함

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.sub = self.create_subscription(Imu, self.in_topic, self.cb, qos_imu)

        self.pub = self.create_publisher(Imu, self.out_topic, 100)

        self.get_logger().info(f"Republishing {self.in_topic} -> {self.out_topic} as {self.target_frame}")

    def cb(self, msg: Imu):
        # msg.header.frame_id가 다르면 source_frame을 msg 기준으로 쓰는 게 안전
        src = msg.header.frame_id if msg.header.frame_id else self.source_frame

        try:
            tf = self.tf_buffer.lookup_transform(self.target_frame, src, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"TF not ready {self.target_frame} <- {src}: {e}")
            return

        q = tf.transform.rotation
        R = quat_to_R(q.x, q.y, q.z, q.w)  # target <- src

        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z], dtype=float)
        a = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z], dtype=float)

        w2 = R @ w
        a2 = R @ a

        out = Imu()
        out.header = msg.header
        out.header.frame_id = self.target_frame

        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = w2.tolist()
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = a2.tolist()

        # orientation은 보통 RealSense가 0이라 의미 없어서 그대로 둠
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance

        self.pub.publish(out)

def main():
    rclpy.init()
    node = ImuToBaseLink()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
