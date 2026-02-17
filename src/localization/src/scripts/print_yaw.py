#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

# ROS2에서 quaternion->euler 변환에 자주 쓰는 패키지
from tf_transformations import euler_from_quaternion


class ImuYawPrinter(Node):
    def __init__(self):
        super().__init__('imu_yaw_printer')
        self.declare_parameter('topic', '/imu/data')

        topic = self.get_parameter('topic').get_parameter_value().string_value
        self.sub = self.create_subscription(Imu, topic, self.cb, 10)

        self.get_logger().info(f"Subscribing: {topic}")

    def cb(self, msg: Imu):
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        # 반환: roll, pitch, yaw (rad)
        roll, pitch, yaw = euler_from_quaternion([qx, qy, qz, qw])

        yaw_deg = yaw * 180.0 / math.pi
        self.get_logger().info(
            f"yaw = {yaw:+.6f} rad  ({yaw_deg:+.2f} deg)  frame={msg.header.frame_id}"
        )


def main():
    rclpy.init()
    node = ImuYawPrinter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
