#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from tf_transformations import euler_from_quaternion


class ImuYawPrinter(Node):
    def __init__(self):
        super().__init__('imu_yaw_printer')
        self.declare_parameter('topic', '/Imu')
        topic = self.get_parameter('topic').get_parameter_value().string_value

        # ✅ BEST_EFFORT QoS 설정
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        self.sub = self.create_subscription(Imu, topic, self.cb, qos)
        self.get_logger().info(f"Subscribing (BEST_EFFORT): {topic}")

    def cb(self, msg: Imu):
        q = [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]
        roll, pitch, yaw = euler_from_quaternion(q)
        roll_deg = roll * 180.0 / math.pi
        pitch_deg = pitch * 180.0 / math.pi
        yaw_deg = yaw * 180.0 / math.pi
        self.get_logger().info(
            "roll={:+.6f} rad ({:+.2f} deg), pitch={:+.6f} rad ({:+.2f} deg), "
            "yaw={:+.6f} rad ({:+.2f} deg) frame={}".format(
                roll, roll_deg, pitch, pitch_deg, yaw, yaw_deg, msg.header.frame_id
            )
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
