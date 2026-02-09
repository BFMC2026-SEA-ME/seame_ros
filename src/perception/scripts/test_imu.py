#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    # yaw = atan2(2(wz + xy), 1 - 2(y^2 + z^2))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class ImuYawPrinter(Node):
    def __init__(self):
        super().__init__("imu_yaw_printer")

        # Params
        self.declare_parameter("topic", "/Imu")
        self.declare_parameter("print_hz", 10.0)     # limit print rate
        self.declare_parameter("degrees", True)      # print in deg if True

        self.topic = str(self.get_parameter("topic").value)
        self.print_hz = float(self.get_parameter("print_hz").value)
        self.degrees = bool(self.get_parameter("degrees").value)

        self._last_print_time = self.get_clock().now()

        # Use sensor data QoS (Best Effort) to match typical IMU publishers
        self.sub = self.create_subscription(Imu, self.topic, self.cb, qos_profile_sensor_data)

        self.get_logger().info(
            f"Subscribing to {self.topic} and printing yaw "
            f"({ 'deg' if self.degrees else 'rad' }) at <= {self.print_hz} Hz"
        )

    def cb(self, msg: Imu):
        q = msg.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)

        # rate-limit printing
        now = self.get_clock().now()
        dt = (now - self._last_print_time).nanoseconds / 1e9
        if dt < (1.0 / max(1e-6, self.print_hz)):
            return
        self._last_print_time = now

        if self.degrees:
            yaw_out = yaw * 180.0 / math.pi
            unit = "deg"
        else:
            yaw_out = yaw
            unit = "rad"

        self.get_logger().info(
            f"t={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d} "
            f"frame={msg.header.frame_id} yaw={yaw_out:.3f} {unit}"
        )


def main():
    rclpy.init()
    node = ImuYawPrinter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
