#!/usr/bin/env python3
from __future__ import annotations

import math
import ast
from typing import Optional

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Vector3Stamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_euler


class WheelVImuYawOdom(Node):
    """
    Subscribe:
      - /wheel_encoder (geometry_msgs/Vector3Stamped): v in vector.y [m/s]
      - /Imu          (std_msgs/String): python-dict-like string containing 'yaw' (value is string)

    Publish:
      - /odom (nav_msgs/Odometry)
      - TF odom -> base_link (optional)
    """

    def __init__(self):
        super().__init__("wheel_v_imu_yaw_odom")

        # ---- params ----
        self.declare_parameter("wheel_topic", "/wheel_encoder")
        self.declare_parameter("imu_topic", "/Imu")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("wrap_yaw", True)
        self.declare_parameter("yaw_is_deg", False)

        # ---- state ----
        self.x = 0.0
        self.y = 0.0
        self.yaw: Optional[float] = None
        self.v: Optional[float] = None
        self.last_time = None

        self.odom_pub = self.create_publisher(Odometry, self.get_parameter("odom_topic").value, 10)

        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.tf_br = TransformBroadcaster(self) if self.publish_tf else None

        wheel_topic = self.get_parameter("wheel_topic").value
        imu_topic = self.get_parameter("imu_topic").value

        self.create_subscription(Vector3Stamped, wheel_topic, self.wheel_cb, 10)
        self.create_subscription(String, imu_topic, self.imu_cb, 50)

        rate_hz = float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)

        self.get_logger().info(f"Subscribed: {wheel_topic} (Vector3Stamped), {imu_topic} (String)")
        self.get_logger().info(f"Publishing: {self.get_parameter('odom_topic').value} (Odometry), TF={self.publish_tf}")
        self.get_logger().info("Using v from Vector3Stamped.vector.y, yaw from Imu String dict key 'yaw'.")

    def wheel_cb(self, msg: Vector3Stamped):
        # ✅ 너 말대로 속도는 y에 들어옴 (m/s)
        self.v = float(msg.vector.y)

    def imu_cb(self, msg: String):
        yaw = self.parse_yaw_from_python_dict_string(msg.data)
        if yaw is None:
            self.get_logger().warn(f"Failed to parse yaw from /Imu: '{msg.data[:120]}'")
            return

        if bool(self.get_parameter("yaw_is_deg").value):
            yaw = math.radians(yaw)

        if bool(self.get_parameter("wrap_yaw").value):
            yaw = self.wrap_to_pi(yaw)

        self.yaw = yaw

    @staticmethod
    def parse_yaw_from_python_dict_string(s: str) -> Optional[float]:
        """
        Input example:
          "{''roll'': ''3.250'', ''pitch'': ''1.750'', ''yaw'': ''2.937'', ...}"
        This is NOT JSON. Convert doubled single-quotes -> single quotes,
        then ast.literal_eval safely into dict.
        """
        if not s:
            return None

        txt = s.strip()
        txt = txt.replace("''", "'")  # {''yaw'': ''2.937''} -> {'yaw': '2.937'}

        try:
            obj = ast.literal_eval(txt)
        except Exception:
            return None

        if not isinstance(obj, dict) or "yaw" not in obj:
            return None

        try:
            return float(obj["yaw"])
        except Exception:
            try:
                return float(str(obj["yaw"]).strip())
            except Exception:
                return None

    @staticmethod
    def wrap_to_pi(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def tick(self):
        now = self.get_clock().now()

        if self.last_time is None:
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return

        if self.v is None or self.yaw is None:
            return

        # integrate
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt

        odom_frame = self.get_parameter("odom_frame").value
        base_frame = self.get_parameter("base_frame").value

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = odom_frame
        odom.child_frame_id = base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, self.yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = 0.0  # yaw_rate 없으면 0

        self.odom_pub.publish(odom)

        if self.publish_tf and self.tf_br is not None:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation = odom.pose.pose.orientation
            self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = WheelVImuYawOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
