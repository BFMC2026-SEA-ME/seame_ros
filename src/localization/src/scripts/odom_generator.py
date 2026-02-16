#!/usr/bin/env python3
from __future__ import annotations

import ast
import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Vector3Stamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def quaternion_from_euler(roll: float, pitch: float, yaw: float):
    """
    roll, pitch, yaw [rad] -> (qx, qy, qz, qw)
    (tf_transformations 없이 사용)
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return (qx, qy, qz, qw)


def wrap_to_pi(a: float) -> float:
    """angle normalize to [-pi, pi]"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def shortest_angular_distance(a: float, b: float) -> float:
    """return delta = (b-a) wrapped to [-pi, pi]"""
    return wrap_to_pi(b - a)


class WheelVImuYawOdom(Node):
    """
    Inputs:
      /wheel_encoder : geometry_msgs/Vector3Stamped  (v = vector.y)  [m/s]
      /Imu          : std_msgs/String                (yaw in python-dict-like string) [rad]

    Outputs:
      /odom : nav_msgs/Odometry
      TF odom -> base_link (optional)
    """

    def __init__(self):
        super().__init__("wheel_v_imu_yaw_odom")

        # ---------------- Parameters ----------------
        self.declare_parameter("wheel_topic", "/wheel_encoder")
        self.declare_parameter("imu_topic", "/Imu")
        self.declare_parameter("odom_topic", "/odom")

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        self.declare_parameter("publish_tf", True)
        self.declare_parameter("rate_hz", 50.0)

        # yaw is rad by default
        self.declare_parameter("yaw_is_deg", False)
        self.declare_parameter("wrap_yaw", True)

        # optional: scale speed (if you later find unit mismatch)
        self.declare_parameter("v_scale", 1.0)

        # ---------------- State ----------------
        self.x = 0.0
        self.y = 0.0

        self.v: Optional[float] = None       # m/s
        self.yaw: Optional[float] = None     # rad (latest)
        self.yaw_prev: Optional[float] = None

        self.wz_est = 0.0                    # estimated yaw rate rad/s

        self.last_time = None

        # ---------------- Pub/Sub ----------------
        wheel_topic = self.get_parameter("wheel_topic").value
        imu_topic = self.get_parameter("imu_topic").value
        odom_topic = self.get_parameter("odom_topic").value

        # QoS: sensor_data (BEST_EFFORT)로 호환성 해결
        self.create_subscription(Vector3Stamped, wheel_topic, self.wheel_cb, qos_profile_sensor_data)
        self.create_subscription(String, imu_topic, self.imu_cb, qos_profile_sensor_data)

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)

        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.tf_br = TransformBroadcaster(self) if self.publish_tf else None

        rate_hz = float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)

        self.get_logger().info(f"Subscribed: {wheel_topic} (Vector3Stamped, v=vector.y), {imu_topic} (String yaw)")
        self.get_logger().info(f"Publishing: {odom_topic} (Odometry), TF={self.publish_tf}")
        self.get_logger().info("QoS: qos_profile_sensor_data (BEST_EFFORT)")

    # ---------------- Callbacks ----------------
    def wheel_cb(self, msg: Vector3Stamped):
        # ✅ 속도는 vector.y (m/s)
        v_scale = float(self.get_parameter("v_scale").value)
        self.v = float(msg.vector.y) * v_scale

    def imu_cb(self, msg: String):
        yaw = self.parse_yaw_from_python_dict_string(msg.data)
        if yaw is None:
            self.get_logger().warn(f"Failed to parse yaw from /Imu: '{msg.data[:120]}'")
            return

        if bool(self.get_parameter("yaw_is_deg").value):
            yaw = math.radians(yaw)

        if bool(self.get_parameter("wrap_yaw").value):
            yaw = wrap_to_pi(yaw)

        self.yaw = yaw

    @staticmethod
    def parse_yaw_from_python_dict_string(s: str) -> Optional[float]:
        """
        Input example:
          "{''roll'': ''3.250'', ''pitch'': ''1.750'', ''yaw'': ''2.937'', ...}"
        This is NOT JSON; it's a python-dict-like string with doubled single-quotes.
        """
        if not s:
            return None

        txt = s.strip().replace("''", "'")  # {''yaw'': ''2.937''} -> {'yaw': '2.937'}

        try:
            obj = ast.literal_eval(txt)  # safe eval for literals
        except Exception:
            return None

        if not isinstance(obj, dict):
            return None

        if "yaw" not in obj:
            return None

        try:
            return float(obj["yaw"])
        except Exception:
            try:
                return float(str(obj["yaw"]).strip())
            except Exception:
                return None

    # ---------------- Main loop ----------------
    def tick(self):
        now = self.get_clock().now()

        if self.last_time is None:
            self.last_time = now
            # yaw_prev 초기화
            if self.yaw is not None:
                self.yaw_prev = self.yaw
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return

        if self.v is None or self.yaw is None:
            return

        # yaw_rate 추정 (yaw만 있으니 차분으로)
        if self.yaw_prev is None:
            self.yaw_prev = self.yaw
            self.wz_est = 0.0
        else:
            dyaw = shortest_angular_distance(self.yaw_prev, self.yaw)
            self.wz_est = dyaw / dt
            self.yaw_prev = self.yaw

        # 위치 적분
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt

        # Odometry publish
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

        # twist
        odom.twist.twist.linear.x = float(self.v)
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = float(self.wz_est)

        self.odom_pub.publish(odom)

        # TF broadcast odom -> base_link
        if self.publish_tf and self.tf_br is not None:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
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
