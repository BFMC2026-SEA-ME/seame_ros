#!/usr/bin/env python3
from __future__ import annotations

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Vector3Stamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


# ---------------- Math helpers ----------------
def quaternion_from_euler(roll: float, pitch: float, yaw: float):
    """roll,pitch,yaw[rad] -> (qx,qy,qz,qw)"""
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
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def shortest_angular_distance(a: float, b: float) -> float:
    return wrap_to_pi(b - a)


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    """
    Quaternion -> yaw (Z axis), REP-103 (x forward, y left, z up) convention.
    yaw = atan2(2(wz + xy), 1 - 2(y^2 + z^2))
    """
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


# ---------------- Node ----------------
class WheelVImuOdom(Node):
    """
    Inputs:
      /wheel_encoder : geometry_msgs/Vector3Stamped (v = vector.y) [m/s]
      /Imu          : sensor_msgs/Imu (orientation + gyro)          [rad, rad/s]

    Outputs:
      /odom : nav_msgs/Odometry
      TF odom -> base_link (optional)

    Notes:
      - yaw: from Imu.orientation
      - yaw_rate: prefer Imu.angular_velocity.z (gyro) for real-time responsiveness
                 fallback to dyaw/dt using Imu header.stamp
    """

    def __init__(self):
        super().__init__("wheel_v_imu_odom")

        # ---- params ----
        self.declare_parameter("wheel_topic", "/wheel_encoder")
        self.declare_parameter("imu_topic", "/Imu")
        self.declare_parameter("odom_topic", "/odom")

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        self.declare_parameter("publish_tf", True)
        self.declare_parameter("rate_hz", 50.0)

        # IMU alignment tuning
        self.declare_parameter("yaw_offset_rad", 0.0)  # add after yaw extraction
        self.declare_parameter("yaw_invert", False)    # True if yaw increases clockwise

        # speed scaling (if needed)
        self.declare_parameter("v_scale", 1.0)

        # yaw_rate strategy
        self.declare_parameter("prefer_gyro_z", True)  # use Imu.angular_velocity.z if available
        self.declare_parameter("max_wz_abs", 10.0)     # clamp rad/s
        self.declare_parameter("wrap_yaw", True)

        # ---- state ----
        self.x = 0.0
        self.y = 0.0

        self.v: Optional[float] = None
        self.yaw: Optional[float] = None
        self.wz_est: float = 0.0

        self.last_tick_time = None

        # for dyaw/dt fallback
        self.last_imu_stamp_sec: Optional[float] = None
        self.last_yaw_for_diff: Optional[float] = None

        # ---- pub/sub ----
        wheel_topic = self.get_parameter("wheel_topic").value
        imu_topic = self.get_parameter("imu_topic").value
        odom_topic = self.get_parameter("odom_topic").value

        self.create_subscription(Vector3Stamped, wheel_topic, self.wheel_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, imu_topic, self.imu_cb, qos_profile_sensor_data)

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)

        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.tf_br = TransformBroadcaster(self) if self.publish_tf else None

        rate_hz = float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)

        self.get_logger().info(f"Subscribed: {wheel_topic} (v=vector.y), {imu_topic} (sensor_msgs/Imu)")
        self.get_logger().info(f"Publishing: {odom_topic} at {rate_hz:.1f} Hz, TF={self.publish_tf}")
        self.get_logger().info("QoS: qos_profile_sensor_data (BEST_EFFORT)")

    def wheel_cb(self, msg: Vector3Stamped):
        v_scale = float(self.get_parameter("v_scale").value)
        self.v = float(msg.vector.y) * v_scale

    def imu_cb(self, msg: Imu):
        # 1) yaw from orientation
        q = msg.orientation
        # some drivers publish all-zero quaternion when not available
        qnorm = abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w)
        if qnorm < 1e-6:
            # orientation not valid -> cannot update yaw
            return

        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

        # apply invert/offset
        if bool(self.get_parameter("yaw_invert").value):
            yaw = -yaw
        yaw += float(self.get_parameter("yaw_offset_rad").value)

        if bool(self.get_parameter("wrap_yaw").value):
            yaw = wrap_to_pi(yaw)

        self.yaw = yaw

        # 2) yaw_rate (wz)
        prefer_gyro = bool(self.get_parameter("prefer_gyro_z").value)
        max_wz = float(self.get_parameter("max_wz_abs").value)

        if prefer_gyro:
            wz = float(msg.angular_velocity.z)
            # If gyro looks like 0.0 always, you can set prefer_gyro_z:=False to use dyaw/dt instead.
        else:
            wz = float("nan")

        if not math.isfinite(wz):
            # fallback: dyaw/dt using IMU stamp
            stamp_sec = stamp_to_sec(msg.header.stamp)
            if self.last_imu_stamp_sec is None or self.last_yaw_for_diff is None:
                self.last_imu_stamp_sec = stamp_sec
                self.last_yaw_for_diff = yaw
                return

            dt = stamp_sec - self.last_imu_stamp_sec
            if dt > 1e-4:
                dyaw = shortest_angular_distance(self.last_yaw_for_diff, yaw)
                wz = dyaw / dt
                self.last_imu_stamp_sec = stamp_sec
                self.last_yaw_for_diff = yaw
            else:
                return

        # clamp
        if max_wz > 0.0 and math.isfinite(wz):
            wz = max(-max_wz, min(max_wz, wz))
        self.wz_est = 0.0 if not math.isfinite(wz) else wz

        # keep fallback buffers in sync even when using gyro
        stamp_sec = stamp_to_sec(msg.header.stamp)
        self.last_imu_stamp_sec = stamp_sec
        self.last_yaw_for_diff = yaw

    def tick(self):
        now = self.get_clock().now()

        if self.last_tick_time is None:
            self.last_tick_time = now
            return

        dt = (now - self.last_tick_time).nanoseconds * 1e-9
        self.last_tick_time = now
        if dt <= 0.0:
            return

        if self.v is None or self.yaw is None:
            return

        # integrate pose with latest yaw
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt

        odom_frame = self.get_parameter("odom_frame").value
        base_frame = self.get_parameter("base_frame").value

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, self.yaw)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = odom_frame
        odom.child_frame_id = base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = float(self.v)
        odom.twist.twist.angular.z = float(self.wz_est)

        self.odom_pub.publish(odom)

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
    node = WheelVImuOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
