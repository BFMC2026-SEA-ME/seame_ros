#!/usr/bin/env python3
from __future__ import annotations

import math
from typing import Optional

import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber, TimeSynchronizer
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
      /Imu          : sensor_msgs/Imu (orientation + gyro)         [rad, rad/s]

    Outputs:
      /odom : nav_msgs/Odometry
      TF odom -> base_link (optional)

    Notes:
      - yaw: from Imu.orientation
      - yaw_rate: prefer Imu.angular_velocity.z (gyro)
                 fallback to dyaw/dt using synchronized message stamps
      - integration uses synchronized header.stamp (no timer-based dt)
    """

    def __init__(self):
        super().__init__("wheel_v_imu_odom")

        # ---- params ----
        self.declare_parameter("wheel_topic", "/wheel_encoder")
        self.declare_parameter("imu_topic", "/Imu")
        self.declare_parameter("odom_topic", "/odom")

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        # Default to False to avoid TF conflicts when robot_localization publishes odom->base_link.
        self.declare_parameter("publish_tf", False) # tf 발행 
        self.declare_parameter("rate_hz", 50.0)  # legacy (unused in sync mode)
        self.declare_parameter("sync_queue_size", 30)
        self.declare_parameter("sync_slop_sec", 0.02)
        self.declare_parameter("sync_exact", True)  # True when IMU/휠 share identical stamps

        # IMU alignment tuning
        self.declare_parameter("yaw_offset_rad", 0.0)  # add after yaw extraction
        # If y is mirrored (x ok, y sign reversed), your IMU yaw sign is likely flipped.
        # Default to True for this vehicle's IMU (clockwise-positive yaw).
        self.declare_parameter("yaw_invert", True)    # True if yaw increases clockwise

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

        # for integration / dyaw/dt fallback
        self.last_sync_stamp_sec: Optional[float] = None
        self.last_yaw_for_diff: Optional[float] = None
        self._stamp_mismatch_warned = False

        # ---- pub/sub ----
        wheel_topic = self.get_parameter("wheel_topic").value
        imu_topic = self.get_parameter("imu_topic").value
        odom_topic = self.get_parameter("odom_topic").value

        self.wheel_sub = Subscriber(
            self,
            Vector3Stamped,
            wheel_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.imu_sub = Subscriber(
            self,
            Imu,
            imu_topic,
            qos_profile=qos_profile_sensor_data,
        )

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)

        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.tf_br = TransformBroadcaster(self) if self.publish_tf else None

        queue_size = int(self.get_parameter("sync_queue_size").value)
        slop = float(self.get_parameter("sync_slop_sec").value)
        sync_exact = bool(self.get_parameter("sync_exact").value)
        if sync_exact:
            self.sync = TimeSynchronizer([self.wheel_sub, self.imu_sub], queue_size=queue_size)
        else:
            self.sync = ApproximateTimeSynchronizer(
                [self.wheel_sub, self.imu_sub],
                queue_size=queue_size,
                slop=slop,
                allow_headerless=False,
            )
        self.sync.registerCallback(self.sync_cb)

        self.get_logger().info(f"Subscribed (sync): {wheel_topic} (v=vector.y), {imu_topic} (sensor_msgs/Imu)")
        self.get_logger().info(f"Publishing: {odom_topic}, TF={self.publish_tf}")
        self.get_logger().info("QoS: qos_profile_sensor_data (BEST_EFFORT)")
        if sync_exact:
            self.get_logger().info(f"Sync: exact=True, queue_size={queue_size}")
        else:
            self.get_logger().info(f"Sync: exact=False, queue_size={queue_size}, slop={slop:.3f}s")

    def sync_cb(self, wheel_msg: Vector3Stamped, imu_msg: Imu):
        # 1) yaw from orientation
        q = imu_msg.orientation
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

        # 2) v from wheel
        v_scale = float(self.get_parameter("v_scale").value)
        self.v = float(wheel_msg.vector.y) * v_scale

        # 3) dt from synchronized header.stamp
        if (
            imu_msg.header.stamp.sec != wheel_msg.header.stamp.sec
            or imu_msg.header.stamp.nanosec != wheel_msg.header.stamp.nanosec
        ):
            if not self._stamp_mismatch_warned:
                self.get_logger().warn("IMU/Wheel stamp mismatch; using IMU stamp for dt/odom.")
                self._stamp_mismatch_warned = True
        stamp_sec = stamp_to_sec(imu_msg.header.stamp)
        if self.last_sync_stamp_sec is None:
            self.last_sync_stamp_sec = stamp_sec
            self.last_yaw_for_diff = yaw
            return

        dt = stamp_sec - self.last_sync_stamp_sec
        if dt <= 1e-4:
            return

        # 4) yaw_rate (wz)
        prefer_gyro = bool(self.get_parameter("prefer_gyro_z").value)
        max_wz = float(self.get_parameter("max_wz_abs").value)

        if prefer_gyro:
            wz = float(imu_msg.angular_velocity.z)
            # If gyro looks like 0.0 always, you can set prefer_gyro_z:=False to use dyaw/dt instead.
        else:
            wz = float("nan")

        if not math.isfinite(wz):
            # fallback: dyaw/dt using synchronized dt
            if self.last_yaw_for_diff is None:
                return
            dyaw = shortest_angular_distance(self.last_yaw_for_diff, yaw)
            wz = dyaw / dt

        # clamp
        if max_wz > 0.0 and math.isfinite(wz):
            wz = max(-max_wz, min(max_wz, wz))
        self.wz_est = 0.0 if not math.isfinite(wz) else wz

        # update buffers
        self.last_sync_stamp_sec = stamp_sec
        self.last_yaw_for_diff = yaw

        # integrate pose with synchronized dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt

        odom_frame = self.get_parameter("odom_frame").value
        base_frame = self.get_parameter("base_frame").value

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, self.yaw)

        odom = Odometry()
        odom.header.stamp = imu_msg.header.stamp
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
