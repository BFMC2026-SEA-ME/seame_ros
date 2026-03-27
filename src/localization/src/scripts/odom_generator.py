#!/usr/bin/env python3
from __future__ import annotations

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from message_filters import ApproximateTimeSynchronizer, Subscriber, TimeSynchronizer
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
    """from a to b"""
    return wrap_to_pi(b - a)


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    """Quaternion -> yaw (REP-103 FLU)"""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def lpf_alpha(dt: float, tau: float) -> float:
    """Return alpha for 1st-order LPF: y = y + alpha*(x-y)"""
    if tau <= 1e-9:
        return 1.0
    return max(0.0, min(1.0, dt / (tau + dt)))


# ---------------- Node ----------------
class WheelVImuOdom(Node):
    """
    Inputs:
      /wheel_encoder : geometry_msgs/Vector3Stamped (v = vector.y) [m/s]
      /Imu          : sensor_msgs/Imu (orientation + gyro)         [rad, rad/s]

    Outputs:
      /odom : nav_msgs/Odometry
      TF odom -> base_link (optional)

    Improved:
      - Complementary yaw: integrate gyro yaw + slowly correct with IMU orientation yaw
      - dt guards, v/wz LPF & deadbands, clamps
      - default Approx sync (robust), can switch to exact
    """

    def __init__(self):
        super().__init__("wheel_v_imu_odom")

        # ---- params ----
        self.declare_parameter("wheel_topic", "/wheel_encoder")
        self.declare_parameter("imu_topic", "/Imu")
        self.declare_parameter("odom_topic", "/odom")

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        # TF
        self.declare_parameter("publish_tf", False)

        # Sync
        self.declare_parameter("sync_queue_size", 50)
        self.declare_parameter("sync_slop_sec", 0.03)
        self.declare_parameter("sync_exact", False)  # robust default

        # Alignment / sign
        self.declare_parameter("yaw_offset_rad", 0.0)
        self.declare_parameter("yaw_invert", False)  # 대부분 /Imu가 ROS기준이면 False가 맞음
        self.declare_parameter("yaw_scale", 1.02176)    # wz 스케일 보정 (odom_calibrator로 계산)

        # Scaling / clamps
        self.declare_parameter("v_scale", 0.964915)
        self.declare_parameter("max_v_abs", 5.0)     # m/s (스케일카면 더 작게)
        self.declare_parameter("max_wz_abs", 10.0)   # rad/s
        self.declare_parameter("min_dt", 1e-4)
        self.declare_parameter("max_dt", 0.2)        # drop/lag protection

        # Noise suppression
        self.declare_parameter("v_deadband", 0.01)   # m/s (정지 적분 방지)
        self.declare_parameter("wz_deadband", 0.01)  # rad/s
        self.declare_parameter("v_lpf_tau", 0.10)    # sec
        self.declare_parameter("wz_lpf_tau", 0.05)   # sec

        # Yaw fusion strategy
        self.declare_parameter("use_complementary_yaw", True)
        self.declare_parameter("yaw_correction_tau", 0.5)
        # tau=0.5s -> 20Hz에서 대략 alpha ~ 0.09 정도로 보정 (상황에 맞게 조정)

        # ---- state ----
        self.x = 0.0
        self.y = 0.0

        self.yaw_est: Optional[float] = None
        self.v_f: float = 0.0
        self.wz_f: float = 0.0

        self.last_stamp_sec: Optional[float] = None
        self._stamp_mismatch_warned = False

        # ---- pub/sub ----
        wheel_topic = self.get_parameter("wheel_topic").value
        imu_topic = self.get_parameter("imu_topic").value
        odom_topic = self.get_parameter("odom_topic").value

        self.wheel_sub = Subscriber(self, Vector3Stamped, wheel_topic, qos_profile=qos_profile_sensor_data)
        self.imu_sub = Subscriber(self, Imu, imu_topic, qos_profile=qos_profile_sensor_data)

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
        self.get_logger().info(
            f"Sync: exact={sync_exact}, queue_size={queue_size}, slop={slop:.3f}s" if not sync_exact
            else f"Sync: exact=True, queue_size={queue_size}"
        )

    def sync_cb(self, wheel_msg: Vector3Stamped, imu_msg: Imu):
        # ---- stamps / dt ----
        imu_stamp = imu_msg.header.stamp
        wheel_stamp = wheel_msg.header.stamp
        if (imu_stamp.sec != wheel_stamp.sec) or (imu_stamp.nanosec != wheel_stamp.nanosec):
            if not self._stamp_mismatch_warned:
                self.get_logger().warn("IMU/Wheel stamp mismatch; using IMU stamp for dt/odom.")
                self._stamp_mismatch_warned = True

        stamp_sec = stamp_to_sec(imu_stamp)
        if self.last_stamp_sec is None:
            self.last_stamp_sec = stamp_sec
            # init yaw from measurement
            yaw_meas = self._yaw_meas_from_imu(imu_msg)
            if yaw_meas is not None:
                self.yaw_est = yaw_meas
            return

        dt = stamp_sec - self.last_stamp_sec
        self.last_stamp_sec = stamp_sec

        min_dt = float(self.get_parameter("min_dt").value)
        max_dt = float(self.get_parameter("max_dt").value)
        if dt < min_dt or dt > max_dt:
            # skip integration if dt weird (prevents jumps)
            return

        # ---- measurements ----
        yaw_meas = self._yaw_meas_from_imu(imu_msg)
        wz_meas = float(imu_msg.angular_velocity.z)

        # invert if needed (keep yaw & wz consistent)
        if bool(self.get_parameter("yaw_invert").value):
            if yaw_meas is not None:
                yaw_meas = -yaw_meas
            wz_meas = -wz_meas

        # yaw offset
        yaw_scale = float(self.get_parameter("yaw_scale").value)
        wz_meas *= yaw_scale

        yaw_offset = float(self.get_parameter("yaw_offset_rad").value)
        if yaw_meas is not None:
            yaw_meas = wrap_to_pi(yaw_meas + yaw_offset)

        # clamps
        max_wz = float(self.get_parameter("max_wz_abs").value)
        if max_wz > 0.0:
            wz_meas = max(-max_wz, min(max_wz, wz_meas))

        # ---- v from wheel ----
        v_scale = float(self.get_parameter("v_scale").value)
        v = float(wheel_msg.vector.y) * v_scale

        max_v = float(self.get_parameter("max_v_abs").value)
        if max_v > 0.0:
            v = max(-max_v, min(max_v, v))

        # deadbands
        v_db = float(self.get_parameter("v_deadband").value)
        wz_db = float(self.get_parameter("wz_deadband").value)
        if abs(v) < v_db:
            v = 0.0
        if abs(wz_meas) < wz_db:
            wz_meas = 0.0

        # LPF for v, wz
        a_v = lpf_alpha(dt, float(self.get_parameter("v_lpf_tau").value))
        a_w = lpf_alpha(dt, float(self.get_parameter("wz_lpf_tau").value))
        self.v_f = self.v_f + a_v * (v - self.v_f)
        self.wz_f = self.wz_f + a_w * (wz_meas - self.wz_f)

        # ---- yaw estimation ----
        if self.yaw_est is None:
            # initialize yaw
            if yaw_meas is not None:
                self.yaw_est = yaw_meas
            else:
                self.yaw_est = 0.0

        use_comp = bool(self.get_parameter("use_complementary_yaw").value)
        if use_comp and (yaw_meas is not None):
            # gyro predict
            yaw_pred = wrap_to_pi(self.yaw_est + self.wz_f * dt)
            # correct towards measured yaw
            tau_corr = float(self.get_parameter("yaw_correction_tau").value)
            a_corr = lpf_alpha(dt, tau_corr)  # smaller tau -> stronger correction
            err = shortest_angular_distance(yaw_pred, yaw_meas)
            self.yaw_est = wrap_to_pi(yaw_pred + a_corr * err)
        else:
            # simplest: trust yaw_meas if available, else integrate gyro
            if yaw_meas is not None:
                self.yaw_est = yaw_meas
            else:
                self.yaw_est = wrap_to_pi(self.yaw_est + self.wz_f * dt)

        # ---- integrate pose ----
        # 2D kinematics with heading yaw_est
        self.x += self.v_f * math.cos(self.yaw_est) * dt
        self.y += self.v_f * math.sin(self.yaw_est) * dt

        # ---- publish odom ----
        odom_frame = self.get_parameter("odom_frame").value
        base_frame = self.get_parameter("base_frame").value

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, self.yaw_est)

        odom = Odometry()
        odom.header.stamp = imu_stamp
        odom.header.frame_id = odom_frame
        odom.child_frame_id = base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = float(self.v_f)
        odom.twist.twist.angular.z = float(self.wz_f)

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

    def _yaw_meas_from_imu(self, imu_msg: Imu) -> Optional[float]:
        q = imu_msg.orientation
        qnorm = abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w)
        if qnorm < 1e-6:
            return None
        return wrap_to_pi(yaw_from_quat(q.x, q.y, q.z, q.w))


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
