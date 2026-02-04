#!/usr/bin/env python3
from __future__ import annotations

import math
import numpy as np

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


# =========================
# CONFIG (너 값 그대로 반영)
# =========================
ODOM_TOPIC = "/ov_msckf/odomimu"

# OpenVINS odomimu: header.frame_id = "global"
PARENT_FRAME = "global"

# 우리가 최종적으로 만들 child 프레임
CHILD_FRAME = "base_link"

# (RealSense tf_static 기반) camera_link -> camera_imu_frame
# camera_link -> camera_gyro_frame translation = (-0.01602, -0.03022, 0.0074)
# gyro_frame -> imu_frame is identity, so camera_link -> camera_imu_frame도 동일하다고 보면 됨
T_CAMLINK_IMU = np.array([-0.016019999980926514,
                          -0.030220000073313713,
                           0.007400000002235174], dtype=float)
Q_CAMLINK_IMU = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)  # xyzw (identity)

# (URDF 기반) base_link -> camera_link
T_BASE_CAMLINK = np.array([0.07, 0.0, 0.2742], dtype=float)
RPY_BASE_CAMLINK = np.array([-0.0604, 1.149, 1.514], dtype=float)  # rad
# =========================


def quat_mul(q1, q2):
    # q = [x,y,z,w]
    x1,y1,z1,w1 = q1
    x2,y2,z2,w2 = q2
    return np.array([
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2
    ], dtype=float)


def quat_conj(q):
    x,y,z,w = q
    return np.array([-x,-y,-z,w], dtype=float)


def quat_to_R(q):
    x,y,z,w = q
    # normalize
    n = math.sqrt(x*x+y*y+z*z+w*w)
    if n < 1e-12:
        return np.eye(3)
    x,y,z,w = x/n, y/n, z/n, w/n
    xx,yy,zz = x*x, y*y, z*z
    xy,xz,yz = x*y, x*z, y*z
    wx,wy,wz = w*x, w*y, w*z
    return np.array([
        [1-2*(yy+zz),   2*(xy-wz),   2*(xz+wy)],
        [  2*(xy+wz), 1-2*(xx+zz),   2*(yz-wx)],
        [  2*(xz-wy),   2*(yz+wx), 1-2*(xx+yy)]
    ], dtype=float)


def R_to_quat(R):
    # returns [x,y,z,w]
    tr = float(np.trace(R))
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (R[2,1] - R[1,2]) / S
        y = (R[0,2] - R[2,0]) / S
        z = (R[1,0] - R[0,1]) / S
    else:
        if (R[0,0] > R[1,1]) and (R[0,0] > R[2,2]):
            S = math.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
            w = (R[2,1] - R[1,2]) / S
            x = 0.25 * S
            y = (R[0,1] + R[1,0]) / S
            z = (R[0,2] + R[2,0]) / S
        elif R[1,1] > R[2,2]:
            S = math.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
            w = (R[0,2] - R[2,0]) / S
            x = (R[0,1] + R[1,0]) / S
            y = 0.25 * S
            z = (R[1,2] + R[2,1]) / S
        else:
            S = math.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
            w = (R[1,0] - R[0,1]) / S
            x = (R[0,2] + R[2,0]) / S
            y = (R[1,2] + R[2,1]) / S
            z = 0.25 * S

    q = np.array([x,y,z,w], dtype=float)
    # normalize
    n = np.linalg.norm(q)
    if n > 1e-12:
        q /= n
    return q


def rpy_to_quat(roll, pitch, yaw):
    cr = math.cos(roll*0.5); sr = math.sin(roll*0.5)
    cp = math.cos(pitch*0.5); sp = math.sin(pitch*0.5)
    cy = math.cos(yaw*0.5); sy = math.sin(yaw*0.5)
    # xyz (roll,pitch,yaw)
    w = cr*cp*cy + sr*sp*sy
    x = sr*cp*cy - cr*sp*sy
    y = cr*sp*cy + sr*cp*sy
    z = cr*cp*sy - sr*sp*cy
    return np.array([x,y,z,w], dtype=float)


def compose(Ta, qa, Tb, qb):
    """(Ta,qa) ∘ (Tb,qb)"""
    Ra = quat_to_R(qa)
    Rb = quat_to_R(qb)
    T = Ta + Ra @ Tb
    R = Ra @ Rb
    q = R_to_quat(R)
    return T, q


def invert(T, q):
    R = quat_to_R(q)
    Rinv = R.T
    Tinv = -Rinv @ T
    qinv = quat_conj(q)
    return Tinv, qinv


class OvToBaseTF(Node):
    def __init__(self):
        super().__init__("ov_odomimu_to_base_tf")
        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(Odometry, ODOM_TOPIC, self.cb, 50)

        # precompute fixed transforms
        # base->camlink
        q_base_cam = rpy_to_quat(*RPY_BASE_CAMLINK)
        self.T_base_cam = T_BASE_CAMLINK
        self.q_base_cam = q_base_cam

        # camlink->imu(frame)
        self.T_cam_imu = T_CAMLINK_IMU
        self.q_cam_imu = Q_CAMLINK_IMU

        # imu->camlink (inverse)
        self.T_imu_cam, self.q_imu_cam = invert(self.T_cam_imu, self.q_cam_imu)
        # camlink->base (inverse)
        self.T_cam_base, self.q_cam_base = invert(self.T_base_cam, self.q_base_cam)

        self.get_logger().info(f"Sub {ODOM_TOPIC}, publish TF {PARENT_FRAME} -> {CHILD_FRAME}")

    def cb(self, msg: Odometry):
        # OpenVINS gives: global -> imu  (we treat VIO child 'imu' as camera_imu_frame body)
        T_g_imu = np.array([msg.pose.pose.position.x,
                            msg.pose.pose.position.y,
                            msg.pose.pose.position.z], dtype=float)
        q_g_imu = np.array([msg.pose.pose.orientation.x,
                            msg.pose.pose.orientation.y,
                            msg.pose.pose.orientation.z,
                            msg.pose.pose.orientation.w], dtype=float)

        # global->base = (global->imu) ∘ (imu->camlink) ∘ (camlink->base)
        T_g_camlink, q_g_camlink = compose(T_g_imu, q_g_imu, self.T_imu_cam, self.q_imu_cam)
        T_g_base,   q_g_base   = compose(T_g_camlink, q_g_camlink, self.T_cam_base, self.q_cam_base)

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = PARENT_FRAME
        t.child_frame_id = CHILD_FRAME
        t.transform.translation.x = float(T_g_base[0])
        t.transform.translation.y = float(T_g_base[1])
        t.transform.translation.z = float(T_g_base[2])
        t.transform.rotation.x = float(q_g_base[0])
        t.transform.rotation.y = float(q_g_base[1])
        t.transform.rotation.z = float(q_g_base[2])
        t.transform.rotation.w = float(q_g_base[3])

        self.br.sendTransform(t)


def main():
    rclpy.init()
    node = OvToBaseTF()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
