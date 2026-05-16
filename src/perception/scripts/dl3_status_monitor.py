#!/usr/bin/env python3

import math
from dataclasses import dataclass
from typing import Optional

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2


@dataclass
class TopicStats:
    count: int = 0
    last_report_count: int = 0
    last_report_time: Optional[object] = None
    last_stamp: Optional[object] = None
    last_receive_time: Optional[object] = None
    hz: float = 0.0

    def update(self, now, stamp=None):
        self.count += 1
        self.last_receive_time = now
        if stamp is not None and (stamp.sec != 0 or stamp.nanosec != 0):
            self.last_stamp = stamp
        else:
            self.last_stamp = None

    def refresh_hz(self, now):
        if self.last_report_time is None:
            self.last_report_time = now
            self.last_report_count = self.count
            self.hz = 0.0
            return

        dt = (now - self.last_report_time).nanoseconds * 1e-9
        if dt > 1e-6:
            self.hz = (self.count - self.last_report_count) / dt
        self.last_report_time = now
        self.last_report_count = self.count

    def age(self, node: Node) -> Optional[float]:
        if self.last_receive_time is None:
            return None
        if self.last_stamp is None:
            return (node.get_clock().now() - self.last_receive_time).nanoseconds * 1e-9
        stamp_time = Time.from_msg(self.last_stamp)
        return (node.get_clock().now() - stamp_time).nanoseconds * 1e-9


class Dl3StatusMonitor(Node):
    def __init__(self):
        super().__init__("dl3_status_monitor")

        self.status_period = float(self.declare_parameter("status_period", 1.0).value)
        self.perception_max_age = float(self.declare_parameter("perception_max_age", 0.30).value)
        self.pose_max_age = float(self.declare_parameter("pose_max_age", 0.25).value)
        self.path_max_age = float(self.declare_parameter("path_max_age", 1.20).value)
        self.control_max_age = float(self.declare_parameter("control_max_age", 0.25).value)

        self.lane = TopicStats()
        self.stopline = TopicStats()
        self.imu = TopicStats()
        self.wheel_twist = TopicStats()
        self.odom = TopicStats()
        self.global_pose = TopicStats()
        self.path = TopicStats()
        self.cmd = TopicStats()
        self.map = TopicStats()

        self.lane_points = 0
        self.stopline_points = 0
        self.odom_xy_yaw = None
        self.global_xy_yaw = None
        self.path_size = 0
        self.cmd_speed = 0.0
        self.cmd_steer = 0.0
        self.map_summary = ""

        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._status_subs = [
            self.create_subscription(PointCloud2, "/lane_points_base", self._on_lane, sensor_qos),
            self.create_subscription(PointCloud2, "/stopline_points_base", self._on_stopline, sensor_qos),
            self.create_subscription(Imu, "/Imu", self._on_imu, sensor_qos),
            self.create_subscription(TwistWithCovarianceStamped, "/wheel_twist", self._on_wheel_twist, sensor_qos),
            self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, sensor_qos),
            self.create_subscription(PoseStamped, "/global_pose", self._on_global_pose, sensor_qos),
            self.create_subscription(Path, "/control_path", self._on_path, 10),
            self.create_subscription(AckermannDriveStamped, "/ackermann_cmd", self._on_cmd, 10),
            self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos),
        ]

        self.create_timer(self.status_period, self._publish_status)

    def _on_lane(self, msg: PointCloud2):
        self.lane.update(self.get_clock().now(), msg.header.stamp)
        self.lane_points = int(msg.width * msg.height)

    def _on_stopline(self, msg: PointCloud2):
        self.stopline.update(self.get_clock().now(), msg.header.stamp)
        self.stopline_points = int(msg.width * msg.height)

    def _on_imu(self, msg: Imu):
        self.imu.update(self.get_clock().now(), msg.header.stamp)

    def _on_wheel_twist(self, msg: TwistWithCovarianceStamped):
        self.wheel_twist.update(self.get_clock().now(), msg.header.stamp)

    def _on_odom(self, msg: Odometry):
        self.odom.update(self.get_clock().now(), msg.header.stamp)
        pose = msg.pose.pose
        self.odom_xy_yaw = (
            pose.position.x,
            pose.position.y,
            self._yaw_from_quat(pose.orientation),
        )

    def _on_global_pose(self, msg: PoseStamped):
        self.global_pose.update(self.get_clock().now(), msg.header.stamp)
        self.global_xy_yaw = (
            msg.pose.position.x,
            msg.pose.position.y,
            self._yaw_from_quat(msg.pose.orientation),
        )

    def _on_path(self, msg: Path):
        self.path.update(self.get_clock().now(), msg.header.stamp)
        self.path_size = len(msg.poses)

    def _on_cmd(self, msg: AckermannDriveStamped):
        self.cmd.update(self.get_clock().now(), msg.header.stamp)
        self.cmd_speed = float(msg.drive.speed)
        self.cmd_steer = float(msg.drive.steering_angle)

    def _on_map(self, msg: OccupancyGrid):
        self.map.update(self.get_clock().now(), msg.header.stamp)
        self.map_summary = (
            f"{msg.info.width}x{msg.info.height} res={msg.info.resolution:.4f} "
            f"frame={msg.header.frame_id}"
        )

    def _publish_status(self):
        now = self.get_clock().now()
        for stats in (
            self.lane,
            self.stopline,
            self.imu,
            self.wheel_twist,
            self.odom,
            self.global_pose,
            self.path,
            self.cmd,
            self.map,
        ):
            stats.refresh_hz(now)

        map_state = "정상" if self.map.count > 0 else "대기"
        self.get_logger().info(
            f"[map_making] 지도 {map_state} | "
            f"map={self.map_summary if self.map_summary else '대기'}"
        )
        perception_state = self._combined_state(
                (self.lane, self.perception_max_age),
                (self.stopline, self.perception_max_age),
        )
        self.get_logger().info(
            f"[bisenet_trt_projector] 인지 {perception_state} | "
            f"차선={self._topic_text(self.lane)} {self.lane_points}점 | "
            f"정지선={self._topic_text(self.stopline)} {self.stopline_points}점"
        )
        ekf_input_state = self._combined_state(
                (self.imu, self.pose_max_age),
                (self.wheel_twist, self.pose_max_age),
        )
        self.get_logger().info(
            f"[ekf_node] 입력 {ekf_input_state} | "
            f"imu={self._topic_text(self.imu)} | "
            f"wheel_twist={self._topic_text(self.wheel_twist)}"
        )
        self.get_logger().info(
            f"[ekf_node] 오도메트리 {self._state(self.odom, self.pose_max_age)} | "
            f"odometry={self._topic_text(self.odom)}{self._pose_text(self.odom_xy_yaw)}"
        )
        self.get_logger().info(
            f"[LanePFLocalizer] 위치 {self._state(self.global_pose, self.pose_max_age)} | "
            f"global_pose={self._topic_text(self.global_pose)}{self._pose_text(self.global_xy_yaw)}"
        )
        self.get_logger().info(
            f"[global_planning_node] 경로 {self._state(self.path, self.path_max_age)} | "
            f"control_path={self._topic_text(self.path)} poses={self.path_size}"
        )
        self.get_logger().info(
            f"[global_control_node] 제어 {self._state(self.cmd, self.control_max_age)} | "
            f"ackermann={self._topic_text(self.cmd)} "
            f"speed={self.cmd_speed:.2f} steer={self.cmd_steer:.3f}"
        )

    def _state(self, stats: TopicStats, max_age: float) -> str:
        age = stats.age(self)
        if age is None:
            return "대기"
        if age > max_age:
            return "지연"
        return "정상"

    def _combined_state(self, *items) -> str:
        states = [self._state(stats, max_age) for stats, max_age in items]
        if any(state == "대기" for state in states):
            return "대기"
        if any(state == "지연" for state in states):
            return "지연"
        return "정상"

    def _topic_text(self, stats: TopicStats) -> str:
        age = stats.age(self)
        if age is None:
            return "대기"
        return f"{stats.hz:.1f}Hz age={age:.2f}s"

    @staticmethod
    def _pose_text(xy_yaw) -> str:
        if xy_yaw is None:
            return ""
        x, y, yaw = xy_yaw
        return f" x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.1f}deg"

    @staticmethod
    def _yaw_from_quat(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = Dl3StatusMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
