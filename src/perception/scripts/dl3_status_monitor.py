#!/usr/bin/env python3

import json
import math
from collections import Counter
from dataclasses import dataclass
from typing import Optional

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, PointCloud2
from std_msgs.msg import Bool, Int32, Int8, Int8MultiArray, String

try:
    from seame_msgs.msg import LongitudinalCommand, ObstacleState, ZoneStates
except ImportError:  # pragma: no cover - keeps the monitor usable before interfaces are built.
    LongitudinalCommand = None
    ObstacleState = None
    ZoneStates = None

try:
    from vision_msgs.msg import Detection3DArray
except ImportError:  # pragma: no cover
    Detection3DArray = None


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
        self.node_check_enabled = bool(self.declare_parameter("node_check_enabled", True).value)
        self.verbose = bool(self.declare_parameter("verbose", False).value)
        self.monitor_sensor_topics = bool(
            self.declare_parameter("monitor_sensor_topics", False).value
        )
        self.sensor_max_age = float(self.declare_parameter("sensor_max_age", 0.50).value)
        self.perception_max_age = float(self.declare_parameter("perception_max_age", 0.30).value)
        self.pose_max_age = float(self.declare_parameter("pose_max_age", 0.25).value)
        self.path_max_age = float(self.declare_parameter("path_max_age", 1.20).value)
        self.control_max_age = float(self.declare_parameter("control_max_age", 0.25).value)
        self.object_max_age = float(self.declare_parameter("object_max_age", 1.00).value)
        self.lane_min_points_warn = int(self.declare_parameter("lane_min_points_warn", 5).value)
        self.path_min_poses_warn = int(self.declare_parameter("path_min_poses_warn", 2).value)

        self.rgb = TopicStats()
        self.rgb_compressed = TopicStats()
        self.depth = TopicStats()
        self.camera_info = TopicStats()
        self.lane = TopicStats()
        self.stopline = TopicStats()
        self.centerline = TopicStats()
        self.imu = TopicStats()
        self.wheel_twist = TopicStats()
        self.odom = TopicStats()
        self.global_pose = TopicStats()
        self.control_path = TopicStats()
        self.global_path = TopicStats()
        self.cmd = TopicStats()
        self.map = TopicStats()
        self.zone_states = TopicStats()
        self.yolo_detections = TopicStats()
        self.locked_obstacle = TopicStats()
        self.longitudinal_cmd = TopicStats()
        self.parking_longitudinal_cmd = TopicStats()
        self.traffic_raw = TopicStats()
        self.traffic_nearest = TopicStats()
        self.roi_event = TopicStats()
        self.parking_sign = TopicStats()
        self.parking_target_slot = TopicStats()
        self.parking_slot_occupancy = TopicStats()
        self.parking_pause = TopicStats()
        self.parking_mode_enter = TopicStats()
        self.parking_mode_exit = TopicStats()
        self.parking_maneuver_active = TopicStats()
        self.parking_succeeded = TopicStats()
        self.parking_legacy_cmd = TopicStats()

        self.rgb_size = ""
        self.rgb_compressed_bytes = 0
        self.depth_size = ""
        self.camera_info_size = ""
        self.lane_points = 0
        self.stopline_points = 0
        self.centerline_points = 0
        self.odom_xy_yaw = None
        self.global_xy_yaw = None
        self.control_path_size = 0
        self.global_path_size = 0
        self.cmd_speed = 0.0
        self.cmd_steer = 0.0
        self.map_summary = ""
        self.zone_summary = ""
        self.yolo_count = 0
        self.yolo_classes = ""
        self.locked_summary = ""
        self.longitudinal_summary = ""
        self.parking_longitudinal_summary = ""
        self.traffic_raw_summary = ""
        self.traffic_nearest_color = -1
        self.roi_event_summary = ""
        self.parking_sign_value = None
        self.parking_target_slot_value = None
        self.parking_slot_occupancy_summary = ""
        self.parking_pause_value = None
        self.parking_mode_enter_value = None
        self.parking_mode_exit_value = None
        self.parking_maneuver_active_value = None
        self.parking_succeeded_value = None
        self.parking_legacy_summary = ""

        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        low_latency_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._status_subs = []
        if self.monitor_sensor_topics:
            self._status_subs.extend([
                self.create_subscription(Image, "/d455f/d455f/color/image_raw", self._on_rgb, sensor_qos),
                self.create_subscription(
                    CompressedImage,
                    "/d455f/d455f/color/image_raw/compressed",
                    self._on_rgb_compressed,
                    sensor_qos,
                ),
                self.create_subscription(
                    Image,
                    "/d455f/d455f/aligned_depth_to_color/image_raw",
                    self._on_depth,
                    sensor_qos,
                ),
                self.create_subscription(
                    CameraInfo,
                    "/d455f/d455f/color/camera_info",
                    self._on_camera_info,
                    sensor_qos,
                ),
            ])

        self._status_subs.extend([
            self.create_subscription(PointCloud2, "/lane_points_base", self._on_lane, sensor_qos),
            self.create_subscription(PointCloud2, "/stopline_points_base", self._on_stopline, sensor_qos),
            self.create_subscription(PointCloud2, "/center_line_points", self._on_centerline, sensor_qos),
            self.create_subscription(Imu, "/Imu", self._on_imu, sensor_qos),
            self.create_subscription(TwistWithCovarianceStamped, "/wheel_twist", self._on_wheel_twist, sensor_qos),
            self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, sensor_qos),
            self.create_subscription(PoseStamped, "/global_pose", self._on_global_pose, low_latency_qos),
            self.create_subscription(Path, "/control_path", self._on_control_path, reliable_qos),
            self.create_subscription(Path, "/global_path", self._on_global_path, reliable_qos),
            self.create_subscription(AckermannDriveStamped, "/ackermann_cmd", self._on_cmd, low_latency_qos),
            self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos),
            self.create_subscription(String, "/traffic_color", self._on_traffic_raw, low_latency_qos),
            self.create_subscription(Int32, "/traffic_color_nearest", self._on_traffic_nearest, low_latency_qos),
            self.create_subscription(String, "/obstacle_roi/event_xy", self._on_roi_event, low_latency_qos),
            self.create_subscription(Bool, "/parking/sign", self._on_parking_sign, latched_qos),
            self.create_subscription(Int8, "/parking/target_slot", self._on_parking_target_slot, latched_qos),
            self.create_subscription(
                Int8MultiArray,
                "/parking/slot_occupancy",
                self._on_parking_slot_occupancy,
                reliable_qos,
            ),
            self.create_subscription(Bool, "/parking/control_pause", self._on_parking_pause, reliable_qos),
            self.create_subscription(Bool, "/parking/mode_enter", self._on_parking_mode_enter, latched_qos),
            self.create_subscription(Bool, "/parking/mode_exit", self._on_parking_mode_exit, latched_qos),
            self.create_subscription(
                Bool,
                "/parking/maneuver_active",
                self._on_parking_maneuver_active,
                reliable_qos,
            ),
            self.create_subscription(Bool, "/parking/succeeded", self._on_parking_succeeded, reliable_qos),
            self.create_subscription(String, "/parking/legacy_command", self._on_parking_legacy_cmd, reliable_qos),
        ])
        if Detection3DArray is not None:
            self._status_subs.append(
                self.create_subscription(
                    Detection3DArray,
                    "/yolo/detections",
                    self._on_yolo_detections,
                    low_latency_qos,
                )
            )
        if LongitudinalCommand is not None:
            self._status_subs.extend([
                self.create_subscription(
                    LongitudinalCommand,
                    "/longitudinal_cmd",
                    self._on_longitudinal_cmd,
                    low_latency_qos,
                ),
                self.create_subscription(
                    LongitudinalCommand,
                    "/longitudinal_cmd/parking",
                    self._on_parking_longitudinal_cmd,
                    low_latency_qos,
                ),
            ])
        if ObstacleState is not None:
            self._status_subs.append(
                self.create_subscription(
                    ObstacleState,
                    "/planning/locked_obstacle_state",
                    self._on_locked_obstacle,
                    reliable_qos,
                )
            )
        if ZoneStates is not None:
            self._status_subs.append(
                self.create_subscription(ZoneStates, "/zone_states", self._on_zone_states, reliable_qos)
            )

        self.create_timer(self.status_period, self._publish_status)

    def _on_rgb(self, msg: Image):
        self.rgb.update(self.get_clock().now(), msg.header.stamp)
        self.rgb_size = f"{msg.width}x{msg.height} {msg.encoding}"

    def _on_rgb_compressed(self, msg: CompressedImage):
        self.rgb_compressed.update(self.get_clock().now(), msg.header.stamp)
        self.rgb_compressed_bytes = len(msg.data)

    def _on_depth(self, msg: Image):
        self.depth.update(self.get_clock().now(), msg.header.stamp)
        self.depth_size = f"{msg.width}x{msg.height} {msg.encoding}"

    def _on_camera_info(self, msg: CameraInfo):
        self.camera_info.update(self.get_clock().now(), msg.header.stamp)
        self.camera_info_size = f"{msg.width}x{msg.height}"

    def _on_lane(self, msg: PointCloud2):
        self.lane.update(self.get_clock().now(), msg.header.stamp)
        self.lane_points = int(msg.width * msg.height)

    def _on_stopline(self, msg: PointCloud2):
        self.stopline.update(self.get_clock().now(), msg.header.stamp)
        self.stopline_points = int(msg.width * msg.height)

    def _on_centerline(self, msg: PointCloud2):
        self.centerline.update(self.get_clock().now(), msg.header.stamp)
        self.centerline_points = int(msg.width * msg.height)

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

    def _on_control_path(self, msg: Path):
        self.control_path.update(self.get_clock().now(), msg.header.stamp)
        self.control_path_size = len(msg.poses)

    def _on_global_path(self, msg: Path):
        self.global_path.update(self.get_clock().now(), msg.header.stamp)
        self.global_path_size = len(msg.poses)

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

    def _on_zone_states(self, msg):
        self.zone_states.update(self.get_clock().now(), msg.header.stamp)
        active = []
        for label, field in (
            ("lane", "in_lane_change_zone"),
            ("highway", "in_highway_zone"),
            ("tunnel", "in_tunnel_zone"),
            ("fog", "in_fog_zone"),
            ("ramp", "in_ramp_zone"),
            ("crosswalk", "in_crosswalk_zone"),
            ("parking", "in_parking_zone"),
        ):
            if bool(getattr(msg, field, False)):
                active.append(label)
        self.zone_summary = ",".join(active) if active else "none"

    def _on_yolo_detections(self, msg):
        self.yolo_detections.update(self.get_clock().now(), msg.header.stamp)
        self.yolo_count = len(msg.detections)
        counts = Counter()
        for det in msg.detections:
            if det.results:
                hyp = det.results[0].hypothesis
                counts[str(hyp.class_id)] += 1
        self.yolo_classes = ",".join(f"{k}:{v}" for k, v in sorted(counts.items())) if counts else "-"

    def _on_locked_obstacle(self, msg):
        self.locked_obstacle.update(self.get_clock().now(), msg.header.stamp)
        self.locked_summary = (
            f"id={int(msg.track_id)} cls={int(msg.class_id)} "
            f"conf={float(msg.confidence):.2f} s={float(msg.s_obs):.2f} d={float(msg.d_obs):.2f} "
            f"confirmed={int(bool(msg.confirmed))}"
        )

    def _on_longitudinal_cmd(self, msg):
        self.longitudinal_cmd.update(self.get_clock().now(), msg.header.stamp)
        self.longitudinal_summary = self._longitudinal_text(msg)

    def _on_parking_longitudinal_cmd(self, msg):
        self.parking_longitudinal_cmd.update(self.get_clock().now(), msg.header.stamp)
        self.parking_longitudinal_summary = self._longitudinal_text(msg)

    def _on_traffic_raw(self, msg: String):
        self.traffic_raw.update(self.get_clock().now())
        self.traffic_raw_summary = self._shorten(msg.data)

    def _on_traffic_nearest(self, msg: Int32):
        self.traffic_nearest.update(self.get_clock().now())
        self.traffic_nearest_color = int(msg.data)

    def _on_roi_event(self, msg: String):
        self.roi_event.update(self.get_clock().now())
        self.roi_event_summary = self._shorten(msg.data)

    def _on_parking_sign(self, msg: Bool):
        self.parking_sign.update(self.get_clock().now())
        self.parking_sign_value = bool(msg.data)

    def _on_parking_target_slot(self, msg: Int8):
        self.parking_target_slot.update(self.get_clock().now())
        self.parking_target_slot_value = int(msg.data)

    def _on_parking_slot_occupancy(self, msg: Int8MultiArray):
        self.parking_slot_occupancy.update(self.get_clock().now())
        values = [int(v) for v in msg.data]
        occupied = [str(i + 1) for i, v in enumerate(values) if v > 0]
        free = [str(i + 1) for i, v in enumerate(values) if v == 0]
        self.parking_slot_occupancy_summary = (
            f"occ={','.join(occupied) if occupied else '-'} "
            f"free={','.join(free) if free else '-'}"
        )

    def _on_parking_pause(self, msg: Bool):
        self.parking_pause.update(self.get_clock().now())
        self.parking_pause_value = bool(msg.data)

    def _on_parking_mode_enter(self, msg: Bool):
        self.parking_mode_enter.update(self.get_clock().now())
        self.parking_mode_enter_value = bool(msg.data)

    def _on_parking_mode_exit(self, msg: Bool):
        self.parking_mode_exit.update(self.get_clock().now())
        self.parking_mode_exit_value = bool(msg.data)

    def _on_parking_maneuver_active(self, msg: Bool):
        self.parking_maneuver_active.update(self.get_clock().now())
        self.parking_maneuver_active_value = bool(msg.data)

    def _on_parking_succeeded(self, msg: Bool):
        self.parking_succeeded.update(self.get_clock().now())
        self.parking_succeeded_value = bool(msg.data)

    def _on_parking_legacy_cmd(self, msg: String):
        self.parking_legacy_cmd.update(self.get_clock().now())
        self.parking_legacy_summary = self._legacy_cmd_text(msg.data)

    def _publish_status(self):
        now = self.get_clock().now()
        for stats in (
            self.rgb,
            self.rgb_compressed,
            self.depth,
            self.camera_info,
            self.lane,
            self.stopline,
            self.centerline,
            self.imu,
            self.wheel_twist,
            self.odom,
            self.global_pose,
            self.control_path,
            self.global_path,
            self.cmd,
            self.map,
            self.zone_states,
            self.yolo_detections,
            self.locked_obstacle,
            self.longitudinal_cmd,
            self.parking_longitudinal_cmd,
            self.traffic_raw,
            self.traffic_nearest,
            self.roi_event,
            self.parking_sign,
            self.parking_target_slot,
            self.parking_slot_occupancy,
            self.parking_pause,
            self.parking_mode_enter,
            self.parking_mode_exit,
            self.parking_maneuver_active,
            self.parking_succeeded,
            self.parking_legacy_cmd,
        ):
            stats.refresh_hz(now)

        camera_state = (
            self._combined_state(
                (self.rgb, self.sensor_max_age),
                (self.depth, self.sensor_max_age),
                (self.camera_info, self.sensor_max_age),
            )
            if self.monitor_sensor_topics else "미감시"
        )
        perception_state = self._combined_state(
            (self.lane, self.perception_max_age),
        )
        ekf_input_state = self._combined_state(
            (self.imu, self.pose_max_age),
            (self.wheel_twist, self.pose_max_age),
        )
        odom_state = self._state(self.odom, self.pose_max_age)
        pose_state = self._state(self.global_pose, self.pose_max_age)
        path_state = self._state(self.control_path, self.path_max_age)
        control_state = self._state(self.cmd, self.control_max_age)
        map_state = "정상" if self.map.count > 0 else "대기"
        node_state = self._node_state() if self.node_check_enabled else "정상"
        drive_inputs = [
            node_state,
            map_state,
            perception_state,
            ekf_input_state,
            odom_state,
            pose_state,
            path_state,
            control_state,
        ]
        if self.monitor_sensor_topics:
            drive_inputs.append(camera_state)
        drive_state = self._worst_state(*drive_inputs)
        yolo_state = self._state(self.yolo_detections, self.object_max_age)
        roi_state = self._state(self.longitudinal_cmd, self.object_max_age)
        obstacle_state = self._worst_state(yolo_state, roi_state)
        drive_issue = self._drive_issue_text(
            node_state=node_state,
            map_state=map_state,
            camera_state=camera_state,
            perception_state=perception_state,
            ekf_input_state=ekf_input_state,
            odom_state=odom_state,
            pose_state=pose_state,
            path_state=path_state,
            control_state=control_state,
        )
        obstacle_issue = self._obstacle_issue_text(yolo_state, roi_state)
        if drive_state == "정상" and drive_issue:
            drive_state = "주의"
        if obstacle_state == "정상" and obstacle_issue:
            obstacle_state = "주의"

        self.get_logger().info(
            f"[주행상태] {drive_state} | "
            f"pose={self._topic_text(self.global_pose)}{self._pose_text(self.global_xy_yaw)} | "
            f"odom={self._topic_text(self.odom)} | "
            f"path={self.control_path_size}poses {self._topic_text(self.control_path)} | "
            f"cmd={self._topic_text(self.cmd)} speed={self.cmd_speed:.1f} steer={self.cmd_steer:.3f} | "
            f"zone={self.zone_summary or '-'}"
            f"{' | 문제=' + drive_issue if drive_issue else ''}"
        )
        camera_text = (
            f"camera={camera_state} rgb={self._topic_text(self.rgb)} depth={self._topic_text(self.depth)}"
            if self.monitor_sensor_topics else
            "camera=미감시(부하방지)"
        )
        self.get_logger().info(
            f"[차선인지] {perception_state} | "
            f"{camera_text} | "
            f"lane={self.lane_points}점 {self._topic_text(self.lane)} | "
            f"stopline={self.stopline_points}점 {self._topic_text(self.stopline, optional=True)} | "
            f"centerline={self.centerline_points}점 {self._topic_text(self.centerline, optional=True)}"
        )
        self.get_logger().info(
            f"[장애물인지] {obstacle_state} | "
            f"YOLO={self._topic_text(self.yolo_detections)} 감지={self.yolo_count}개 classes={self.yolo_classes or '-'} | "
            f"ROI={self._topic_text(self.longitudinal_cmd)} {self.longitudinal_summary or '-'} | "
            f"locked={self._topic_text(self.locked_obstacle, optional=True)} {self.locked_summary or '-'} | "
            f"event={self._topic_text(self.roi_event, optional=True)} {self.roi_event_summary or '-'}"
            f"{' | 문제=' + obstacle_issue if obstacle_issue else ''}"
        )
        if self._has_signal_or_parking_activity():
            self.get_logger().info(
                f"[신호/주차] "
                f"traffic={self._topic_text(self.traffic_nearest, optional=True)} {self._traffic_color_text(self.traffic_nearest_color)} | "
                f"sign={self._value_text(self.parking_sign, self.parking_sign_value, optional=True)} | "
                f"target_slot={self._value_text(self.parking_target_slot, self.parking_target_slot_value, optional=True)} | "
                f"pause={self._value_text(self.parking_pause, self.parking_pause_value, optional=True)} | "
                f"maneuver={self._value_text(self.parking_maneuver_active, self.parking_maneuver_active_value, optional=True)}"
            )
        if self.verbose:
            self.get_logger().info(
                f"[상세] map={map_state} {self.map_summary or '-'} | "
                f"ekf_input={ekf_input_state} imu={self._topic_text(self.imu)} wheel={self._topic_text(self.wheel_twist)} | "
                f"global_path={self.global_path_size}poses {self._topic_text(self.global_path, optional=True)} | "
                f"slots={self._topic_text(self.parking_slot_occupancy, optional=True)} {self.parking_slot_occupancy_summary or '-'} | "
                f"parking_long={self._topic_text(self.parking_longitudinal_cmd, optional=True)} {self.parking_longitudinal_summary or '-'} | "
                f"legacy={self._topic_text(self.parking_legacy_cmd, optional=True)} {self.parking_legacy_summary or '-'}"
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

    @staticmethod
    def _worst_state(*states: str) -> str:
        if any(state == "대기" for state in states):
            return "대기"
        if any(state == "지연" for state in states):
            return "지연"
        return "정상"

    def _node_state(self) -> str:
        return "정상" if not self._missing_node_names() else "대기"

    def _node_issue_text(self) -> str:
        missing = self._missing_node_names()
        if not missing:
            return ""
        return "미실행노드=" + ",".join(missing)

    def _drive_issue_text(
        self,
        *,
        node_state: str,
        map_state: str,
        camera_state: str,
        perception_state: str,
        ekf_input_state: str,
        odom_state: str,
        pose_state: str,
        path_state: str,
        control_state: str,
    ) -> str:
        issues = []
        if self.node_check_enabled and node_state != "정상":
            issues.append(self._node_issue_text())
        if map_state != "정상":
            issues.append("지도 미수신")
        if self.monitor_sensor_topics and camera_state != "정상":
            issues.extend(self._topic_issues([
                ("RGB", self.rgb, self.sensor_max_age),
                ("Depth", self.depth, self.sensor_max_age),
                ("CameraInfo", self.camera_info, self.sensor_max_age),
            ]))
        if perception_state != "정상":
            issues.extend(self._topic_issues([
                ("차선포인트", self.lane, self.perception_max_age),
            ]))
        elif self.lane_points < self.lane_min_points_warn:
            issues.append(f"차선포인트 부족({self.lane_points}점)")
        if ekf_input_state != "정상":
            issues.extend(self._topic_issues([
                ("IMU", self.imu, self.pose_max_age),
                ("wheel_twist", self.wheel_twist, self.pose_max_age),
            ]))
        if odom_state != "정상":
            issues.extend(self._topic_issues([("odom", self.odom, self.pose_max_age)]))
        if pose_state != "정상":
            issues.extend(self._topic_issues([("global_pose", self.global_pose, self.pose_max_age)]))
        if path_state != "정상":
            issues.extend(self._topic_issues([("control_path", self.control_path, self.path_max_age)]))
        elif self.control_path_size < self.path_min_poses_warn:
            issues.append(f"control_path 빈약({self.control_path_size}poses)")
        if control_state != "정상":
            issues.extend(self._topic_issues([("ackermann_cmd", self.cmd, self.control_max_age)]))
        return ", ".join(issue for issue in issues if issue)

    def _obstacle_issue_text(self, yolo_state: str, roi_state: str) -> str:
        issues = []
        if yolo_state != "정상":
            issues.extend(self._topic_issues([
                ("YOLO detection", self.yolo_detections, self.object_max_age),
            ]))
        if roi_state != "정상":
            issues.extend(self._topic_issues([
                ("ROI longitudinal_cmd", self.longitudinal_cmd, self.object_max_age),
            ]))
        return ", ".join(issues)

    def _topic_issues(self, items) -> list:
        issues = []
        for label, stats, max_age in items:
            age = stats.age(self)
            if age is None:
                issues.append(f"{label} 미수신")
            elif age > max_age:
                issues.append(f"{label} 지연({age:.2f}s)")
        return issues

    def _has_signal_or_parking_activity(self) -> bool:
        return (
            self.traffic_nearest_color in (0, 1, 2) or
            self.parking_sign_value is not None or
            self.parking_target_slot_value is not None or
            self.parking_pause_value is not None or
            self.parking_mode_enter_value is not None or
            self.parking_mode_exit_value is not None or
            self.parking_maneuver_active_value is not None or
            self.parking_succeeded_value is not None
        )

    def _missing_node_names(self):
        alive = {name.lstrip("/") for name, _ in self.get_node_names_and_namespaces()}
        expected = (
            "map_making",
            "bisenet_trt_projector",
            "LanePFLocalizer",
            "ekf_filter_node",
            "global_planning_node",
            "global_control_node",
            "obj_detect",
            "obstacle_roi_filter",
            "traffic_light_selector",
            "bfmc_parking_orchestrator",
            "bfmc_legacy2ackermann",
        )
        return [name for name in expected if name not in alive]

    def _node_status_line(self) -> str:
        alive = {name.lstrip("/") for name, _ in self.get_node_names_and_namespaces()}
        groups = [
            ("core", ("map_making", "bisenet_trt_projector", "LanePFLocalizer", "ekf_filter_node")),
            ("drive", ("global_planning_node", "global_control_node")),
            ("obj", ("obj_detect", "obstacle_roi_filter", "traffic_light_selector")),
            ("parking", ("bfmc_parking_orchestrator", "bfmc_legacy2ackermann")),
        ]
        parts = []
        for label, names in groups:
            missing = [name for name in names if name not in alive]
            parts.append(f"{label}={'OK' if not missing else 'MISS:' + ','.join(missing)}")
        return "[nodes] " + " | ".join(parts)

    def _topic_text(self, stats: TopicStats, optional: bool = False) -> str:
        age = stats.age(self)
        if age is None:
            return "없음" if optional else "대기"
        return f"{stats.hz:.1f}Hz age={age:.2f}s"

    def _value_text(self, stats: TopicStats, value, optional: bool = False) -> str:
        base = self._topic_text(stats, optional=optional)
        if value is None:
            return base
        return f"{base} value={value}"

    @staticmethod
    def _pose_text(xy_yaw) -> str:
        if xy_yaw is None:
            return ""
        x, y, yaw = xy_yaw
        return f" x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.1f}deg"

    @staticmethod
    def _longitudinal_text(msg) -> str:
        return (
            f"cmd={int(msg.command)} reason={int(msg.reason)} "
            f"speed={float(msg.target_speed):.1f} highway={int(bool(msg.highway_mode))}"
        )

    @staticmethod
    def _traffic_color_text(color: int) -> str:
        return {-1: "none", 0: "red", 1: "yellow", 2: "green"}.get(color, str(color))

    @staticmethod
    def _shorten(text: str, limit: int = 80) -> str:
        text = " ".join(str(text).split())
        if len(text) <= limit:
            return text
        return text[: limit - 3] + "..."

    def _legacy_cmd_text(self, text: str) -> str:
        try:
            payload = json.loads(text)
        except Exception:
            return self._shorten(text)
        if not isinstance(payload, dict):
            return self._shorten(text)
        speed = payload.get("speed", payload.get("v", "?"))
        steer = payload.get("steer", payload.get("steering", "?"))
        return f"speed={speed} steer={steer}"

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
