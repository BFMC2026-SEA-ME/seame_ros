#!/usr/bin/env python3

import csv
import json
import math
import os
from enum import Enum
from pathlib import Path as FilePath
from typing import Callable, List, Optional, Tuple

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from seame_msgs.msg import LongitudinalCommand
from std_msgs.msg import Bool, String


TARGET_YAW = -3.139


class State(Enum):
    IDLE = 0
    WAIT_SIGN_STOP = 1
    DRIVE = 2
    WAIT_STOP = 3
    DRIVE_FORWARD = 4
    WAIT_FORWARD_STOP = 5
    PARK_IN = 6
    PARK_IN_ALIGN = 7
    PARK_IN_POST_MOVE = 8
    WAIT_PARK_OUT = 9
    PARK_OUT_PRE_MOVE = 10
    PARK_OUT = 11
    DONE = 12


class SimpleParkingOrchestrator(Node):
    def __init__(self):
        super().__init__("simple_parking_orchestrator")

        self._load_params()
        self.parking_path_points = self._load_parking_path_points(self.parking_path_file)
        self.park_in_path_points = self._load_parking_path_points(self.park_in_path_file)
        self.park_in_path_yaws = self._load_path_yaws(
            self.park_in_path_file, len(self.park_in_path_points)
        )
        self.park_out_path_points = self._load_parking_path_points(self.park_out_path_file)
        self.park_out_path_yaws = self._load_path_yaws(
            self.park_out_path_file, len(self.park_out_path_points)
        )
        self.park_in_source_path_points = self._load_path_points_with_yaw(
            self.park_in_source_path_file
        )
        self.park_out_source_path_points = self._load_path_points_with_yaw(
            self.park_out_source_path_file
        )
        self.checkpoints_xy, self.checkpoint_path_indices = self._build_checkpoints()
        self.forward_targets_xy, self.forward_path_indices = self._build_forward_targets()

        self.state = State.IDLE
        self.current_map_pose: Optional[Pose] = None
        self.current_odom_pose: Optional[Pose] = None
        self.current_idx = 0
        self.current_forward_target_idx = -1
        self.current_forward_path_idx = -1
        self.current_forward_xy: Optional[Tuple[float, float]] = None
        self.current_shifted_park_in_forward_idx = -1
        self.current_shifted_park_in_start_row = -1
        self.stop_start_time = None
        self.forward_stop_start_time = None
        self.sign_stop_start_time = None
        self.detection_result: Optional[str] = None
        self.detection_detail: Optional[str] = None
        self.mission_started = False
        self.mission_done = False
        self.parking_mode_active = False
        self._parking_maneuver_active = False

        self._hardcoded_timer = None
        self._once_timer = None
        self.park_in_goal_abs: Optional[Tuple[float, float]] = None
        self.park_in_target_yaw: Optional[float] = None
        self.park_in_entry_yaw: Optional[float] = None
        self.park_out_goal_abs: Optional[Tuple[float, float]] = None
        # PARK_IN/PARK_OUT 중 global_planning 2Hz 덮어쓰기 방지용 절대경로 캐시
        self._active_maneuver_path: Optional[List[Tuple[float, float]]] = None
        self._active_maneuver_yaws: Optional[List[float]] = None

        low_latency_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.create_subscription(Bool, self.sign_topic, self.on_sign, 10)
        self.create_subscription(PoseStamped, self.map_pose_topic, self.on_map_pose, low_latency_qos)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, low_latency_qos)
        self.create_subscription(String, self.detection_topic, self.on_detection, 10)
        self.create_subscription(String, self.detection_detail_topic, self.on_detection_detail, 10)

        self.longitudinal_cmd_pub = self.create_publisher(
            LongitudinalCommand, self.longitudinal_cmd_topic, low_latency_qos
        )
        self.control_pause_pub = self.create_publisher(Bool, self.control_pause_topic, 10)
        self.mode_enter_pub = self.create_publisher(Bool, self.parking_mode_enter_topic, 10)
        self.mode_exit_pub = self.create_publisher(Bool, self.parking_mode_exit_topic, 10)
        self.parking_maneuver_active_pub = self.create_publisher(
            Bool, self.parking_maneuver_active_topic, 10
        )
        self.succeeded_pub = self.create_publisher(Bool, self.succeeded_topic, 10)
        self.auto_cmd_pub = self.create_publisher(String, self.command_topic, 10)
        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.global_path_pub = self.create_publisher(Path, "/global_path", path_qos)
        self.control_path_pub = self.create_publisher(Path, "/control_path", path_qos)

        self.timer = self.create_timer(0.1, self.on_timer)
        self.speed_timer = self.create_timer(
            1.0 / max(1.0, self.parking_speed_publish_hz), self.on_speed_timer
        )

        self.get_logger().debug(
            f"simple_parking_orchestrator ready: checkpoints={len(self.checkpoints_xy)} "
            f"stop={self.checkpoint_stop_sec:.1f}s speed={self.parking_target_speed:.1f} "
            f"reach={self.checkpoint_reach_dist:.2f} park_goal={self.parking_goal_stop_dist:.2f} "
            f"metric={self.distance_mode} "
            f"path_points={len(self.parking_path_points)} forward_targets={len(self.forward_targets_xy)} "
            f"detection={self.detection_topic}"
        )
        self.get_logger().info(
            f"Park-in path mode={self.park_in_path_mode}, "
            f"source='{self.park_in_source_path_file}', "
            f"source_points={len(self.park_in_source_path_points)}"
        )
        self.get_logger().info(
            f"Park-out path mode={self.park_out_path_mode}, "
            f"source='{self.park_out_source_path_file}', "
            f"source_points={len(self.park_out_source_path_points)}"
        )
        if self.autostart:
            self.start_mission()

    def _load_params(self):
        defaults = {
            "config_file": "",
            "parking_path_file": "",
            "park_in_path_file": "",
            "park_out_path_file": "",
            "park_in_path_mode": "relative",
            "park_in_source_path_file": "",
            "park_out_path_mode": "relative",
            "park_out_source_path_file": "",
            "park_in_shift_forward_indices": [-1],
            "park_in_shift_source_start_rows": [-1],
            "park_in_shift_ramp_done_rows": [-1],
            "park_in_shift_source_end_rows": [-1],
            "park_in_shift_y_offset_start": 0.01,
            "park_in_shift_y_offset_final": 0.40,
            "park_in_shift_normal_side": "right",
            "park_in_shift_bridge_samples": 16,
            "park_out_shift_forward_indices": [-1],
            "park_out_shift_source_start_rows": [-1],
            "park_out_shift_ramp_start_rows": [-1],
            "park_out_shift_source_end_rows": [-1],
            "park_out_shift_y_offset_start": 0.40,
            "park_out_shift_y_offset_final": 0.0,
            "park_out_shift_normal_side": "right",
            "park_out_shift_bridge_samples": 16,
            # Do not use [] as default. In ROS 2 Humble + rclpy, empty list can be
            # inferred as BYTE_ARRAY and conflict with INTEGER_ARRAY YAML overrides.
            "checkpoint_indices": [-1],
            "forward_indices": [-1],
            "sign_topic": "/parking/sign",
            "map_pose_topic": "/global_pose",
            "odom_topic": "/odometry/filtered",
            "detection_topic": "/vehicle_detection",
            "detection_detail_topic": "/vehicle_detection/detail",
            # [SEAME_PATCH parking_cmd_split] C 기본 출력은 parking 전용 토픽으로 분리.
            "longitudinal_cmd_topic": "/longitudinal_cmd/parking",
            "control_pause_topic": "/parking/control_pause",
            "parking_mode_enter_topic": "/parking/mode_enter",
            "parking_mode_exit_topic": "/parking/mode_exit",
            "parking_maneuver_active_topic": "/parking/maneuver_active",
            "succeeded_topic": "/parking/succeeded",
            "command_topic": "/parking/legacy_command",
            "parking_target_speed": 12.0,
            "parking_speed_publish_hz": 10.0,
            # When sign is detected, force immediate stop for this duration before
            # entering parking mode/logic. 0.0 disables this pre-stop behavior.
            "sign_stop_sec": 2.0,
            "checkpoint_reach_dist": 0.10,
            "parking_goal_stop_dist": 0.05,
            "use_park_in_final_align": True,
            "park_in_final_yaw_tol": 0.05,
            "park_in_final_align_max_sec": 3.0,
            "park_in_final_align_steer_deg": 18.0,
            "park_in_final_align_speed": -6.0,
            "checkpoint_stop_sec": 3.0,
            # Stop duration after reaching forward target before hardcoded parking starts.
            "forward_stop_sec": 0.5,
            "distance_mode": "x_only",  # x_only | euclidean
            "autostart": False,
            "allow_restart": False,
            "use_hardcoded_park_in": False,
            # Hardcoded parking steps: [steer_deg, speed_mps, duration_sec, ...]
            "park_in_steps": [
                25.0,
                -0.10,
                4.0,
                0.0,
                -0.10,
                2.0,
                -25.0,
                -0.10,
                4.0,
                0.0,
                0.10,
                1.5,
            ],
            "park_in_post_steps": [
                25.0,
                10.0,
                0.5,
            ],
            "use_park_in_post_steps": True,
            "park_in_post_wait_sec": 0.0,
            "use_park_in_imu_yaw_align": False,
            "park_in_imu_yaw_align_tol": 0.05,
            "park_in_imu_yaw_align_max_sec": 3.0,
            "park_in_imu_yaw_align_steer_deg": 12.0,
            "park_in_imu_yaw_align_speed": 6.0,
            "park_in_imu_yaw_align_reverse_steer_sign": 1.0,
            "park_in_imu_yaw_align_post_steps": [
                0.0,
                -10.0,
                1.0,
            ],
            "park_in_imu_yaw_align_target_drive_max_sec": 5.0,
            "park_in_to_park_out_wait_sec": 3.0,
            "park_out_pre_steps": [
                0.0,
                -10.0,
                1.0,
            ],
            "use_park_out_pre_steps": True,
            "park_out_path_wait_sec": 0.0,
            "use_hardcoded_park_out": True,
            "park_out_steps": [
                0.0,
                0.00,
                2.0,
                0.0,
                -0.10,
                1.5,
                -25.0,
                0.10,
                4.0,
                0.0,
                0.10,
                2.0,
            ],
            "park_out_steps2": [
                -25.0,
                10.0,
                3.0,
                0.0,
                0.0,
                0.8,
                0.0,
                10.0,
                2.0,
                0.0,
                0.0,
                0.8,
                25.0,
                10.0,
                1.5,
                0.0,
                0.0,
                0.8,
            ],
            # If True, run an additional yaw-alignment phase after park_out_steps.
            # If False, finish parking immediately after park_out_steps.
            "use_park_out_final_align": True,
            "park_out_final_target_yaw": TARGET_YAW,
            "park_out_final_steer_deg": 25.0,
            "park_out_final_speed": 0.10,
            "park_out_final_yaw_tol": 0.05,
            "park_out_final_yaw_max_sec": 8.0,
            "checkpoints": [
                4.7265,
                5.2358,
                -3.139,
                4.1932,
                5.2358,
                -3.139,
                3.3543,
                5.2358,
                -3.139,
            ],
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)

        self.config_file = str(self.get_parameter("config_file").value).strip()
        self.parking_path_file = self._resolve_repo_relative_path(
            self.config_file, str(self.get_parameter("parking_path_file").value).strip()
        )
        self.park_in_path_file = self._resolve_repo_relative_path(
            self.config_file, str(self.get_parameter("park_in_path_file").value).strip()
        )
        self.park_out_path_file = self._resolve_repo_relative_path(
            self.config_file, str(self.get_parameter("park_out_path_file").value).strip()
        )
        self.park_in_path_mode = (
            str(self.get_parameter("park_in_path_mode").value).strip().lower()
        )
        self.park_in_source_path_file = self._resolve_repo_relative_path(
            self.config_file, str(self.get_parameter("park_in_source_path_file").value).strip()
        )
        self.park_out_path_mode = (
            str(self.get_parameter("park_out_path_mode").value).strip().lower()
        )
        self.park_out_source_path_file = self._resolve_repo_relative_path(
            self.config_file, str(self.get_parameter("park_out_source_path_file").value).strip()
        )
        self.park_in_shift_forward_indices = self._positive_int_parameter_list(
            "park_in_shift_forward_indices"
        )
        self.park_in_shift_source_start_rows = self._positive_int_parameter_list(
            "park_in_shift_source_start_rows"
        )
        self.park_in_shift_ramp_done_rows = self._positive_int_parameter_list(
            "park_in_shift_ramp_done_rows"
        )
        self.park_in_shift_source_end_rows = self._positive_int_parameter_list(
            "park_in_shift_source_end_rows"
        )
        self.park_in_shift_y_offset_start = float(
            self.get_parameter("park_in_shift_y_offset_start").value
        )
        self.park_in_shift_y_offset_final = float(
            self.get_parameter("park_in_shift_y_offset_final").value
        )
        self.park_in_shift_normal_side = (
            str(self.get_parameter("park_in_shift_normal_side").value).strip().lower()
        )
        self.park_in_shift_bridge_samples = int(
            self.get_parameter("park_in_shift_bridge_samples").value
        )
        self.park_out_shift_forward_indices = self._positive_int_parameter_list(
            "park_out_shift_forward_indices"
        )
        self.park_out_shift_source_start_rows = self._positive_int_parameter_list(
            "park_out_shift_source_start_rows"
        )
        self.park_out_shift_ramp_start_rows = self._positive_int_parameter_list(
            "park_out_shift_ramp_start_rows"
        )
        self.park_out_shift_source_end_rows = self._positive_int_parameter_list(
            "park_out_shift_source_end_rows"
        )
        self.park_out_shift_y_offset_start = float(
            self.get_parameter("park_out_shift_y_offset_start").value
        )
        self.park_out_shift_y_offset_final = float(
            self.get_parameter("park_out_shift_y_offset_final").value
        )
        self.park_out_shift_normal_side = (
            str(self.get_parameter("park_out_shift_normal_side").value).strip().lower()
        )
        self.park_out_shift_bridge_samples = int(
            self.get_parameter("park_out_shift_bridge_samples").value
        )

        self.checkpoint_indices_raw = []
        for v in list(self.get_parameter("checkpoint_indices").value):
            try:
                iv = int(v)
            except Exception:
                continue
            if iv >= 0:
                self.checkpoint_indices_raw.append(iv)
        self.forward_indices_raw = []
        for v in list(self.get_parameter("forward_indices").value):
            try:
                iv = int(v)
            except Exception:
                continue
            if iv >= 0:
                self.forward_indices_raw.append(iv)

        self.sign_topic = str(self.get_parameter("sign_topic").value)
        self.map_pose_topic = str(self.get_parameter("map_pose_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.detection_topic = str(self.get_parameter("detection_topic").value)
        self.detection_detail_topic = str(self.get_parameter("detection_detail_topic").value)
        self.longitudinal_cmd_topic = str(self.get_parameter("longitudinal_cmd_topic").value)
        self.control_pause_topic = str(self.get_parameter("control_pause_topic").value)
        self.parking_mode_enter_topic = str(self.get_parameter("parking_mode_enter_topic").value)
        self.parking_mode_exit_topic = str(self.get_parameter("parking_mode_exit_topic").value)
        self.parking_maneuver_active_topic = str(
            self.get_parameter("parking_maneuver_active_topic").value
        )
        self.succeeded_topic = str(self.get_parameter("succeeded_topic").value)
        self.command_topic = str(self.get_parameter("command_topic").value)

        self.parking_target_speed = float(self.get_parameter("parking_target_speed").value)
        self.parking_speed_publish_hz = float(self.get_parameter("parking_speed_publish_hz").value)
        self.sign_stop_sec = float(self.get_parameter("sign_stop_sec").value)
        self.checkpoint_reach_dist = float(self.get_parameter("checkpoint_reach_dist").value)
        self.parking_goal_stop_dist = float(
            self.get_parameter("parking_goal_stop_dist").value
        )
        self.use_park_in_final_align = bool(
            self.get_parameter("use_park_in_final_align").value
        )
        self.park_in_final_yaw_tol = float(self.get_parameter("park_in_final_yaw_tol").value)
        self.park_in_final_align_max_sec = float(
            self.get_parameter("park_in_final_align_max_sec").value
        )
        self.park_in_final_align_steer_deg = float(
            self.get_parameter("park_in_final_align_steer_deg").value
        )
        self.park_in_final_align_speed = float(
            self.get_parameter("park_in_final_align_speed").value
        )
        self.checkpoint_stop_sec = float(self.get_parameter("checkpoint_stop_sec").value)
        self.forward_stop_sec = float(self.get_parameter("forward_stop_sec").value)
        self.distance_mode = str(self.get_parameter("distance_mode").value).strip().lower()
        self.autostart = bool(self.get_parameter("autostart").value)
        self.allow_restart = bool(self.get_parameter("allow_restart").value)

        self.park_in_steps = self._parse_step_triples(
            self._parameter_list_value("park_in_steps"), "park_in_steps"
        )
        self.use_hardcoded_park_in = bool(
            self.get_parameter("use_hardcoded_park_in").value
        )
        self.park_in_post_steps = self._parse_step_triples(
            self._parameter_list_value("park_in_post_steps"), "park_in_post_steps"
        )
        self.use_park_in_post_steps = bool(
            self.get_parameter("use_park_in_post_steps").value
        )
        self.park_in_post_wait_sec = float(
            self.get_parameter("park_in_post_wait_sec").value
        )
        self.use_park_in_imu_yaw_align = bool(
            self.get_parameter("use_park_in_imu_yaw_align").value
        )
        self.park_in_imu_yaw_align_tol = float(
            self.get_parameter("park_in_imu_yaw_align_tol").value
        )
        self.park_in_imu_yaw_align_max_sec = float(
            self.get_parameter("park_in_imu_yaw_align_max_sec").value
        )
        self.park_in_imu_yaw_align_steer_deg = float(
            self.get_parameter("park_in_imu_yaw_align_steer_deg").value
        )
        self.park_in_imu_yaw_align_speed = float(
            self.get_parameter("park_in_imu_yaw_align_speed").value
        )
        self.park_in_imu_yaw_align_reverse_steer_sign = float(
            self.get_parameter("park_in_imu_yaw_align_reverse_steer_sign").value
        )
        self.park_in_imu_yaw_align_post_steps = self._parse_step_triples(
            self._parameter_list_value("park_in_imu_yaw_align_post_steps"),
            "park_in_imu_yaw_align_post_steps",
        )
        self.park_in_imu_yaw_align_target_drive_max_sec = float(
            self.get_parameter("park_in_imu_yaw_align_target_drive_max_sec").value
        )
        self.park_in_to_park_out_wait_sec = float(
            self.get_parameter("park_in_to_park_out_wait_sec").value
        )
        self.park_out_pre_steps = self._parse_step_triples(
            self._parameter_list_value("park_out_pre_steps"), "park_out_pre_steps"
        )
        self.use_park_out_pre_steps = bool(
            self.get_parameter("use_park_out_pre_steps").value
        )
        self.park_out_path_wait_sec = float(
            self.get_parameter("park_out_path_wait_sec").value
        )
        self.use_hardcoded_park_out = bool(
            self.get_parameter("use_hardcoded_park_out").value
        )
        self.park_out_steps = self._parse_step_triples(
            self._parameter_list_value("park_out_steps"), "park_out_steps"
        )
        self.park_out_steps2 = self._parse_step_triples(
            self._parameter_list_value("park_out_steps2"), "park_out_steps2"
        )
        self.use_park_out_final_align = bool(
            self.get_parameter("use_park_out_final_align").value
        )
        self.park_out_final_target_yaw = float(self.get_parameter("park_out_final_target_yaw").value)
        self.park_out_final_steer_deg = float(self.get_parameter("park_out_final_steer_deg").value)
        self.park_out_final_speed = float(self.get_parameter("park_out_final_speed").value)
        self.park_out_final_yaw_tol = float(self.get_parameter("park_out_final_yaw_tol").value)
        self.park_out_final_yaw_max_sec = float(self.get_parameter("park_out_final_yaw_max_sec").value)

        self.checkpoints_raw = [float(v) for v in list(self.get_parameter("checkpoints").value)]

        if self.distance_mode not in ("x_only", "euclidean"):
            self.get_logger().warn(
                f"Unknown distance_mode='{self.distance_mode}'. Fallback to 'x_only'."
            )
            self.distance_mode = "x_only"
        if self.park_in_path_mode not in ("relative", "shifted_default_path"):
            self.get_logger().warn(
                f"Unknown park_in_path_mode='{self.park_in_path_mode}'. Fallback to 'relative'."
            )
            self.park_in_path_mode = "relative"
        if self.park_in_path_mode == "shifted_default_path" and not self.park_in_source_path_file:
            fallback = self._default_lab_source_path()
            self.get_logger().warn(
                "shifted_default_path requested but park_in_source_path_file is empty. "
                f"Using fallback source path: {fallback}"
            )
            self.park_in_source_path_file = fallback
        if self.park_out_path_mode not in ("relative", "shifted_default_path"):
            self.get_logger().warn(
                f"Unknown park_out_path_mode='{self.park_out_path_mode}'. Fallback to 'relative'."
            )
            self.park_out_path_mode = "relative"
        if self.park_out_path_mode == "shifted_default_path" and not self.park_out_source_path_file:
            fallback = self._default_lab_source_path()
            self.get_logger().warn(
                "shifted_default_path requested but park_out_source_path_file is empty. "
                f"Using fallback source path: {fallback}"
            )
            self.park_out_source_path_file = fallback
        if self.park_in_shift_normal_side not in ("left", "right"):
            self.get_logger().warn(
                f"Unknown park_in_shift_normal_side='{self.park_in_shift_normal_side}'. Fallback to 'right'."
            )
            self.park_in_shift_normal_side = "right"
        if self.park_out_shift_normal_side not in ("left", "right"):
            self.get_logger().warn(
                f"Unknown park_out_shift_normal_side='{self.park_out_shift_normal_side}'. Fallback to 'right'."
            )
            self.park_out_shift_normal_side = "right"

    @staticmethod
    def _resolve_repo_relative_path(config_file_path: str, raw_path: str) -> str:
        if not raw_path:
            return ""
        p = FilePath(raw_path)
        if p.exists():
            return str(p)

        candidates = []
        parts = p.parts

        # Absolute paths in YAML may come from another machine. If they point into
        # a seame_ros workspace, recover by resolving the suffix under this
        # machine's workspace instead of returning the stale absolute path.
        if p.is_absolute():
            if "seame_ros" in parts:
                idx = parts.index("seame_ros")
                suffix = FilePath(*parts[idx + 1 :]) if idx + 1 < len(parts) else FilePath()
                candidates.extend(SimpleParkingOrchestrator._workspace_suffix_candidates(suffix))
            if "src" in parts:
                idx = parts.index("src")
                suffix = FilePath(*parts[idx:]) if idx < len(parts) else FilePath()
                candidates.extend(SimpleParkingOrchestrator._workspace_suffix_candidates(suffix))

        if config_file_path:
            c = FilePath(config_file_path)
            if c.exists():
                # Source layout: <repo>/src/lab_parking_system/config/*.yaml, but
                # package-relative paths may still use the ROS package name.
                package_root = c.parent.parent
                if len(parts) > 1 and parts[0] == "parking_system":
                    candidates.append((package_root / FilePath(*parts[1:])).resolve())
                source_root = package_root.parent
                workspace_root = source_root.parent
                candidates.extend(
                    [
                        (source_root / p).resolve(),
                        (workspace_root / p).resolve(),
                    ]
                )
                if len(parts) > 1 and parts[0] == "src":
                    candidates.append((source_root / FilePath(*parts[1:])).resolve())

        script_path = FilePath(__file__).resolve()
        package_root = script_path.parent.parent
        source_root = package_root.parent
        workspace_root = source_root.parent
        if len(parts) > 1 and parts[0] in ("parking_system", "lab_parking_system"):
            candidates.append((package_root / FilePath(*parts[1:])).resolve())
        candidates.extend(
            [
                (source_root / p).resolve(),
                (workspace_root / p).resolve(),
            ]
        )
        if len(parts) > 1 and parts[0] == "src":
            candidates.append((source_root / FilePath(*parts[1:])).resolve())

        for candidate in candidates:
            if candidate.exists():
                return str(candidate)
        if candidates:
            return str(candidates[0])
        return str(p)

    @staticmethod
    def _default_lab_source_path() -> str:
        suffix = FilePath("src") / "map" / "lab" / "precomputed_path_4.csv"
        candidates = SimpleParkingOrchestrator._workspace_suffix_candidates(suffix)
        for candidate in candidates:
            if candidate.exists():
                return str(candidate)
        return str(candidates[0] if candidates else suffix)

    @staticmethod
    def _workspace_suffix_candidates(suffix: FilePath) -> List[FilePath]:
        candidates: List[FilePath] = []

        def add(path: FilePath):
            resolved = path.resolve()
            if resolved not in candidates:
                candidates.append(resolved)

        anchors = [FilePath.cwd(), FilePath(__file__).resolve()]
        env_candidates = [
            os.environ.get("COLCON_PREFIX_PATH", ""),
            os.environ.get("AMENT_PREFIX_PATH", ""),
        ]
        for env_value in env_candidates:
            for item in env_value.split(os.pathsep):
                if item:
                    anchors.append(FilePath(item))

        for anchor in anchors:
            for parent in [anchor, *anchor.parents]:
                add(parent / suffix)
                if parent.name == "install":
                    add(parent.parent / suffix)
                if parent.name == "seame_ros":
                    add(parent / suffix)
                if parent.name == "src" and suffix.parts and suffix.parts[0] == "src":
                    add(parent.parent / suffix)

        return candidates

    @staticmethod
    def _parse_checkpoints(raw: List[float]) -> List[Tuple[float, float]]:
        if not raw:
            return []
        if len(raw) % 3 == 0:
            stride = 3
        elif len(raw) % 2 == 0:
            stride = 2
        else:
            return []
        out: List[Tuple[float, float]] = []
        for i in range(0, len(raw), stride):
            out.append((float(raw[i]), float(raw[i + 1])))
        return out

    def _parameter_list_value(self, name: str) -> List[object]:
        try:
            value = self.get_parameter(name).value
        except ParameterUninitializedException:
            return []
        if value is None:
            return []
        try:
            return list(value)
        except TypeError:
            return [value]

    def _positive_int_parameter_list(self, name: str) -> List[int]:
        out: List[int] = []
        for v in self._parameter_list_value(name):
            try:
                iv = int(v)
            except Exception:
                continue
            if iv >= 0:
                out.append(iv)
        return out

    def _parse_step_triples(self, raw: List[float], name: str) -> List[Tuple[float, float, float]]:
        vals: List[float] = []
        for v in raw:
            try:
                vals.append(float(v))
            except Exception:
                continue
        if not vals:
            self.get_logger().debug(f"{name} is empty")
            return []
        if len(vals) % 3 != 0:
            self.get_logger().warn(f"{name} length={len(vals)} is not multiple of 3. Ignoring trailing values.")
        n = len(vals) // 3
        steps: List[Tuple[float, float, float]] = []
        for i in range(n):
            steer = vals[i * 3 + 0]
            speed = vals[i * 3 + 1]
            duration = max(0.01, vals[i * 3 + 2])
            steps.append((steer, speed, duration))
        return steps

    def _load_parking_path_points(self, path: str) -> List[Tuple[float, float]]:
        if not path:
            return []
        p = FilePath(path)
        if not p.exists():
            self.get_logger().warn(f"parking_path_file not found: {path}")
            return []
        points: List[Tuple[float, float]] = []
        try:
            with p.open("r", newline="") as f:
                reader = csv.DictReader(f)
                if reader.fieldnames and "x" in reader.fieldnames and "y" in reader.fieldnames:
                    for row in reader:
                        try:
                            points.append((float(row["x"]), float(row["y"])))
                        except Exception:
                            continue
                else:
                    f.seek(0)
                    for line in f:
                        toks = [t.strip() for t in line.replace("\t", ",").split(",")]
                        if len(toks) < 2:
                            continue
                        try:
                            points.append((float(toks[0]), float(toks[1])))
                        except Exception:
                            continue
        except Exception as e:
            self.get_logger().warn(f"Failed to read parking_path_file '{path}': {e}")
            return []
        if not points:
            self.get_logger().warn(f"parking_path_file has no valid points: {path}")
        return points

    def _load_path_yaws(self, path: str, expected_len: int) -> List[float]:
        if not path or expected_len <= 0:
            return []
        p = FilePath(path)
        if not p.exists():
            return []
        yaws: List[float] = []
        try:
            with p.open("r", newline="") as f:
                reader = csv.DictReader(f)
                if not reader.fieldnames or "yaw" not in reader.fieldnames:
                    return []
                for row in reader:
                    try:
                        yaws.append(float(row["yaw"]))
                    except Exception:
                        yaws.append(0.0)
        except Exception as e:
            self.get_logger().warn(f"Failed to read yaw column from '{path}': {e}")
            return []
        if len(yaws) != expected_len:
            self.get_logger().warn(
                f"yaw count mismatch in '{path}': yaws={len(yaws)} points={expected_len}. Ignoring yaws."
            )
            return []
        return yaws

    def _load_path_points_with_yaw(self, path: str) -> List[Tuple[float, float, float]]:
        if not path:
            return []
        p = FilePath(path)
        if not p.exists():
            self.get_logger().warn(f"park-in source path not found: {path}")
            return []
        points: List[Tuple[float, float, float]] = []
        try:
            with p.open("r", newline="") as f:
                reader = csv.DictReader(f)
                if reader.fieldnames and "x" in reader.fieldnames and "y" in reader.fieldnames:
                    for row in reader:
                        try:
                            x = float(row["x"])
                            y = float(row["y"])
                            yaw = float(row["yaw"]) if row.get("yaw") else 0.0
                            points.append((x, y, yaw))
                        except Exception:
                            continue
                else:
                    f.seek(0)
                    for line in f:
                        toks = [t.strip() for t in line.replace("\t", ",").split(",")]
                        if len(toks) < 2:
                            continue
                        try:
                            x = float(toks[0])
                            y = float(toks[1])
                            yaw = float(toks[2]) if len(toks) >= 3 else 0.0
                            points.append((x, y, yaw))
                        except Exception:
                            continue
        except Exception as e:
            self.get_logger().warn(f"Failed to read park-in source path '{path}': {e}")
            return []
        if not points:
            self.get_logger().warn(f"park-in source path has no valid points: {path}")
        return points

    def _ensure_park_in_source_path_points(self) -> bool:
        if self.park_in_source_path_points:
            return True

        if not self.park_in_source_path_file:
            self.park_in_source_path_file = self._default_lab_source_path()
            self.get_logger().warn(
                f"park_in_source_path_file is empty. Retry with fallback: {self.park_in_source_path_file}"
            )

        self.get_logger().warn(
            "park-in source path cache is empty. "
            f"Retry loading source='{self.park_in_source_path_file}'"
        )
        self.park_in_source_path_points = self._load_path_points_with_yaw(
            self.park_in_source_path_file
        )
        if self.park_in_source_path_points:
            self.get_logger().info(
                f"park-in source path reloaded: points={len(self.park_in_source_path_points)}"
            )
            return True

        fallback = self._default_lab_source_path()
        if fallback != self.park_in_source_path_file:
            self.get_logger().warn(
                f"Retry fallback park-in source path: {fallback}"
            )
            self.park_in_source_path_file = fallback
            self.park_in_source_path_points = self._load_path_points_with_yaw(
                self.park_in_source_path_file
            )

        return bool(self.park_in_source_path_points)

    def _ensure_park_out_source_path_points(self) -> bool:
        if self.park_out_source_path_points:
            return True

        if not self.park_out_source_path_file:
            self.park_out_source_path_file = self._default_lab_source_path()
            self.get_logger().warn(
                f"park_out_source_path_file is empty. Retry with fallback: {self.park_out_source_path_file}"
            )

        self.get_logger().warn(
            "park-out source path cache is empty. "
            f"Retry loading source='{self.park_out_source_path_file}'"
        )
        self.park_out_source_path_points = self._load_path_points_with_yaw(
            self.park_out_source_path_file
        )
        if self.park_out_source_path_points:
            self.get_logger().info(
                f"park-out source path reloaded: points={len(self.park_out_source_path_points)}"
            )
            return True

        fallback = self._default_lab_source_path()
        if fallback != self.park_out_source_path_file:
            self.get_logger().warn(
                f"Retry fallback park-out source path: {fallback}"
            )
            self.park_out_source_path_file = fallback
            self.park_out_source_path_points = self._load_path_points_with_yaw(
                self.park_out_source_path_file
            )

        return bool(self.park_out_source_path_points)

    def _build_checkpoints(self) -> Tuple[List[Tuple[float, float]], List[int]]:
        if self.parking_path_points and self.checkpoint_indices_raw:
            cp_xy: List[Tuple[float, float]] = []
            cp_idx: List[int] = []
            n = len(self.parking_path_points)
            for i in self.checkpoint_indices_raw:
                if 0 <= i < n:
                    cp_xy.append(self.parking_path_points[i])
                    cp_idx.append(i)
                else:
                    self.get_logger().warn(
                        f"checkpoint index out of range: {i} (path size={n})"
                    )
            if cp_xy:
                return cp_xy, cp_idx
            self.get_logger().warn(
                "No valid checkpoint_indices found. Fallback to 'checkpoints' coordinates."
            )
        cp_xy = self._parse_checkpoints(self.checkpoints_raw)
        cp_idx = [-1 for _ in cp_xy]
        return cp_xy, cp_idx

    def _build_forward_targets(self) -> Tuple[List[Tuple[float, float]], List[int]]:
        if not self.forward_indices_raw:
            return [], []
        if not self.parking_path_points:
            self.get_logger().warn(
                "forward_indices configured but parking_path_file is unavailable. "
                "Forward drive phase will be skipped."
            )
            return [], []

        targets_xy: List[Tuple[float, float]] = []
        targets_idx: List[int] = []
        n = len(self.parking_path_points)
        for i in self.forward_indices_raw:
            if 0 <= i < n:
                targets_xy.append(self.parking_path_points[i])
                targets_idx.append(i)
            else:
                self.get_logger().warn(
                    f"forward index out of range: {i} (path size={n})"
                )
        return targets_xy, targets_idx

    def on_map_pose(self, msg: PoseStamped):
        self.current_map_pose = msg.pose

    def on_odom(self, msg: Odometry):
        self.current_odom_pose = msg.pose.pose

    def on_detection(self, msg: String):
        self.detection_result = str(msg.data)

    def on_detection_detail(self, msg: String):
        self.detection_detail = str(msg.data)

    def _detection_status(self) -> str:
        if self.detection_detail:
            for part in self.detection_detail.split():
                if part.startswith("status="):
                    status = part.split("=", 1)[1].strip()
                    if status:
                        return status
        det = self._normalized_detection(self.detection_result)
        return det if det is not None else "unknown"

    def _log_detection_snapshot(self):
        idx = self.current_idx + 1
        total = len(self.checkpoints_xy)
        self.get_logger().info(f"Checkpoint {idx}/{total}: vehicle detect status={self._detection_status()}")

    def on_sign(self, msg: Bool):
        if not msg.data:
            return
        if self.mission_started:
            return
        if self.mission_done and not self.allow_restart:
            return

        self._enter_parking_mode_if_needed()

        if self.sign_stop_sec > 0.0:
            self.mission_started = True
            self.mission_done = False
            self.state = State.WAIT_SIGN_STOP
            self.sign_stop_start_time = self.get_clock().now()
            # Keep global_control active and force continuous STOP command.
            self.control_pause_pub.publish(Bool(data=False))
            self.publish_stop_speed()
            self.get_logger().debug(
                f"Parking sign detected -> immediate STOP for {self.sign_stop_sec:.1f}s before parking start"
            )
            return

        self.start_mission()

    def start_mission(self):
        if not self.checkpoints_xy:
            self.get_logger().error("No valid checkpoints. Mission cannot start.")
            return

        self._start_drive_mission()

    def _start_drive_mission(self):
        self.mission_started = True
        self.mission_done = False
        self.state = State.DRIVE
        self._set_parking_maneuver_active(False)
        self.current_idx = self.select_start_checkpoint_index()
        self._clear_forward_target()
        self.stop_start_time = None
        self.forward_stop_start_time = None
        self.sign_stop_start_time = None
        self.detection_result = None
        self.detection_detail = None

        if self.current_idx >= len(self.checkpoints_xy):
            self.get_logger().debug("All checkpoints are already behind current position. Mission done.")
            self.finish_mission(publish_stop=True)
            return

        self._enter_parking_mode_if_needed()
        self._publish_parking_driving_path()
        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()

        self.get_logger().info("Mission started.")

    def finish_mission(self, publish_stop: bool = True):
        self._cancel_timers()
        self._set_parking_maneuver_active(False)
        if publish_stop:
            self.publish_stop_speed()
        self.control_pause_pub.publish(Bool(data=False))
        if self.parking_mode_active:
            self.mode_exit_pub.publish(Bool(data=True))
        self.succeeded_pub.publish(Bool(data=True))

        self.mission_started = False
        self.mission_done = True
        self.parking_mode_active = False
        self.state = State.DONE
        self._clear_forward_target()
        self.stop_start_time = None
        self.forward_stop_start_time = None
        self.sign_stop_start_time = None
        self.park_in_goal_abs = None
        self.park_in_target_yaw = None
        self.park_out_goal_abs = None
        self._active_maneuver_path = None
        self._active_maneuver_yaws = None
        self.get_logger().info("Mission completed.")

    def on_speed_timer(self):
        if not self.mission_started:
            return
        if self.state in (State.DRIVE, State.DRIVE_FORWARD):
            self.publish_cruise_speed()
            return
        if self.state in (
            State.WAIT_SIGN_STOP,
            State.WAIT_STOP,
            State.WAIT_FORWARD_STOP,
            State.WAIT_PARK_OUT,
        ):
            self.publish_stop_speed()
            return
        # global_planning이 2Hz로 /global_path를 덮어쓰므로 10Hz로 재발행해서 override
        if self.state == State.PARK_IN and self._active_maneuver_path:
            path_msg = self._build_path_msg(
                self._active_maneuver_path, self._active_maneuver_yaws
            )
            self._publish_maneuver_path(path_msg)
            self._publish_longitudinal(float(-abs(self.parking_target_speed)))
        elif self.state == State.PARK_OUT and self._active_maneuver_path:
            path_msg = self._build_path_msg(
                self._active_maneuver_path, self._active_maneuver_yaws
            )
            self._publish_maneuver_path(path_msg)
            self._publish_longitudinal(float(abs(self.parking_target_speed)))

    def on_timer(self):
        if not self.mission_started:
            return

        if self.state == State.WAIT_SIGN_STOP:
            # Continue publishing STOP while waiting to guarantee immediate slow-down.
            self.control_pause_pub.publish(Bool(data=False))
            self.publish_stop_speed()
            if self.sign_stop_start_time is None:
                self.sign_stop_start_time = self.get_clock().now()
                return
            elapsed = (self.get_clock().now() - self.sign_stop_start_time).nanoseconds / 1e9
            if elapsed < self.sign_stop_sec:
                return
            self.get_logger().debug("Pre-stop complete -> start parking mission")
            self._start_drive_mission()
            return

        if self.state == State.DRIVE:
            if self.current_idx >= len(self.checkpoints_xy):
                self.finish_mission(publish_stop=True)
                return

            dist = self.distance_to_checkpoint(self.current_idx)
            if dist is None:
                return
            if dist <= self.checkpoint_reach_dist:
                self.get_logger().info(f"Checkpoint {self.current_idx + 1}/{len(self.checkpoints_xy)} reached")
                self._log_detection_snapshot()
                if self.checkpoint_stop_sec <= 0.0:
                    self._handle_checkpoint_detection_decision()
                    return
                self.detection_result = None
                self.control_pause_pub.publish(Bool(data=False))
                self.publish_stop_speed()
                self.state = State.WAIT_STOP
                self.stop_start_time = self.get_clock().now()
            return

        if self.state == State.DRIVE_FORWARD:
            if self.current_forward_xy is None:
                self.get_logger().warn(
                    "Forward target missing while DRIVE_FORWARD. Start hardcoded parking now."
                )
                self._start_path_based_parking()
                return
            fx, fy = self.current_forward_xy
            dist = self._distance_to_point(fx, fy, use_euclidean=True)
            if dist is None:
                return
            reached, reach_reason = self._is_forward_target_reached(dist)
            if reached:
                self.state = State.WAIT_FORWARD_STOP
                self.forward_stop_start_time = self.get_clock().now()
                self.control_pause_pub.publish(Bool(data=False))
                self.publish_stop_speed()
                self.get_logger().debug(
                    f"Forward target reached idx={self.current_forward_target_idx + 1}/"
                    f"{len(self.forward_targets_xy)} "
                    f"(path_idx={self.current_forward_path_idx}, "
                    f"target=({fx:.4f}, {fy:.4f}), dist={dist:.3f}, reason={reach_reason}) "
                    f"-> stop {self.forward_stop_sec:.1f}s"
                )
            return

        if self.state == State.WAIT_FORWARD_STOP:
            self.control_pause_pub.publish(Bool(data=False))
            self.publish_stop_speed()
            if self.forward_stop_start_time is None:
                self.forward_stop_start_time = self.get_clock().now()
                return
            elapsed = (self.get_clock().now() - self.forward_stop_start_time).nanoseconds / 1e9
            if elapsed < self.forward_stop_sec:
                return
            self.get_logger().debug("Forward stop complete -> start path-based parking")
            self._start_path_based_parking()
            return

        if self.state == State.WAIT_STOP:
            # Keep global_control active and enforce stop via longitudinal command.
            self.control_pause_pub.publish(Bool(data=False))
            self.publish_stop_speed()
            if self.stop_start_time is None:
                self.stop_start_time = self.get_clock().now()
                return
            elapsed = (self.get_clock().now() - self.stop_start_time).nanoseconds / 1e9
            if elapsed < self.checkpoint_stop_sec:
                return

            self._handle_checkpoint_detection_decision()
            return

        if self.state == State.PARK_IN:
            if self.park_in_goal_abs is None:
                return
            goal_x, goal_y = self.park_in_goal_abs
            dist = self._distance_to_point(goal_x, goal_y, use_euclidean=True)
            passed_goal = self._passed_active_path_goal()
            if dist is not None and (dist <= self.parking_goal_stop_dist or passed_goal):
                yaw_err = self._park_in_yaw_error()
                reach_reason = "passed goal" if passed_goal and dist > self.parking_goal_stop_dist else "goal reached"
                if self.use_park_in_final_align and yaw_err is not None:
                    if abs(yaw_err) > self.park_in_final_yaw_tol:
                        self.get_logger().debug(
                            f"Park-in {reach_reason} (dist={dist:.3f}, yaw_err={yaw_err:.3f}) "
                            "-> final yaw align"
                        )
                        self._start_park_in_final_align()
                        return
                    self.get_logger().debug(
                        f"Park-in goal reached (dist={dist:.3f}, yaw_err={yaw_err:.3f}) "
                        "-> PARK_IN complete"
                    )
                else:
                    self.get_logger().debug(
                        f"Park-in {reach_reason} (dist={dist:.3f}) -> PARK_IN complete"
                    )
                self._on_park_in_complete()
            return

        if self.state == State.PARK_OUT:
            if self.park_out_goal_abs is None:
                return
            goal_x, goal_y = self.park_out_goal_abs
            dist = self._distance_to_point(goal_x, goal_y, use_euclidean=True)
            passed_goal = self._passed_active_path_goal()
            if dist is not None and (dist <= self.parking_goal_stop_dist or passed_goal):
                reach_reason = "passed goal" if passed_goal and dist > self.parking_goal_stop_dist else "goal reached"
                self.get_logger().debug(
                    f"Park-out {reach_reason} (dist={dist:.3f}) -> PARK_OUT complete"
                )
                self._complete_park_out()
            return

    def _advance_to_next_checkpoint(self, reason: str):
        self.current_idx += 1
        self._clear_forward_target()
        self.stop_start_time = None
        self.detection_result = None
        self.detection_detail = None

        if self.current_idx >= len(self.checkpoints_xy):
            self.get_logger().debug(f"All checkpoints checked (last decision={reason}).")
            self.finish_mission(publish_stop=True)
            return

        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()
        self.state = State.DRIVE

        self.get_logger().info(f"Proceed to checkpoint {self.current_idx + 1}/{len(self.checkpoints_xy)}")

    def _handle_checkpoint_detection_decision(self):
        det = self._normalized_detection(self.detection_result)
        if det == "none":
            self.get_logger().debug(
                f"Checkpoint {self.current_idx + 1}: detection=none -> drive to forward target"
            )
            if not self._start_forward_drive():
                self.get_logger().warn(
                    "No valid forward target for this checkpoint. Start hardcoded parking now."
                )
                self._start_path_based_parking()
            return

        reason = det if det is not None else "unknown"
        self._advance_to_next_checkpoint(reason)

    def _build_path_msg(self, points, yaws=None) -> Path:
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"
        use_yaws = bool(yaws) and len(yaws) == len(points)
        for idx, (x, y) in enumerate(points):
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            if use_yaws:
                yaw = float(yaws[idx])
                ps.pose.orientation.z = math.sin(0.5 * yaw)
                ps.pose.orientation.w = math.cos(0.5 * yaw)
            else:
                ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        return path_msg

    def _publish_parking_driving_path(self):
        if not self.parking_path_points:
            self.get_logger().warn("No parking_path_points. Cannot publish driving path.")
            return
        path_msg = self._build_path_msg(self.parking_path_points)
        self.global_path_pub.publish(path_msg)
        self.get_logger().debug(
            f"Published parking driving path: {len(path_msg.poses)} points"
        )

    def _publish_maneuver_path(self, path_msg: Path):
        self.global_path_pub.publish(path_msg)
        self.control_path_pub.publish(path_msg)

    def _set_parking_maneuver_active(self, active: bool):
        active = bool(active)
        if self._parking_maneuver_active == active:
            return
        self._parking_maneuver_active = active
        self.parking_maneuver_active_pub.publish(Bool(data=active))

    def _transform_relative_points(
        self,
        pose: Pose,
        rel_points: List[Tuple[float, float]],
        rel_yaws: List[float],
    ) -> Tuple[List[Tuple[float, float]], List[float]]:
        px = float(pose.position.x)
        py = float(pose.position.y)
        yaw = self._quat_to_yaw(pose.orientation)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        points = [
            (px + xr * cos_y - yr * sin_y,
             py + xr * sin_y + yr * cos_y)
            for (xr, yr) in rel_points
        ]
        if len(rel_yaws) != len(points):
            return points, [yaw] * len(points)
        yaws = [self._normalize_angle(yaw + rel_yaw) for rel_yaw in rel_yaws]
        return points, yaws

    def _transform_relative_path(self, pose: Pose) -> Tuple[List[Tuple[float, float]], List[float]]:
        """park_in_path_points(F 기준 상대좌표)를 절대 map 좌표로 변환."""
        return self._transform_relative_points(
            pose, self.park_in_path_points, self.park_in_path_yaws
        )

    def _select_park_in_shift_segment(self) -> Optional[Tuple[int, int, int, int]]:
        n = min(
            len(self.park_in_shift_forward_indices),
            len(self.park_in_shift_source_start_rows),
            len(self.park_in_shift_ramp_done_rows),
            len(self.park_in_shift_source_end_rows),
        )
        if n <= 0:
            return None

        forward_idx = self.current_forward_path_idx
        if forward_idx < 0 and 0 <= self.current_idx < len(self.forward_path_indices):
            forward_idx = self.forward_path_indices[self.current_idx]

        for i in range(n):
            if self.park_in_shift_forward_indices[i] == forward_idx:
                return (
                    self.park_in_shift_forward_indices[i],
                    self.park_in_shift_source_start_rows[i],
                    self.park_in_shift_ramp_done_rows[i],
                    self.park_in_shift_source_end_rows[i],
                )

        self.get_logger().warn(
            f"No shifted park-in segment for forward_idx={forward_idx}. "
            "Shifted park-in path cannot be built."
        )
        return None

    def _select_park_out_shift_segment(self) -> Optional[Tuple[int, int, int, int]]:
        n = min(
            len(self.park_out_shift_forward_indices),
            len(self.park_out_shift_source_start_rows),
            len(self.park_out_shift_ramp_start_rows),
            len(self.park_out_shift_source_end_rows),
        )
        if n <= 0:
            return None

        forward_idx = self.current_forward_path_idx
        if forward_idx < 0 and 0 <= self.current_idx < len(self.forward_path_indices):
            forward_idx = self.forward_path_indices[self.current_idx]

        for i in range(n):
            if self.park_out_shift_forward_indices[i] == forward_idx:
                return (
                    self.park_out_shift_forward_indices[i],
                    self.park_out_shift_source_start_rows[i],
                    self.park_out_shift_ramp_start_rows[i],
                    self.park_out_shift_source_end_rows[i],
                )

        self.get_logger().warn(
            f"No shifted park-out segment for forward_idx={forward_idx}. "
            "Shifted park-out path cannot be built."
        )
        return None

    @staticmethod
    def _smoothstep(t: float) -> float:
        t = max(0.0, min(1.0, t))
        return t * t * (3.0 - 2.0 * t)

    @staticmethod
    def _path_normal_at_index(
        points: List[Tuple[float, float, float]], idx: int, side: str
    ) -> Tuple[float, float]:
        if not points:
            return (0.0, 1.0)
        n_points = len(points)
        i_prev = max(0, min(n_points - 1, idx - 1))
        i_next = max(0, min(n_points - 1, idx + 1))
        dx = points[i_next][0] - points[i_prev][0]
        dy = points[i_next][1] - points[i_prev][1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            return (0.0, 1.0)
        if side == "left":
            return (-dy / length, dx / length)
        return (dy / length, -dx / length)

    def _recompute_yaws_from_points(
        self,
        points: List[Tuple[float, float]],
        fallback_yaws: List[float],
        reverse: bool = False,
    ) -> List[float]:
        n = len(points)
        if n < 2:
            return fallback_yaws

        yaws: List[float] = []
        for i in range(n):
            if i == 0:
                a, b = 0, 1
            elif i == n - 1:
                a, b = n - 2, n - 1
            else:
                a, b = i - 1, i + 1
            dx = points[b][0] - points[a][0]
            dy = points[b][1] - points[a][1]
            if math.hypot(dx, dy) < 1e-9 and i < len(fallback_yaws):
                yaws.append(fallback_yaws[i])
            else:
                yaw = math.atan2(dy, dx)
                if reverse:
                    # Reverse path order follows reverse vehicle motion, so vehicle
                    # yaw is opposite to the geometric tangent of the point sequence.
                    yaw += math.pi
                yaws.append(self._normalize_angle(yaw))
        return yaws

    def _prepend_pose_bridge(
        self,
        pose: Pose,
        points: List[Tuple[float, float]],
        yaws: List[float],
        reverse: bool,
        samples: int,
    ) -> Tuple[List[Tuple[float, float]], List[float]]:
        if not points or not yaws:
            return points, yaws

        sx = float(pose.position.x)
        sy = float(pose.position.y)
        yaw_pose = self.yaw_pose_for_checks() or pose
        syaw = self._quat_to_yaw(yaw_pose.orientation)
        ex, ey = points[0]
        eyaw = yaws[0]
        dist = math.hypot(ex - sx, ey - sy)
        samples = max(0, int(samples))
        if dist < 0.03 or samples <= 0:
            return points, yaws

        if reverse:
            # Reverse path order follows reverse vehicle motion, so the geometric
            # tangent is opposite to the vehicle heading stored in the path yaw.
            sdir = syaw + math.pi
            edir = eyaw + math.pi
        else:
            sdir = syaw
            edir = eyaw
        tangent_len = max(0.05, 0.55 * dist)
        m0x = math.cos(sdir) * tangent_len
        m0y = math.sin(sdir) * tangent_len
        m1x = math.cos(edir) * tangent_len
        m1y = math.sin(edir) * tangent_len

        bridge_points: List[Tuple[float, float]] = []
        bridge_yaws: List[float] = []
        for i in range(samples):
            t = float(i) / float(samples)
            t2 = t * t
            t3 = t2 * t
            h00 = 2.0 * t3 - 3.0 * t2 + 1.0
            h10 = t3 - 2.0 * t2 + t
            h01 = -2.0 * t3 + 3.0 * t2
            h11 = t3 - t2
            x = h00 * sx + h10 * m0x + h01 * ex + h11 * m1x
            y = h00 * sy + h10 * m0y + h01 * ey + h11 * m1y
            yaw_t = syaw + self._normalize_angle(eyaw - syaw) * self._smoothstep(t)
            bridge_points.append((x, y))
            bridge_yaws.append(self._normalize_angle(yaw_t))

        return bridge_points + points, bridge_yaws + yaws

    def _prepend_reverse_bridge(
        self,
        pose: Pose,
        points: List[Tuple[float, float]],
        yaws: List[float],
    ) -> Tuple[List[Tuple[float, float]], List[float]]:
        return self._prepend_pose_bridge(
            pose, points, yaws, reverse=True, samples=self.park_in_shift_bridge_samples
        )

    def _prepend_forward_bridge(
        self,
        pose: Pose,
        points: List[Tuple[float, float]],
        yaws: List[float],
    ) -> Tuple[List[Tuple[float, float]], List[float]]:
        return self._prepend_pose_bridge(
            pose, points, yaws, reverse=False, samples=self.park_out_shift_bridge_samples
        )

    def _build_shifted_reverse_park_in_path(
        self, pose: Pose
    ) -> Optional[Tuple[List[Tuple[float, float]], List[float]]]:
        if not self._ensure_park_in_source_path_points():
            self.get_logger().warn(
                "shifted_default_path requested but source path is empty. "
                f"source='{self.park_in_source_path_file}'"
            )
            return None

        segment = self._select_park_in_shift_segment()
        if segment is None:
            self.get_logger().warn("No matching shifted park-in segment configured.")
            return None

        forward_idx, start_row, ramp_done_row, end_row = segment
        if not (start_row <= ramp_done_row <= end_row):
            self.get_logger().warn(
                f"Invalid shifted park-in rows for forward_idx={forward_idx}: "
                f"start={start_row}, ramp_done={ramp_done_row}, end={end_row}"
            )
            return None

        start_i = start_row - 2
        end_i = end_row - 2
        if start_i < 0 or end_i >= len(self.park_in_source_path_points):
            self.get_logger().warn(
                f"Shifted park-in rows out of range: start={start_row}, end={end_row}, "
                f"path_points={len(self.park_in_source_path_points)}"
            )
            return None

        points: List[Tuple[float, float]] = []
        yaws: List[float] = []
        ramp_len = max(1, end_row - ramp_done_row)
        for row in range(end_row, start_row - 1, -1):
            source_idx = row - 2
            x, y, yaw = self.park_in_source_path_points[source_idx]
            if row >= ramp_done_row:
                t = float(end_row - row) / float(ramp_len)
                offset = self.park_in_shift_y_offset_start + (
                    self.park_in_shift_y_offset_final - self.park_in_shift_y_offset_start
                ) * self._smoothstep(t)
            else:
                offset = self.park_in_shift_y_offset_final
            nx, ny = self._path_normal_at_index(
                self.park_in_source_path_points,
                source_idx,
                self.park_in_shift_normal_side,
            )
            points.append((x + nx * offset, y + ny * offset))
            yaws.append(yaw)

        yaws = self._recompute_yaws_from_points(points, yaws, reverse=True)
        points, yaws = self._prepend_reverse_bridge(pose, points, yaws)
        self.current_shifted_park_in_forward_idx = forward_idx
        self.current_shifted_park_in_start_row = start_row
        self.get_logger().info(
            f"Shifted park-in path built: forward_idx={forward_idx}, rows={end_row}->{start_row}, "
            f"normal_side={self.park_in_shift_normal_side}, "
            f"offset={self.park_in_shift_y_offset_start:.3f}->{self.park_in_shift_y_offset_final:.3f}, "
            f"points={len(points)}, goal=({points[-1][0]:.4f}, {points[-1][1]:.4f})"
        )
        return points, yaws

    def _build_shifted_forward_park_out_path(
        self, pose: Pose
    ) -> Optional[Tuple[List[Tuple[float, float]], List[float]]]:
        if not self._ensure_park_out_source_path_points():
            self.get_logger().warn(
                "shifted_default_path requested but park-out source path is empty. "
                f"source='{self.park_out_source_path_file}'"
            )
            return None

        segment = self._select_park_out_shift_segment()
        if segment is None:
            self.get_logger().warn("No matching shifted park-out segment configured.")
            return None

        forward_idx, start_row, ramp_start_row, end_row = segment
        if (
            self.current_shifted_park_in_forward_idx == forward_idx
            and self.current_shifted_park_in_start_row > 0
            and self.current_shifted_park_in_start_row != start_row
        ):
            self.get_logger().warn(
                f"park-out start_row={start_row} differs from last park-in goal row="
                f"{self.current_shifted_park_in_start_row}. Use park-in row for smooth departure."
            )
            start_row = self.current_shifted_park_in_start_row
        if not (start_row <= ramp_start_row <= end_row):
            self.get_logger().warn(
                f"Invalid shifted park-out rows for forward_idx={forward_idx}: "
                f"start={start_row}, ramp_start={ramp_start_row}, end={end_row}"
            )
            return None

        start_i = start_row - 2
        end_i = end_row - 2
        if start_i < 0 or end_i >= len(self.park_out_source_path_points):
            self.get_logger().warn(
                f"Shifted park-out rows out of range: start={start_row}, end={end_row}, "
                f"path_points={len(self.park_out_source_path_points)}"
            )
            return None

        points: List[Tuple[float, float]] = []
        yaws: List[float] = []
        ramp_len = max(1, end_row - ramp_start_row)
        for row in range(start_row, end_row + 1):
            source_idx = row - 2
            x, y, yaw = self.park_out_source_path_points[source_idx]
            if row <= ramp_start_row:
                offset = self.park_out_shift_y_offset_start
            else:
                t = float(row - ramp_start_row) / float(ramp_len)
                offset = self.park_out_shift_y_offset_start + (
                    self.park_out_shift_y_offset_final - self.park_out_shift_y_offset_start
                ) * self._smoothstep(t)
            nx, ny = self._path_normal_at_index(
                self.park_out_source_path_points,
                source_idx,
                self.park_out_shift_normal_side,
            )
            points.append((x + nx * offset, y + ny * offset))
            yaws.append(yaw)

        yaws = self._recompute_yaws_from_points(points, yaws, reverse=False)
        points, yaws = self._prepend_forward_bridge(pose, points, yaws)
        self.get_logger().info(
            f"Shifted park-out path built: forward_idx={forward_idx}, rows={start_row}->{end_row}, "
            f"normal_side={self.park_out_shift_normal_side}, "
            f"offset={self.park_out_shift_y_offset_start:.3f}->{self.park_out_shift_y_offset_final:.3f}, "
            f"points={len(points)}, goal=({points[-1][0]:.4f}, {points[-1][1]:.4f})"
        )
        return points, yaws

    def _start_path_based_parking(self):
        if self.use_hardcoded_park_in:
            if not self.park_in_steps:
                self.get_logger().warn("use_hardcoded_park_in=true but park_in_steps is empty. Finishing mission.")
                self.finish_mission(publish_stop=True)
                return
            self._clear_forward_target()
            self.forward_stop_start_time = None
            self.state = State.PARK_IN
            self._set_parking_maneuver_active(False)
            self._active_maneuver_path = None
            self._active_maneuver_yaws = None
            self.park_in_goal_abs = None
            self.park_out_goal_abs = None
            self.control_pause_pub.publish(Bool(data=True))
            yaw_pose = self.yaw_pose_for_checks()
            self.park_in_entry_yaw = (
                self._quat_to_yaw(yaw_pose.orientation) if yaw_pose is not None else None
            )
            self.park_in_target_yaw = (
                self._quat_to_yaw(yaw_pose.orientation) if yaw_pose is not None else None
            )
            self.get_logger().info("Park IN started")
            self._run_sequence(self.park_in_steps, self._on_park_in_complete)
            return

        if self.park_in_path_mode == "relative" and not self.park_in_path_points:
            self.get_logger().warn("No park_in_path_points. Finishing mission.")
            self.finish_mission(publish_stop=True)
            return

        pose = self.pose_for_checks()
        if pose is None:
            self.get_logger().warn("No pose available for park-in path transform.")
            return

        if self.park_in_path_mode == "shifted_default_path":
            built_path = self._build_shifted_reverse_park_in_path(pose)
            if built_path is None:
                self.get_logger().warn(
                    "Failed to build shifted park-in path. Stop instead of falling back to relative path."
                )
                self.finish_mission(publish_stop=True)
                return
            else:
                abs_points, abs_yaws = built_path
        else:
            abs_points, abs_yaws = self._transform_relative_path(pose)

        if not abs_points:
            self.get_logger().warn("Park-in path is empty. Finishing mission.")
            self.finish_mission(publish_stop=True)
            return

        self._clear_forward_target()
        self.forward_stop_start_time = None
        self.state = State.PARK_IN
        self._set_parking_maneuver_active(True)

        yaw_pose = self.yaw_pose_for_checks() or pose
        self.park_in_entry_yaw = self._quat_to_yaw(yaw_pose.orientation)
        self.park_in_target_yaw = (
            abs_yaws[-1] if abs_yaws and len(abs_yaws) == len(abs_points)
            else self._quat_to_yaw(yaw_pose.orientation)
        )
        self.park_in_goal_abs = abs_points[-1]
        self.park_out_goal_abs = abs_points[0]
        self._active_maneuver_path = abs_points  # 10Hz 재발행용 캐시
        self._active_maneuver_yaws = abs_yaws

        path_msg = self._build_path_msg(abs_points, abs_yaws)
        self._publish_maneuver_path(path_msg)
        self.get_logger().info("Park IN started")

        self.control_pause_pub.publish(Bool(data=False))
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = float(-abs(self.parking_target_speed))
        self.longitudinal_cmd_pub.publish(msg)
        self.get_logger().debug(
            f"Path-based parking started: reverse speed={-abs(self.parking_target_speed):.2f} m/s"
        )

    def _park_in_yaw_error(self) -> Optional[float]:
        if self.park_in_target_yaw is None:
            return None
        pose = self.yaw_pose_for_checks()
        if pose is None:
            return None
        yaw = self._quat_to_yaw(pose.orientation)
        return self._normalize_angle(self.park_in_target_yaw - yaw)

    def _start_park_in_final_align(self):
        self.state = State.PARK_IN_ALIGN
        self.control_pause_pub.publish(Bool(data=True))
        self.publish_stop_speed()
        self._run_until_yaw_dynamic(
            self.park_in_target_yaw if self.park_in_target_yaw is not None else 0.0,
            self._on_park_in_complete,
            tol=self.park_in_final_yaw_tol,
            max_sec=self.park_in_final_align_max_sec,
            steer_limit_deg=self.park_in_final_align_steer_deg,
            speed_mps=self.park_in_final_align_speed,
        )

    def _start_forward_drive(self) -> bool:
        target = self._select_forward_target(self.current_idx)
        if target is None:
            return False
        target_list_idx, target_path_idx, (fx, fy) = target

        self.current_forward_target_idx = target_list_idx
        self.current_forward_path_idx = target_path_idx
        self.current_forward_xy = (fx, fy)
        self.state = State.DRIVE_FORWARD
        self.stop_start_time = None
        self.forward_stop_start_time = None
        self.detection_result = None

        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()
        self.get_logger().debug(
            f"Checkpoint {self.current_idx + 1}: forward target "
            f"{target_list_idx + 1}/{len(self.forward_targets_xy)} "
            f"(path_idx={target_path_idx}, xy=({fx:.4f}, {fy:.4f}))"
        )
        return True

    def _select_forward_target(
        self, checkpoint_idx: int
    ) -> Optional[Tuple[int, int, Tuple[float, float]]]:
        if not self.forward_targets_xy or not self.forward_path_indices:
            return None

        # Primary rule: checkpoint idx <-> forward idx one-to-one mapping.
        if 0 <= checkpoint_idx < len(self.forward_targets_xy):
            return (
                checkpoint_idx,
                self.forward_path_indices[checkpoint_idx],
                self.forward_targets_xy[checkpoint_idx],
            )

        current_path_idx = -1
        if 0 <= checkpoint_idx < len(self.checkpoint_path_indices):
            current_path_idx = self.checkpoint_path_indices[checkpoint_idx]
        if current_path_idx < 0:
            pose = self.pose_for_checks()
            if pose is not None:
                current_path_idx = self._nearest_path_index(pose)

        best_k = -1
        if current_path_idx >= 0:
            best_delta = float("inf")
            for k, path_idx in enumerate(self.forward_path_indices):
                if path_idx < 0:
                    continue
                delta = path_idx - current_path_idx
                if 0 <= delta < best_delta:
                    best_delta = delta
                    best_k = k

            if best_k < 0:
                best_abs = float("inf")
                for k, path_idx in enumerate(self.forward_path_indices):
                    if path_idx < 0:
                        continue
                    diff = abs(path_idx - current_path_idx)
                    if diff < best_abs:
                        best_abs = diff
                        best_k = k

        if best_k < 0:
            best_k = min(max(checkpoint_idx, 0), len(self.forward_targets_xy) - 1)

        return best_k, self.forward_path_indices[best_k], self.forward_targets_xy[best_k]

    def _clear_forward_target(self):
        self.current_forward_target_idx = -1
        self.current_forward_path_idx = -1
        self.current_forward_xy = None

    def _enter_parking_mode_if_needed(self):
        if self.parking_mode_active:
            return
        self.mode_enter_pub.publish(Bool(data=True))
        self.parking_mode_active = True
        self.get_logger().info("Parking mode entered")

    def _on_park_in_complete(self):
        self._set_parking_maneuver_active(False)
        self.get_logger().info("Park IN completed")
        if self._maybe_start_park_in_imu_yaw_align():
            return

        if self.use_park_in_post_steps and self.park_in_post_steps:
            self.state = State.PARK_IN_POST_MOVE
            self.control_pause_pub.publish(Bool(data=True))
            if self.park_in_post_wait_sec > 0.0:
                self.get_logger().debug(
                    f"Park IN complete -> zero-control wait {self.park_in_post_wait_sec:.1f}s before post park-in move"
                )
                self._run_sequence(
                    [(0.0, 0.0, self.park_in_post_wait_sec)],
                    self._start_park_in_post_steps,
                )
                return
            self._start_park_in_post_steps()
            return

        self._begin_wait_park_out()

    def _maybe_start_park_in_imu_yaw_align(self) -> bool:
        if not self.use_park_in_imu_yaw_align:
            return False
        target_yaw = self.park_in_entry_yaw
        pose = self.yaw_pose_for_checks()
        if target_yaw is None or pose is None:
            self.get_logger().warn(
                "Park-in IMU yaw align requested but entry/current yaw is unavailable."
            )
            return False
        current_yaw = self._quat_to_yaw(pose.orientation)
        yaw_err = self._normalize_angle(target_yaw - current_yaw)
        if abs(yaw_err) <= abs(self.park_in_imu_yaw_align_tol):
            self.get_logger().info(
                f"Park-in IMU yaw align skipped: yaw_err={yaw_err:.3f} "
                f"tol={abs(self.park_in_imu_yaw_align_tol):.3f}"
            )
            return False

        self.state = State.PARK_IN_ALIGN
        self.control_pause_pub.publish(Bool(data=True))
        self.publish_stop_speed()
        self.get_logger().info(
            f"Park-in IMU yaw align started: yaw_err={yaw_err:.3f}, "
            f"entry_yaw={target_yaw:.3f}, current_yaw={current_yaw:.3f}, "
            f"tol={abs(self.park_in_imu_yaw_align_tol):.3f}"
        )
        self._run_until_yaw_signed(
            target_yaw,
            self._on_park_in_imu_yaw_align_complete,
            tol=self.park_in_imu_yaw_align_tol,
            max_sec=self.park_in_imu_yaw_align_max_sec,
            steer_limit_deg=self.park_in_imu_yaw_align_steer_deg,
            speed_mps=self.park_in_imu_yaw_align_speed,
            reverse_steer_sign=self.park_in_imu_yaw_align_reverse_steer_sign,
        )
        return True

    def _on_park_in_imu_yaw_align_complete(self):
        self.get_logger().info("Park-in IMU yaw align completed")
        if self.park_in_imu_yaw_align_post_steps:
            self.state = State.PARK_IN_POST_MOVE
            self.control_pause_pub.publish(Bool(data=True))
            if self.park_in_goal_abs is not None:
                steer_deg, speed_mps, _ = self.park_in_imu_yaw_align_post_steps[0]
                goal_x, goal_y = self.park_in_goal_abs
                self.get_logger().info(
                    f"Run post yaw-align move to parking target: "
                    f"target=({goal_x:.4f}, {goal_y:.4f}), "
                    f"steer={steer_deg:.1f}, speed={speed_mps:.1f}"
                )
                self._run_until_point(
                    goal_x,
                    goal_y,
                    steer_deg,
                    speed_mps,
                    self._begin_wait_park_out,
                    stop_dist=self.parking_goal_stop_dist,
                    max_sec=self.park_in_imu_yaw_align_target_drive_max_sec,
                )
                return
            self.get_logger().warn(
                "Parking target is unavailable after IMU yaw align. "
                f"Fallback to timed post yaw-align move: {self.park_in_imu_yaw_align_post_steps}"
            )
            self._run_sequence(
                self.park_in_imu_yaw_align_post_steps, self._begin_wait_park_out
            )
            return
        self._begin_wait_park_out()

    def _start_park_in_post_steps(self):
        self.state = State.PARK_IN_POST_MOVE
        self.control_pause_pub.publish(Bool(data=True))
        if self.park_in_post_steps:
            self.get_logger().debug(
                f"Park IN complete -> run post park-in hardcoded move: {self.park_in_post_steps}"
            )
            self._run_sequence(self.park_in_post_steps, self._begin_wait_park_out)
            return

        self._begin_wait_park_out()

    def _begin_wait_park_out(self):
        self.state = State.WAIT_PARK_OUT
        self.control_pause_pub.publish(Bool(data=False))
        self.publish_stop_speed()
        self.get_logger().debug(
            f"Park IN complete -> wait {self.park_in_to_park_out_wait_sec:.1f}s before park OUT"
        )

        def _start_out():
            self._start_park_out()

        self._schedule_once(self.park_in_to_park_out_wait_sec, _start_out)

    def _start_park_out(self):
        if self.use_park_out_pre_steps and self.park_out_pre_steps:
            self.state = State.PARK_OUT_PRE_MOVE
            self.control_pause_pub.publish(Bool(data=True))
            self.get_logger().debug(
                f"Run pre park-out hardcoded move before path park-out: {self.park_out_pre_steps}"
            )
            self._run_sequence(self.park_out_pre_steps, self._begin_park_out_path)
            return

        self._begin_park_out_path()

    def _begin_park_out_path(self):
        if self.park_out_path_wait_sec > 0.0:
            self.state = State.PARK_OUT_PRE_MOVE
            self.control_pause_pub.publish(Bool(data=True))
            self.get_logger().debug(
                f"Zero-control wait {self.park_out_path_wait_sec:.1f}s before path park-out"
            )
            self._run_sequence(
                [(0.0, 0.0, self.park_out_path_wait_sec)],
                self._start_park_out_path,
            )
            return

        self._start_park_out_path()

    def _start_park_out_path(self):
        self.state = State.PARK_OUT
        hardcoded_park_out_steps = self.park_out_steps2 or self.park_out_steps
        if self.use_hardcoded_park_out and hardcoded_park_out_steps:
            self._set_parking_maneuver_active(False)
            self._active_maneuver_path = None
            self._active_maneuver_yaws = None
            self.park_out_goal_abs = None
            self.control_pause_pub.publish(Bool(data=True))
            self.get_logger().info("Park OUT started")

            def _after_steps():
                if not self.use_park_out_final_align:
                    self._complete_park_out()
                    return
                steer = (
                    abs(self.park_out_final_steer_deg)
                    if self.park_out_final_target_yaw >= 0.0
                    else -abs(self.park_out_final_steer_deg)
                )
                self._run_until_yaw(
                    steer,
                    self.park_out_final_speed,
                    self.park_out_final_target_yaw,
                    on_complete=self._complete_park_out,
                    tol=self.park_out_final_yaw_tol,
                    max_sec=self.park_out_final_yaw_max_sec,
                )

            self._run_sequence(hardcoded_park_out_steps, _after_steps)
            return

        self._set_parking_maneuver_active(True)

        if self.park_out_path_mode == "shifted_default_path":
            pose = self.pose_for_checks()
            if pose is None:
                self.get_logger().warn("No pose available for park-out path transform.")
                self.publish_stop_speed()
                self.control_pause_pub.publish(Bool(data=False))
                return

            built_path = self._build_shifted_forward_park_out_path(pose)
            if built_path is not None:
                abs_points, abs_yaws = built_path
                self.park_out_goal_abs = abs_points[-1]
                self._active_maneuver_path = abs_points
                self._active_maneuver_yaws = abs_yaws
                path_msg = self._build_path_msg(abs_points, abs_yaws)
                self._publish_maneuver_path(path_msg)
                self.get_logger().info("Park OUT started")
            else:
                self.get_logger().warn(
                    "Failed to build shifted park-out path. Falling back to relative/cached park-out path."
                )
                if self.park_out_path_points:
                    abs_points, abs_yaws = self._transform_relative_points(
                        pose, self.park_out_path_points, self.park_out_path_yaws
                    )
                    self.park_out_goal_abs = abs_points[-1]
                    self._active_maneuver_path = abs_points
                    self._active_maneuver_yaws = abs_yaws
                    path_msg = self._build_path_msg(abs_points, abs_yaws)
                    self._publish_maneuver_path(path_msg)
                    self.get_logger().info("Park OUT started")
                else:
                    self.get_logger().warn(
                        "No relative park-out path available after shifted park-out failure."
                    )
                    self.publish_stop_speed()
                    self.control_pause_pub.publish(Bool(data=False))
                    return
        elif self.park_out_path_points:
            pose = self.pose_for_checks()
            if pose is None:
                self.get_logger().warn("No pose available for park-out path transform.")
                self.publish_stop_speed()
                self.control_pause_pub.publish(Bool(data=False))
                return

            abs_points, abs_yaws = self._transform_relative_points(
                pose, self.park_out_path_points, self.park_out_path_yaws
            )
            self.park_out_goal_abs = abs_points[-1]
            self._active_maneuver_path = abs_points
            self._active_maneuver_yaws = abs_yaws
            path_msg = self._build_path_msg(abs_points, abs_yaws)
            self._publish_maneuver_path(path_msg)
            self.get_logger().info("Park OUT started")
        elif self._active_maneuver_path:
            if self.park_out_goal_abs is None:
                self.get_logger().warn("No park-out goal. park_in may not have run yet.")
                return

            # PARK_IN에서 캐시된 절대경로를 역순으로 발행 (슬롯 -> F 방향 전진)
            reversed_points = list(reversed(self._active_maneuver_path))
            reversed_yaws = (
                list(reversed(self._active_maneuver_yaws))
                if self._active_maneuver_yaws
                else None
            )
            self._active_maneuver_path = reversed_points  # 10Hz 재발행용 캐시 갱신
            self._active_maneuver_yaws = reversed_yaws
            path_msg = self._build_path_msg(reversed_points, reversed_yaws)
            self._publish_maneuver_path(path_msg)
            self.get_logger().info("Park OUT started")
        else:
            self.get_logger().warn(
                "No park-out path and no cached park-in path. Stop instead of sending speed without /control_path."
            )
            self.publish_stop_speed()
            self.control_pause_pub.publish(Bool(data=False))
            return

        self.control_pause_pub.publish(Bool(data=False))
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = float(abs(self.parking_target_speed))
        self.longitudinal_cmd_pub.publish(msg)
        self.get_logger().debug(
            f"Path-based park OUT started: forward speed={abs(self.parking_target_speed):.2f} m/s"
        )

    def _complete_park_out(self):
        self.get_logger().debug("Park OUT complete -> exit parking mode")
        self.finish_mission(publish_stop=False)

    def _run_sequence(
        self, steps: List[Tuple[float, float, float]], on_complete: Optional[Callable[[], None]] = None
    ):
        def run_step(i: int):
            if i >= len(steps):
                self._brake()
                if on_complete:
                    on_complete()
                return
            steer_deg, speed_mps, duration = steps[i]
            self._run_for_seconds(steer_deg, speed_mps, duration, lambda: run_step(i + 1))

        run_step(0)

    def _run_for_seconds(
        self, steer_deg: float, speed_mps: float, duration_sec: float, on_complete: Optional[Callable[[], None]] = None
    ):
        self._cancel_hardcoded_timer()
        self._set_steer(steer_deg)
        self._set_speed(speed_mps)
        start = self.get_clock().now()
        duration = max(0.01, duration_sec)
        fired = [False]

        def _cb():
            if fired[0]:
                return
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            if elapsed >= duration:
                fired[0] = True
                self._cancel_hardcoded_timer()
                if on_complete:
                    on_complete()
                return
            # Keep legacy command fresh during each hardcoded step.
            self._set_steer(steer_deg)
            self._set_speed(speed_mps)

        self._hardcoded_timer = self.create_timer(0.05, _cb)

    def _run_until_point(
        self,
        target_x: float,
        target_y: float,
        steer_deg: float,
        speed_mps: float,
        on_complete: Optional[Callable[[], None]] = None,
        stop_dist: float = 0.05,
        max_sec: float = 5.0,
    ):
        self._cancel_hardcoded_timer()
        self._set_steer(steer_deg)
        self._set_speed(speed_mps)
        start = self.get_clock().now()
        reach_dist = max(0.0, stop_dist)
        max_duration = max(0.1, max_sec)

        def _cb():
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            dist = self._distance_to_point(target_x, target_y, use_euclidean=True)
            reached = dist is not None and dist <= reach_dist
            if reached or elapsed >= max_duration:
                self._cancel_hardcoded_timer()
                self._brake()
                if reached:
                    self.get_logger().debug(
                        f"Post yaw-align parking target reached: dist={dist:.3f}"
                    )
                else:
                    self.get_logger().warn(
                        f"Post yaw-align target drive timed out after {elapsed:.1f}s "
                        f"(target=({target_x:.4f}, {target_y:.4f}), "
                        f"dist={'unknown' if dist is None else f'{dist:.3f}'})"
                    )
                if on_complete:
                    on_complete()
                return
            self._set_steer(steer_deg)
            self._set_speed(speed_mps)

        self._hardcoded_timer = self.create_timer(0.05, _cb)

    def _run_until_yaw(
        self,
        steer_deg: float,
        speed_mps: float,
        target_yaw: float,
        on_complete: Optional[Callable[[], None]] = None,
        tol: float = 0.05,
        max_sec: float = 8.0,
    ):
        self._cancel_hardcoded_timer()
        self._set_steer(steer_deg)
        self._set_speed(speed_mps)
        start = self.get_clock().now()
        yaw_tol = abs(tol)
        max_duration = max(0.1, max_sec)

        def _cb():
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            reached = False
            # Keep legacy command fresh while waiting for yaw condition.
            self._set_steer(steer_deg)
            self._set_speed(speed_mps)
            pose = self.pose_for_checks()
            if pose is not None:
                yaw = self._quat_to_yaw(pose.orientation)
                yaw_err = self._normalize_angle(target_yaw - yaw)
                reached = abs(yaw_err) <= yaw_tol
            if reached or elapsed >= max_duration:
                self._cancel_hardcoded_timer()
                self._brake()
                if on_complete:
                    on_complete()

        self._hardcoded_timer = self.create_timer(0.05, _cb)

    def _run_until_yaw_dynamic(
        self,
        target_yaw: float,
        on_complete: Optional[Callable[[], None]] = None,
        tol: float = 0.05,
        max_sec: float = 3.0,
        steer_limit_deg: float = 18.0,
        speed_mps: float = -6.0,
    ):
        self._cancel_hardcoded_timer()
        start = self.get_clock().now()
        yaw_tol = abs(tol)
        max_duration = max(0.1, max_sec)
        steer_abs = abs(steer_limit_deg)
        fixed_steer = steer_limit_deg if abs(steer_limit_deg) > 1e-6 else 0.0

        def _cb():
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            pose = self.yaw_pose_for_checks()
            yaw_err = 0.0
            reached = False
            if pose is not None:
                yaw = self._quat_to_yaw(pose.orientation)
                yaw_err = self._normalize_angle(target_yaw - yaw)
                reached = abs(yaw_err) <= yaw_tol

            if reached or elapsed >= max_duration:
                self._cancel_hardcoded_timer()
                self._brake()
                if on_complete:
                    on_complete()
                return

            # A signed steer_limit_deg acts as the requested final-align direction.
            # Reverse alignment is intentionally one-directional for the lab right path.
            steer = fixed_steer if abs(yaw_err) > 1e-6 else 0.0
            self._set_steer(steer)
            self._set_speed(speed_mps)

        self._hardcoded_timer = self.create_timer(0.05, _cb)

    def _run_until_yaw_signed(
        self,
        target_yaw: float,
        on_complete: Optional[Callable[[], None]] = None,
        tol: float = 0.05,
        max_sec: float = 3.0,
        steer_limit_deg: float = 12.0,
        speed_mps: float = -6.0,
        reverse_steer_sign: float = -1.0,
    ):
        self._cancel_hardcoded_timer()
        start = self.get_clock().now()
        yaw_tol = abs(tol)
        max_duration = max(0.1, max_sec)
        steer_abs = abs(steer_limit_deg)
        direction_sign = -1.0 if reverse_steer_sign < 0.0 else 1.0

        def _cb():
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            pose = self.yaw_pose_for_checks()
            yaw_err = 0.0
            reached = False
            if pose is not None:
                yaw = self._quat_to_yaw(pose.orientation)
                yaw_err = self._normalize_angle(target_yaw - yaw)
                reached = abs(yaw_err) <= yaw_tol

            if reached or elapsed >= max_duration:
                self._cancel_hardcoded_timer()
                self._brake()
                if on_complete:
                    on_complete()
                return

            if pose is None or abs(yaw_err) < 1e-6:
                steer = 0.0
            else:
                steer = direction_sign * math.copysign(steer_abs, yaw_err)
            self._set_steer(steer)
            self._set_speed(speed_mps)

        self._hardcoded_timer = self.create_timer(0.05, _cb)

    def _publish_cmd(self, payload: dict):
        msg = String()
        msg.data = json.dumps(payload)
        self.auto_cmd_pub.publish(msg)

    def _set_steer(self, steer_deg: float):
        self._publish_cmd({"action": "2", "steerAngle": float(steer_deg)})

    def _set_speed(self, speed_mps: float):
        self._publish_cmd({"action": "1", "speed": float(speed_mps)})

    def _brake(self):
        self._set_speed(0.0)
        self._publish_cmd({"action": "3", "steerAngle": 0.0})

    def _cancel_hardcoded_timer(self):
        if self._hardcoded_timer is not None:
            self._hardcoded_timer.cancel()
            self.destroy_timer(self._hardcoded_timer)
            self._hardcoded_timer = None

    def _cancel_once_timer(self):
        if self._once_timer is not None:
            self._once_timer.cancel()
            self.destroy_timer(self._once_timer)
            self._once_timer = None

    def _schedule_once(self, delay_sec: float, callback: Callable[[], None]):
        self._cancel_once_timer()

        def _cb():
            self._cancel_once_timer()
            callback()

        self._once_timer = self.create_timer(max(0.01, delay_sec), _cb)

    def _cancel_timers(self):
        self._cancel_hardcoded_timer()
        self._cancel_once_timer()

    @staticmethod
    def _normalized_detection(raw: Optional[str]) -> Optional[str]:
        if raw is None:
            return None
        txt = str(raw).strip().lower()
        return txt if txt else None

    def pose_for_checks(self) -> Optional[Pose]:
        if self.current_map_pose is not None:
            return self.current_map_pose
        return self.current_odom_pose

    def yaw_pose_for_checks(self) -> Optional[Pose]:
        if self.current_odom_pose is not None:
            return self.current_odom_pose
        return self.current_map_pose

    def select_start_checkpoint_index(self) -> int:
        pose = self.pose_for_checks()
        if pose is None or not self.checkpoints_xy:
            return 0

        if self.parking_path_points and any(i >= 0 for i in self.checkpoint_path_indices):
            nearest_path_idx = self._nearest_path_index(pose)
            if nearest_path_idx >= 0:
                for k, cp_idx in enumerate(self.checkpoint_path_indices):
                    if cp_idx >= 0 and cp_idx >= nearest_path_idx:
                        self.get_logger().debug(
                            f"Start index selected by path order: nearest_path_idx={nearest_path_idx}, "
                            f"checkpoint_idx={k} (path_idx={cp_idx})"
                        )
                        return k
                self.get_logger().warn(
                    f"Nearest path idx={nearest_path_idx} is past all checkpoint path indices. "
                    f"Falling back to nearest checkpoint by distance."
                )
                # fall through to distance-based fallback

        # fallback: nearest checkpoint by configured distance metric
        px = float(pose.position.x)
        py = float(pose.position.y)
        best_i = 0
        best_d = float("inf")
        for i, (tx, ty) in enumerate(self.checkpoints_xy):
            if self.distance_mode == "x_only":
                d = abs(tx - px)
            else:
                d = math.hypot(tx - px, ty - py)
            if d < best_d:
                best_d = d
                best_i = i
        self.get_logger().debug(
            f"Start index selected by nearest checkpoint: checkpoint_idx={best_i}, dist={best_d:.3f}"
        )
        return best_i

    def _nearest_path_index(self, pose: Pose) -> int:
        if not self.parking_path_points:
            return -1
        px = float(pose.position.x)
        py = float(pose.position.y)
        best_i = -1
        best_d2 = float("inf")
        for i, (x, y) in enumerate(self.parking_path_points):
            dx = x - px
            dy = y - py
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best_i = i
        return best_i

    def _is_forward_target_reached(self, dist: float) -> Tuple[bool, str]:
        if dist <= self.checkpoint_reach_dist:
            return True, "distance"

        if self.current_forward_path_idx >= 0:
            pose = self.pose_for_checks()
            if pose is not None:
                nearest_idx = self._nearest_path_index(pose)
                if nearest_idx >= self.current_forward_path_idx:
                    return True, f"path_index:{nearest_idx}>={self.current_forward_path_idx}"

        return False, "not_reached"

    def distance_to_checkpoint(self, idx: int) -> Optional[float]:
        if idx < 0 or idx >= len(self.checkpoints_xy):
            return None
        tx, ty = self.checkpoints_xy[idx]
        return self._distance_to_point(tx, ty, use_euclidean=(self.distance_mode == "euclidean"))

    def _distance_to_point(
        self, tx: float, ty: float, use_euclidean: bool = False
    ) -> Optional[float]:
        pose = self.pose_for_checks()
        if pose is None:
            return None
        px = float(pose.position.x)
        py = float(pose.position.y)
        if not use_euclidean:
            return abs(tx - px)
        return math.hypot(tx - px, ty - py)

    def _passed_active_path_goal(self) -> bool:
        path = self._active_maneuver_path
        if not path or len(path) < 2:
            return False
        pose = self.pose_for_checks()
        if pose is None:
            return False

        prev_x, prev_y = path[-2]
        goal_x, goal_y = path[-1]
        seg_x = goal_x - prev_x
        seg_y = goal_y - prev_y
        seg_len = math.hypot(seg_x, seg_y)
        if seg_len < 1e-6:
            return False

        px = float(pose.position.x)
        py = float(pose.position.y)
        rel_x = px - goal_x
        rel_y = py - goal_y
        along = (rel_x * seg_x + rel_y * seg_y) / seg_len
        lateral = abs(rel_x * seg_y - rel_y * seg_x) / seg_len
        lateral_tol = max(0.12, 2.0 * abs(self.parking_goal_stop_dist))
        return along >= 0.0 and lateral <= lateral_tol

    def publish_cruise_speed(self):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = float(self.parking_target_speed)
        self.longitudinal_cmd_pub.publish(msg)

    def publish_stop_speed(self):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_STOP
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = 0.0
        self.longitudinal_cmd_pub.publish(msg)

    def _publish_longitudinal(self, speed: float):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = speed
        self.longitudinal_cmd_pub.publish(msg)

    @staticmethod
    def _quat_to_yaw(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = SimpleParkingOrchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
