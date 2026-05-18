#!/usr/bin/env python3

import csv
import json
import math
from enum import Enum
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from seame_msgs.msg import LongitudinalCommand
from std_msgs.msg import Bool, Int8, String


TARGET_YAW = -3.139


class State(Enum):
    IDLE = 0
    WAIT_SIGN_STOP = 1
    # DRIVE_PARKING_AREA: parking_sign 수신 후 진입. /parking/target_slot (Int8) 가
    # 도착할 때까지 parking_target_speed 로 직진. ego_x > parking_area_max_x 면 abort.
    DRIVE_PARKING_AREA = 2
    DRIVE_FORWARD = 3
    WAIT_FORWARD_STOP = 4
    PARK_IN_ARMING = 5
    PARK_IN = 6
    PARK_IN_ALIGN = 7
    PARK_IN_POST_MOVE = 8
    WAIT_PARK_OUT = 9
    PARK_OUT = 10
    PARK_OUT_ALIGN = 11
    DONE = 12


class BfmcParkingOrchestrator(Node):
    def __init__(self):
        super().__init__("bfmc_parking_orchestrator")

        self._load_params()
        self.parking_path_points, self.parking_path_node_ids = self._load_parking_path_points(
            self.parking_path_file
        )
        self.forward_targets_xy, self.forward_path_indices = self._build_forward_targets()

        self.state = State.IDLE
        self.current_map_pose: Optional[Pose] = None
        self.current_odom_pose: Optional[Pose] = None
        self.current_odom_speed_abs: Optional[float] = None
        self.current_odom_speed_stamp = None
        # current_idx 는 target_slot 수신 시 row_idx (= (slot_id-1)//2) 로 set.
        self.current_idx = -1
        self.target_slot_id: Optional[int] = None
        self.target_slot_stamp = None
        self.current_forward_target_idx = -1
        self.current_forward_path_idx = -1
        self.current_forward_xy: Optional[Tuple[float, float]] = None
        self.forward_stop_start_time = None
        self.forward_stop_stable_count = 0
        self.sign_stop_start_time = None
        self.park_in_arming_start_time = None
        self.path_park_in_start_time = None
        self.path_park_out_start_time = None
        self.parking_side = "right"
        self.park_in_goal_abs: Optional[Tuple[float, float]] = None
        self.park_out_goal_abs: Optional[Tuple[float, float]] = None
        self.park_out_target_yaw: Optional[float] = None
        self.park_in_entry_yaw: Optional[float] = None
        self._active_maneuver_path: Optional[List[Tuple[float, float]]] = None
        self._active_maneuver_yaws: Optional[List[float]] = None
        self._last_park_in_path: Optional[List[Tuple[float, float]]] = None
        self._last_park_in_yaws: Optional[List[float]] = None
        self.current_shifted_park_start_row = -1
        self.mission_started = False
        self.mission_done = False
        self.parking_mode_active = False
        self.parking_maneuver_active = False

        self._hardcoded_timer = None
        self._once_timer = None

        parking_sign_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        odom_qos = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        low_latency_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        path_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Bool, self.sign_topic, self.on_sign, parking_sign_qos)
        self.create_subscription(PoseStamped, self.map_pose_topic, self.on_map_pose, low_latency_qos)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, odom_qos)
        # /parking/target_slot (Int8, 0..10) — 0은 현재 target 무효화.
        # latched (TRANSIENT_LOCAL) 로 받아 parking 진입 전 target 갱신을 허용한다.
        self.create_subscription(
            Int8, self.target_slot_topic, self.on_target_slot, parking_sign_qos
        )

        self.longitudinal_cmd_pub = self.create_publisher(
            LongitudinalCommand, self.longitudinal_cmd_topic, low_latency_qos
        )
        self.control_pause_pub = self.create_publisher(Bool, self.control_pause_topic, 10)
        self.mode_enter_pub = self.create_publisher(
            Bool, self.parking_mode_enter_topic, parking_sign_qos
        )
        self.mode_exit_pub = self.create_publisher(
            Bool, self.parking_mode_exit_topic, parking_sign_qos
        )
        self.maneuver_active_pub = self.create_publisher(
            Bool, self.parking_maneuver_active_topic, 10
        )
        self.succeeded_pub = self.create_publisher(Bool, self.succeeded_topic, 10)
        self.auto_cmd_pub = self.create_publisher(String, self.command_topic, 10)
        self.global_path_pub = self.create_publisher(NavPath, "/global_path", path_qos)
        self.control_path_pub = self.create_publisher(NavPath, "/control_path", path_qos)

        self.timer = self.create_timer(0.1, self.on_timer)
        self.speed_timer = self.create_timer(
            1.0 / max(1.0, self.parking_speed_publish_hz), self.on_speed_timer
        )

        self.get_logger().info(
            f"bfmc_parking_orchestrator ready: "
            f"path_points={len(self.parking_path_points)} "
            f"forward_targets={len(self.forward_targets_xy)} "
            f"target_slot_topic={self.target_slot_topic} "
            f"parking_area_max_x={self.parking_area_max_x:.2f}"
        )
        if self.autostart:
            self.start_mission()

    def _load_params(self):
        defaults = {
            "config_file": "",
            "parking_path_file": "",
            # Do not use [] as default. In ROS 2 Humble + rclpy, empty list can be
            # inferred as BYTE_ARRAY and conflict with INTEGER_ARRAY YAML overrides.
            "forward_indices": [-1],
            # Optional: select forward targets by graph node id contained in
            # parking_path_file CSV "node_id" column.
            "forward_node_ids": [""],
            # Optional: select forward targets by x-coordinates. Each value is
            # matched to nearest parking_path_file point by x in non-decreasing
            # path order.
            "forward_x_values": [-1.0],
            "park_in_path_mode": "shifted_default_path",
            "park_out_path_mode": "reverse_park_in",
            "park_in_left_template_source_slot": 2,
            "park_in_left_template_apply_slots": [-1],
            "park_in_right_template_source_target_slot": -1,
            "park_in_right_template_apply_target_slots": [-1],
            "park_shift_source_start_rows": [-1],
            "park_in_shift_ramp_done_rows": [-1],
            "park_out_shift_ramp_done_rows": [-1],
            "park_shift_source_end_rows": [-1],
            "park_shift_y_offset_start": 0.0,
            "park_shift_y_offset_final": 0.35,
            "park_in_right_shift_y_offset_finals": [-1.0],
            "park_in_bridge_samples": 16,
            "park_out_bridge_samples": 16,
            "parking_goal_stop_dist": 0.08,
            "path_park_in_timeout_sec": 12.0,
            "path_park_in_timeout_hardcoded_park_out": True,
            "path_park_out_timeout_sec": 5.0,
            "use_path_based_park_in": True,
            "use_hardcoded_park_in": False,
            # If true, exit parking mode after park-in/alignment without park-out.
            "skip_park_out": False,
            "skip_park_out_wait_sec": 0.0,
            "use_hardcoded_park_out": True,
            "sign_topic": "/parking/sign",
            "map_pose_topic": "/global_pose",
            "odom_topic": "/odometry/filtered",
            # /parking/target_slot (Int8, 1..10) — obstacle_roi_filter v6 가 결정.
            "target_slot_topic": "/parking/target_slot",
            # ego_x 이 이 값 이상이면 DRIVE_PARKING_AREA 타임아웃 (mission abort).
            "parking_area_max_x": 13.50,
            "longitudinal_cmd_topic": "/longitudinal_cmd",
            "control_pause_topic": "/parking/control_pause",
            "parking_mode_enter_topic": "/parking/mode_enter",
            "parking_mode_exit_topic": "/parking/mode_exit",
            "parking_maneuver_active_topic": "/parking/maneuver_active",
            "succeeded_topic": "/parking/succeeded",
            "command_topic": "/parking/legacy_command",
            "parking_target_speed": 12.0,
            # Cruise speed used during DRIVE_PARKING_AREA / DRIVE_FORWARD. If <= 0
            # falls back to parking_target_speed.
            "drive_cruise_speed": -1.0,
            # LongitudinalCommand reason for drive cruise.
            # Use "none" to avoid parking-specific speed floor/slowdown chain in global_control.
            # Allowed: none | parking
            "drive_cruise_reason": "none",
            "parking_speed_publish_hz": 10.0,
            # When sign is detected, force immediate stop for this duration before
            # entering parking mode/logic. 0.0 disables this pre-stop behavior.
            "sign_stop_sec": 2.0,
            # Forward target 도달 판정 거리.
            "forward_reach_dist": 0.10,
            # Right-side parking can stop earlier than left-side parking.
            "right_forward_x_offset": 0.0,
            # Minimum stop duration after reaching forward target before parking starts.
            "forward_stop_sec": 0.5,
            # Also require odometry speed to be near zero for several timer cycles.
            "forward_stop_speed_threshold": 0.02,
            "forward_stop_stable_cycles": 3,
            "forward_stop_odom_timeout_sec": 0.5,
            "forward_stop_max_sec": 2.5,
            # Pause global control, publish the park-in path and negative speed, then unpause.
            "park_in_arming_sec": 0.20,
            "distance_mode": "x_only",  # x_only | euclidean
            "autostart": False,
            "allow_restart": False,
            # Hardcoded parking steps: [steer_deg, speed_mps, duration_sec, ...]
            "park_in_steps": [
                25.0,
                -10.0,
                4.0,
                0.0,
                -10.0,
                2.0,
                -25.0,
                -10.0,
                4.0,
                0.0,
                10.0,
                1.5,
            ],
            # Simulation reference logic:
            # detection=right -> park left / detection=left,none -> park right
            "park_in_left_steps": [
                -25.0,
                -10.0,
                4.0,
                0.0,
                -10.0,
                2.2,
                25.0,
                -10.0,
                3.8,
                0.0,
                10.0,
                1.5,
            ],
            "park_in_right_steps": [
                25.0,
                -10.0,
                4.0,
                0.0,
                -10.0,
                2.2,
                -25.0,
                -10.0,
                3.8,
                0.0,
                10.0,
                1.5,
            ],
            "park_in_to_park_out_wait_sec": 3.0,
            "use_park_in_imu_yaw_align": False,
            "park_in_imu_yaw_align_tol": 0.05,
            "park_in_imu_yaw_align_max_sec": 3.0,
            "park_in_imu_yaw_align_steer_deg": 25.0,
            "park_in_imu_yaw_align_speed": 15.0,
            "park_in_imu_yaw_align_reverse_steer_sign": -1.0,
            "park_in_imu_yaw_align_post_steps": [0.0, -10.0, 1.0],
            "park_in_imu_yaw_align_target_drive_max_sec": 5.0,
            "park_out_steps": [
                0.0,
                0.00,
                2.0,
                0.0,
                -10.0,
                1.5,
                -25.0,
                10.0,
                4.0,
                0.0,
                10.0,
                2.0,
            ],
            "park_out_left_steps": [
                0.0,
                0.0,
                2.0,
                0.0,
                -10.0,
                1.5,
                25.0,
                10.0,
                4.0,
                0.0,
                10.0,
                2.0,
            ],
            "park_out_right_steps": [
                0.0,
                0.0,
                2.0,
                0.0,
                -10.0,
                1.5,
                -25.0,
                10.0,
                4.0,
                0.0,
                10.0,
                2.0,
            ],
            # If True, run an additional yaw-alignment phase before parking exit.
            # Path-based park-out uses the generated path's final yaw when available.
            "use_park_out_final_align": True,
            "park_out_final_target_yaw": TARGET_YAW,
            "park_out_final_steer_deg": 25.0,
            "park_out_final_speed": 0.10,
            "park_out_final_yaw_tol": 0.05,
            "park_out_final_yaw_max_sec": 8.0,
            "park_out_final_reverse_steer_sign": -1.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)

        self.config_file = str(self.get_parameter("config_file").value).strip()
        self.parking_path_file = self._resolve_repo_relative_path(
            self.config_file, str(self.get_parameter("parking_path_file").value).strip()
        )

        self.forward_indices_raw = self._parse_nonnegative_int_list(
            list(self.get_parameter("forward_indices").value)
        )
        self.forward_node_ids_raw = self._parse_nonnegative_int_list(
            list(self.get_parameter("forward_node_ids").value)
        )
        self.forward_x_values_raw = self._parse_nonnegative_float_list(
            list(self.get_parameter("forward_x_values").value)
        )
        self.sign_topic = str(self.get_parameter("sign_topic").value)
        self.map_pose_topic = str(self.get_parameter("map_pose_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.target_slot_topic = str(self.get_parameter("target_slot_topic").value)
        self.parking_area_max_x = float(self.get_parameter("parking_area_max_x").value)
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
        self.drive_cruise_speed = float(self.get_parameter("drive_cruise_speed").value)
        if self.drive_cruise_speed <= 0.0:
            self.drive_cruise_speed = self.parking_target_speed
        drive_reason_raw = (
            str(self.get_parameter("drive_cruise_reason").value).strip().lower()
        )
        if drive_reason_raw in ("parking", "park"):
            self.drive_cruise_reason = LongitudinalCommand.REASON_PARKING
        elif drive_reason_raw in ("none", "normal", "default", ""):
            self.drive_cruise_reason = LongitudinalCommand.REASON_NONE
        else:
            self.drive_cruise_reason = LongitudinalCommand.REASON_NONE
            self.get_logger().warn(
                f"Unknown drive_cruise_reason='{drive_reason_raw}'. Fallback to 'none'."
            )
        self.parking_speed_publish_hz = float(self.get_parameter("parking_speed_publish_hz").value)
        self.park_in_path_mode = str(self.get_parameter("park_in_path_mode").value).strip().lower()
        self.park_out_path_mode = str(self.get_parameter("park_out_path_mode").value).strip().lower()
        self.park_in_left_template_source_slot = int(
            self.get_parameter("park_in_left_template_source_slot").value
        )
        self.park_in_left_template_apply_slots = self._parse_nonnegative_int_list(
            list(self.get_parameter("park_in_left_template_apply_slots").value)
        )
        self.park_in_right_template_source_target_slot = int(
            self.get_parameter("park_in_right_template_source_target_slot").value
        )
        self.park_in_right_template_apply_target_slots = self._parse_nonnegative_int_list(
            list(self.get_parameter("park_in_right_template_apply_target_slots").value)
        )
        self.park_shift_source_start_rows = self._parse_nonnegative_int_list(
            list(self.get_parameter("park_shift_source_start_rows").value)
        )
        self.park_in_shift_ramp_done_rows = self._parse_nonnegative_int_list(
            list(self.get_parameter("park_in_shift_ramp_done_rows").value)
        )
        self.park_out_shift_ramp_done_rows = self._parse_nonnegative_int_list(
            list(self.get_parameter("park_out_shift_ramp_done_rows").value)
        )
        self.park_shift_source_end_rows = self._parse_nonnegative_int_list(
            list(self.get_parameter("park_shift_source_end_rows").value)
        )
        self.park_shift_y_offset_start = float(
            self.get_parameter("park_shift_y_offset_start").value
        )
        self.park_shift_y_offset_final = float(
            self.get_parameter("park_shift_y_offset_final").value
        )
        self.park_in_right_shift_y_offset_finals = self._parse_nonnegative_float_list(
            list(self.get_parameter("park_in_right_shift_y_offset_finals").value)
        )
        self.park_in_bridge_samples = int(self.get_parameter("park_in_bridge_samples").value)
        self.park_out_bridge_samples = int(self.get_parameter("park_out_bridge_samples").value)
        self.parking_goal_stop_dist = float(self.get_parameter("parking_goal_stop_dist").value)
        self.path_park_in_timeout_sec = float(
            self.get_parameter("path_park_in_timeout_sec").value
        )
        self.path_park_in_timeout_hardcoded_park_out = bool(
            self.get_parameter("path_park_in_timeout_hardcoded_park_out").value
        )
        self.path_park_out_timeout_sec = float(
            self.get_parameter("path_park_out_timeout_sec").value
        )
        self.use_path_based_park_in = bool(self.get_parameter("use_path_based_park_in").value)
        self.use_hardcoded_park_in = bool(self.get_parameter("use_hardcoded_park_in").value)
        self.skip_park_out = bool(self.get_parameter("skip_park_out").value)
        self.skip_park_out_wait_sec = float(
            self.get_parameter("skip_park_out_wait_sec").value
        )
        self.use_hardcoded_park_out = bool(self.get_parameter("use_hardcoded_park_out").value)
        self.sign_stop_sec = float(self.get_parameter("sign_stop_sec").value)
        self.forward_reach_dist = float(self.get_parameter("forward_reach_dist").value)
        self.right_forward_x_offset = float(
            self.get_parameter("right_forward_x_offset").value
        )
        self.forward_stop_sec = float(self.get_parameter("forward_stop_sec").value)
        self.forward_stop_speed_threshold = float(
            self.get_parameter("forward_stop_speed_threshold").value
        )
        self.forward_stop_stable_cycles = int(
            self.get_parameter("forward_stop_stable_cycles").value
        )
        self.forward_stop_odom_timeout_sec = float(
            self.get_parameter("forward_stop_odom_timeout_sec").value
        )
        self.forward_stop_max_sec = float(self.get_parameter("forward_stop_max_sec").value)
        self.park_in_arming_sec = float(self.get_parameter("park_in_arming_sec").value)
        self.distance_mode = str(self.get_parameter("distance_mode").value).strip().lower()
        self.autostart = bool(self.get_parameter("autostart").value)
        self.allow_restart = bool(self.get_parameter("allow_restart").value)

        self.park_in_steps = self._parse_step_triples(
            list(self.get_parameter("park_in_steps").value), "park_in_steps"
        )
        self.park_in_left_steps = self._parse_step_triples(
            list(self.get_parameter("park_in_left_steps").value), "park_in_left_steps"
        )
        self.park_in_right_steps = self._parse_step_triples(
            list(self.get_parameter("park_in_right_steps").value), "park_in_right_steps"
        )
        self.park_in_to_park_out_wait_sec = float(
            self.get_parameter("park_in_to_park_out_wait_sec").value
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
            list(self.get_parameter("park_in_imu_yaw_align_post_steps").value),
            "park_in_imu_yaw_align_post_steps",
        )
        self.park_in_imu_yaw_align_target_drive_max_sec = float(
            self.get_parameter("park_in_imu_yaw_align_target_drive_max_sec").value
        )
        self.park_out_steps = self._parse_step_triples(
            list(self.get_parameter("park_out_steps").value), "park_out_steps"
        )
        self.park_out_left_steps = self._parse_step_triples(
            list(self.get_parameter("park_out_left_steps").value), "park_out_left_steps"
        )
        self.park_out_right_steps = self._parse_step_triples(
            list(self.get_parameter("park_out_right_steps").value), "park_out_right_steps"
        )
        self.use_park_out_final_align = bool(
            self.get_parameter("use_park_out_final_align").value
        )
        self.park_out_final_target_yaw = float(self.get_parameter("park_out_final_target_yaw").value)
        self.park_out_final_steer_deg = float(self.get_parameter("park_out_final_steer_deg").value)
        self.park_out_final_speed = float(self.get_parameter("park_out_final_speed").value)
        self.park_out_final_yaw_tol = float(self.get_parameter("park_out_final_yaw_tol").value)
        self.park_out_final_yaw_max_sec = float(self.get_parameter("park_out_final_yaw_max_sec").value)
        self.park_out_final_reverse_steer_sign = float(
            self.get_parameter("park_out_final_reverse_steer_sign").value
        )

        if self.distance_mode not in ("x_only", "euclidean"):
            self.get_logger().warn(
                f"Unknown distance_mode='{self.distance_mode}'. Fallback to 'x_only'."
            )
            self.distance_mode = "x_only"
        if self.park_in_path_mode not in ("shifted_default_path",):
            self.get_logger().warn(
                f"Unknown park_in_path_mode='{self.park_in_path_mode}'. Fallback to 'shifted_default_path'."
            )
            self.park_in_path_mode = "shifted_default_path"
        if self.park_out_path_mode not in ("reverse_park_in", "shifted_default_path"):
            self.get_logger().warn(
                f"Unknown park_out_path_mode='{self.park_out_path_mode}'. Fallback to 'reverse_park_in'."
            )
            self.park_out_path_mode = "reverse_park_in"

    @staticmethod
    def _resolve_repo_relative_path(config_file_path: str, raw_path: str) -> str:
        if not raw_path:
            return ""
        p = Path(raw_path)
        if p.is_absolute() or p.exists():
            return str(p)
        if config_file_path:
            c = Path(config_file_path)
            if c.exists():
                # config path: <repo>/src/parking_system/config/*.yaml
                repo_root = c.parent.parent.parent
                candidate = (repo_root / p).resolve()
                return str(candidate)
        return str(p)

    @staticmethod
    def _parse_nonnegative_int_list(raw: List[object]) -> List[int]:
        out: List[int] = []
        for v in raw:
            try:
                iv = int(str(v).strip())
            except Exception:
                continue
            if iv >= 0:
                out.append(iv)
        return out

    @staticmethod
    def _parse_nonnegative_float_list(raw: List[object]) -> List[float]:
        out: List[float] = []
        for v in raw:
            try:
                fv = float(v)
            except Exception:
                continue
            if not math.isfinite(fv):
                continue
            if fv >= 0.0:
                out.append(fv)
        return out

    def _parse_step_triples(self, raw: List[float], name: str) -> List[Tuple[float, float, float]]:
        vals: List[float] = []
        for v in raw:
            try:
                vals.append(float(v))
            except Exception:
                continue
        if not vals:
            self.get_logger().warn(f"{name} is empty")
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

    def _load_parking_path_points(self, path: str) -> Tuple[List[Tuple[float, float]], List[int]]:
        if not path:
            return [], []
        p = Path(path)
        if not p.exists():
            self.get_logger().warn(f"parking_path_file not found: {path}")
            return [], []
        points: List[Tuple[float, float]] = []
        node_ids: List[int] = []
        try:
            with p.open("r", newline="") as f:
                reader = csv.DictReader(f)
                if reader.fieldnames and "x" in reader.fieldnames and "y" in reader.fieldnames:
                    has_node_id = "node_id" in reader.fieldnames
                    for row in reader:
                        try:
                            points.append((float(row["x"]), float(row["y"])))
                            node_id = -1
                            if has_node_id:
                                try:
                                    node_id = int(str(row.get("node_id", "")).strip())
                                except Exception:
                                    node_id = -1
                            node_ids.append(node_id)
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
                            node_ids.append(-1)
                        except Exception:
                            continue
        except Exception as e:
            self.get_logger().warn(f"Failed to read parking_path_file '{path}': {e}")
            return [], []
        if not points:
            self.get_logger().warn(f"parking_path_file has no valid points: {path}")
            return [], []
        if len(node_ids) != len(points):
            node_ids = [-1 for _ in points]
        return points, node_ids

    def _node_id_to_path_indices(self) -> Dict[int, List[int]]:
        out: Dict[int, List[int]] = {}
        for i, node_id in enumerate(self.parking_path_node_ids):
            if node_id < 0:
                continue
            if node_id not in out:
                out[node_id] = []
            out[node_id].append(i)
        return out

    def _resolve_path_indices(self, raw_values: List[int], label: str) -> List[int]:
        if not raw_values or not self.parking_path_points:
            return []
        out: List[int] = []
        n = len(self.parking_path_points)
        node_lookup = self._node_id_to_path_indices()
        for v in raw_values:
            if 0 <= v < n:
                out.append(v)
                continue
            if v in node_lookup:
                out.append(node_lookup[v][0])
                self.get_logger().info(
                    f"{label}: interpreted value {v} as node_id -> path_idx={node_lookup[v][0]}"
                )
                continue
            self.get_logger().warn(f"{label}: value {v} is out of range and no matching node_id exists")
        return out

    def _indices_from_node_ids(self, node_ids: List[int], label: str) -> List[int]:
        if not node_ids or not self.parking_path_points:
            return []
        lookup = self._node_id_to_path_indices()
        if not lookup:
            self.get_logger().warn(
                f"{label} configured but parking_path_file has no valid node_id column values."
            )
            return []
        out: List[int] = []
        for node_id in node_ids:
            path_indices = lookup.get(node_id)
            if not path_indices:
                self.get_logger().warn(f"{label}: node_id {node_id} not found in parking_path_file")
                continue
            out.append(path_indices[0])
        return out

    def _indices_from_x_values(self, x_values: List[float], label: str) -> List[int]:
        if not x_values or not self.parking_path_points:
            return []
        out: List[int] = []
        start_idx = 0
        n = len(self.parking_path_points)
        for x_target in x_values:
            if start_idx >= n:
                self.get_logger().warn(
                    f"{label}: no remaining path points to map x={x_target:.6f}"
                )
                break
            best_idx = start_idx
            best_err = abs(self.parking_path_points[start_idx][0] - x_target)
            for i in range(start_idx + 1, n):
                err = abs(self.parking_path_points[i][0] - x_target)
                if err < best_err:
                    best_err = err
                    best_idx = i
            out.append(best_idx)
            mapped_x, mapped_y = self.parking_path_points[best_idx]
            self.get_logger().info(
                f"{label}: x={x_target:.6f} -> path_idx={best_idx} "
                f"(x={mapped_x:.6f}, y={mapped_y:.6f}, |dx|={best_err:.6f})"
            )
            start_idx = best_idx + 1
        return out

    def _nearest_path_index_by_x(self, x_target: float) -> int:
        if not self.parking_path_points:
            return -1
        best_idx = 0
        best_err = abs(float(self.parking_path_points[0][0]) - float(x_target))
        for i in range(1, len(self.parking_path_points)):
            err = abs(float(self.parking_path_points[i][0]) - float(x_target))
            if err < best_err:
                best_err = err
                best_idx = i
        return best_idx

    def _build_forward_targets(self) -> Tuple[List[Tuple[float, float]], List[int]]:
        has_forward_cfg = bool(
            self.forward_indices_raw or self.forward_node_ids_raw or self.forward_x_values_raw
        )
        if not has_forward_cfg:
            return [], []
        if not self.parking_path_points:
            self.get_logger().warn(
                "Forward targets configured but parking_path_file is unavailable. "
                "Forward drive phase will be skipped."
            )
            return [], []

        targets_idx = self._resolve_path_indices(self.forward_indices_raw, "forward_indices")
        if not targets_idx:
            targets_idx = self._indices_from_node_ids(self.forward_node_ids_raw, "forward_node_ids")
        if not targets_idx:
            targets_idx = self._indices_from_x_values(self.forward_x_values_raw, "forward_x_values")
        if not targets_idx:
            return [], []

        targets_xy: List[Tuple[float, float]] = [self.parking_path_points[i] for i in targets_idx]
        return targets_xy, targets_idx

    def on_map_pose(self, msg: PoseStamped):
        self.current_map_pose = msg.pose

    def on_odom(self, msg: Odometry):
        self.current_odom_pose = msg.pose.pose
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        self.current_odom_speed_abs = math.hypot(vx, vy)
        self.current_odom_speed_stamp = self.get_clock().now()

    def on_target_slot(self, msg: Int8):
        # obstacle_roi_filter v6 가 결정한 슬롯. 1..10, 0은 target invalidation.
        try:
            slot_id = int(msg.data)
        except (TypeError, ValueError):
            return
        if slot_id == 0:
            self._clear_target_slot_from_perception()
            return
        if not (1 <= slot_id <= 10):
            self.get_logger().warn(
                f"on_target_slot: out-of-range slot_id={slot_id}. ignored."
            )
            return
        if not self._can_accept_target_slot_update():
            if self.state in (State.IDLE, State.DONE):
                return
            self.get_logger().warn(
                f"target_slot update ignored in state={self.state.name}: slot {slot_id}"
            )
            return
        if self.target_slot_id == slot_id:
            return
        prev_slot_id = self.target_slot_id
        self.target_slot_id = slot_id
        self.target_slot_stamp = self.get_clock().now()
        action = "updated" if prev_slot_id is not None else "received"
        self.get_logger().info(
            f"target_slot {action}: slot {slot_id} "
            f"(row {(slot_id - 1) // 2}, side {'L' if slot_id % 2 == 1 else 'R'})"
        )

    def _can_accept_target_slot_update(self) -> bool:
        return self.state in (State.WAIT_SIGN_STOP, State.DRIVE_PARKING_AREA)

    def _can_clear_target_slot_from_perception(self) -> bool:
        return self.state in (
            State.WAIT_SIGN_STOP,
            State.DRIVE_PARKING_AREA,
            State.DRIVE_FORWARD,
            State.WAIT_FORWARD_STOP,
        )

    def _clear_target_slot_from_perception(self):
        if not self._can_clear_target_slot_from_perception():
            if self.state in (State.IDLE, State.DONE):
                return
            self.get_logger().warn(
                f"target_slot invalidation ignored in state={self.state.name}"
            )
            return
        if self.target_slot_id is None and self.current_forward_xy is None:
            return
        old_slot_id = self.target_slot_id
        self.target_slot_id = None
        self.target_slot_stamp = None
        self.current_idx = -1
        self.parking_side = "right"
        if self.state in (State.DRIVE_FORWARD, State.WAIT_FORWARD_STOP):
            self._clear_forward_target()
            self.forward_stop_start_time = None
            self.forward_stop_stable_count = 0
            self.park_in_arming_start_time = None
            self.state = State.DRIVE_PARKING_AREA
            self.control_pause_pub.publish(Bool(data=False))
            self.publish_cruise_speed()
        self.get_logger().warn(
            f"target_slot invalidated by perception: previous slot {old_slot_id}"
        )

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
            self.get_logger().info(
                f"Parking sign detected -> immediate STOP for {self.sign_stop_sec:.1f}s before parking start"
            )
            return

        self.start_mission()

    def start_mission(self):
        if not self.forward_targets_xy:
            self.get_logger().error(
                "No forward_targets configured. Mission cannot start."
            )
            return
        self._start_drive_mission()

    def _start_drive_mission(self):
        self.mission_started = True
        self.mission_done = False
        self.state = State.DRIVE_PARKING_AREA
        self.current_idx = -1
        self._clear_forward_target()
        self.forward_stop_start_time = None
        self.forward_stop_stable_count = 0
        self.sign_stop_start_time = None
        self.park_in_arming_start_time = None
        self.path_park_in_start_time = None
        self.path_park_out_start_time = None
        self.parking_side = "right"
        self.park_in_goal_abs = None
        self.park_out_goal_abs = None
        self.park_out_target_yaw = None
        self.park_in_entry_yaw = None
        self._active_maneuver_path = None
        self._active_maneuver_yaws = None
        self._last_park_in_path = None
        self._last_park_in_yaws = None
        self.current_shifted_park_start_row = -1

        self._enter_parking_mode_if_needed()
        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()

        self.get_logger().info(
            f"Mission started -> DRIVE_PARKING_AREA. waiting for {self.target_slot_topic} "
            f"(parking_area_max_x={self.parking_area_max_x:.2f})"
        )

    def finish_mission(self, publish_stop: bool = True):
        self._cancel_timers()
        self._brake()  # Reset legacy adapter speed to 0 before unpausing global_control
        if publish_stop:
            self.publish_stop_speed()
        self.control_pause_pub.publish(Bool(data=False))
        if self.parking_mode_active:
            self.mode_exit_pub.publish(Bool(data=True))
        self.succeeded_pub.publish(Bool(data=True))

        self.mission_started = False
        self.mission_done = True
        self.parking_mode_active = False
        self._set_parking_maneuver_active(False)
        self.state = State.DONE
        self._clear_forward_target()
        self.forward_stop_start_time = None
        self.forward_stop_stable_count = 0
        self.sign_stop_start_time = None
        self.park_in_arming_start_time = None
        self.path_park_in_start_time = None
        self.path_park_out_start_time = None
        self.parking_side = "right"
        self.park_in_goal_abs = None
        self.park_out_goal_abs = None
        self.park_out_target_yaw = None
        self.park_in_entry_yaw = None
        self._active_maneuver_path = None
        self._active_maneuver_yaws = None
        self._last_park_in_path = None
        self._last_park_in_yaws = None
        self.current_shifted_park_start_row = -1
        self.target_slot_id = None
        self.target_slot_stamp = None
        self.get_logger().info("Mission complete.")

    def on_speed_timer(self):
        if not self.mission_started:
            return
        if self.state in (State.DRIVE_PARKING_AREA, State.DRIVE_FORWARD):
            self.publish_cruise_speed()
            return
        if self.state in (
            State.WAIT_SIGN_STOP,
            State.WAIT_FORWARD_STOP,
            State.WAIT_PARK_OUT,
        ):
            if self.state == State.WAIT_PARK_OUT:
                self.control_pause_pub.publish(Bool(data=True))
                self._brake()
            self.publish_stop_speed()
            return
        if self.state == State.PARK_IN_ARMING and self._active_maneuver_path:
            self.control_pause_pub.publish(Bool(data=True))
            self._set_parking_maneuver_active(False)
            path_msg = self._build_path_msg(self._active_maneuver_path, self._active_maneuver_yaws)
            self._publish_maneuver_path(path_msg)
            self._publish_longitudinal(float(-abs(self.parking_target_speed)))
            return
        if self.state == State.PARK_IN and self._active_maneuver_path:
            self._set_parking_maneuver_active(True)
            path_msg = self._build_path_msg(self._active_maneuver_path, self._active_maneuver_yaws)
            self._publish_maneuver_path(path_msg)
            self._publish_longitudinal(float(-abs(self.parking_target_speed)))
            return
        if self.state == State.PARK_OUT and self._active_maneuver_path:
            self._set_parking_maneuver_active(True)
            path_msg = self._build_path_msg(self._active_maneuver_path, self._active_maneuver_yaws)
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
            self.get_logger().info("Pre-stop complete -> start parking mission")
            self._start_drive_mission()
            return

        if self.state == State.DRIVE_PARKING_AREA:
            # /parking/target_slot 도착 시 row_idx 산출 후 DRIVE_FORWARD 진입.
            if self.target_slot_id is not None:
                self.current_idx = (self.target_slot_id - 1) // 2
                self.parking_side = (
                    "left" if self.target_slot_id % 2 == 1 else "right"
                )
                if not self._start_forward_drive():
                    self.get_logger().error(
                        f"forward target missing for row {self.current_idx}. abort."
                    )
                    self.finish_mission(publish_stop=True)
                return

            # parking_area_max_x 타임아웃 검사.
            pose = self.pose_for_checks()
            if pose is not None:
                ego_x = float(pose.position.x)
                if ego_x > self.parking_area_max_x:
                    self.get_logger().warn(
                        f"DRIVE_PARKING_AREA timeout: ego_x={ego_x:.3f} > "
                        f"max={self.parking_area_max_x:.3f}. abort."
                    )
                    self.finish_mission(publish_stop=True)
            return

        if self.state == State.DRIVE_FORWARD:
            if self.current_forward_xy is None:
                self.get_logger().error(
                    "Forward target missing while DRIVE_FORWARD. abort."
                )
                self.finish_mission(publish_stop=True)
                return
            fx, fy = self.current_forward_xy
            dist = self._distance_to_point(fx, fy, use_euclidean=True)
            if dist is None:
                return
            reached_by_distance = dist <= self.forward_reach_dist
            overshot_by_x = self._forward_target_overshot_by_x(fx)
            if reached_by_distance or overshot_by_x:
                self.state = State.WAIT_FORWARD_STOP
                self.forward_stop_start_time = self.get_clock().now()
                self.forward_stop_stable_count = 0
                self.control_pause_pub.publish(Bool(data=False))
                self.publish_stop_speed()
                reach_reason = "distance" if reached_by_distance else "x_overshoot"
                self.get_logger().info(
                    f"Forward target reached idx={self.current_forward_target_idx + 1}/"
                    f"{len(self.forward_targets_xy)} "
                    f"(path_idx={self.current_forward_path_idx}, "
                    f"target=({fx:.4f}, {fy:.4f}), dist={dist:.3f}, "
                    f"reason={reach_reason}) -> stop {self.forward_stop_sec:.1f}s"
                )
            return

        if self.state == State.WAIT_FORWARD_STOP:
            self.control_pause_pub.publish(Bool(data=False))
            self.publish_stop_speed()
            if self.forward_stop_start_time is None:
                self.forward_stop_start_time = self.get_clock().now()
                self.forward_stop_stable_count = 0
                return
            elapsed = (self.get_clock().now() - self.forward_stop_start_time).nanoseconds / 1e9
            speed_abs = self._fresh_odom_speed_abs()
            stable_cycles = max(0, int(self.forward_stop_stable_cycles))
            if stable_cycles <= 0:
                speed_stable = True
            elif speed_abs is not None and speed_abs <= max(0.0, self.forward_stop_speed_threshold):
                self.forward_stop_stable_count += 1
                speed_stable = self.forward_stop_stable_count >= stable_cycles
            else:
                self.forward_stop_stable_count = 0
                speed_stable = False

            min_elapsed = elapsed >= max(0.0, self.forward_stop_sec)
            max_elapsed = (
                self.forward_stop_max_sec > 0.0
                and elapsed >= max(self.forward_stop_sec, self.forward_stop_max_sec)
            )
            if not (min_elapsed and speed_stable):
                if max_elapsed:
                    self.get_logger().warn(
                        f"Forward stop speed wait timed out after {elapsed:.2f}s "
                        f"(speed={'unknown' if speed_abs is None else f'{speed_abs:.3f}'}, "
                        f"stable={self.forward_stop_stable_count}/{stable_cycles})"
                    )
                else:
                    return
            speed_text = "unknown" if speed_abs is None else f"{speed_abs:.3f}"
            self.get_logger().info(
                f"Forward stop complete -> arm parking "
                f"(elapsed={elapsed:.2f}s, speed={speed_text}, "
                f"stable={self.forward_stop_stable_count}/{stable_cycles})"
            )
            self._start_parking()
            return

        if self.state == State.PARK_IN_ARMING:
            self.control_pause_pub.publish(Bool(data=True))
            if self._active_maneuver_path:
                path_msg = self._build_path_msg(
                    self._active_maneuver_path, self._active_maneuver_yaws
                )
                self._publish_maneuver_path(path_msg)
                self._publish_longitudinal(float(-abs(self.parking_target_speed)))
            if self.park_in_arming_start_time is None:
                self.park_in_arming_start_time = self.get_clock().now()
                return
            elapsed = (self.get_clock().now() - self.park_in_arming_start_time).nanoseconds / 1e9
            if elapsed < max(0.0, self.park_in_arming_sec):
                return
            self._release_path_based_park_in()
            return

        if self.state == State.PARK_IN and self.park_in_goal_abs is not None:
            goal_x, goal_y = self.park_in_goal_abs
            dist = self._distance_to_point(goal_x, goal_y, use_euclidean=True)
            reached_by_distance = dist is not None and dist <= self.parking_goal_stop_dist
            reached_by_passed_goal = self._maneuver_goal_passed(State.PARK_IN)
            if reached_by_distance or reached_by_passed_goal:
                reason = "distance" if reached_by_distance else "passed_goal"
                dist_text = "unknown" if dist is None else f"{dist:.3f}"
                self.get_logger().info(
                    f"Park-in path goal reached (dist={dist_text}, reason={reason})"
                )
                self._on_park_in_complete()
            elif self._path_park_in_timed_out():
                self._fallback_to_hardcoded_park_out_after_park_in_timeout(dist)
            return

        if self.state == State.PARK_OUT and self.park_out_goal_abs is not None:
            goal_x, goal_y = self.park_out_goal_abs
            dist = self._distance_to_point(goal_x, goal_y, use_euclidean=True)
            reached_by_distance = dist is not None and dist <= self.parking_goal_stop_dist
            reached_by_passed_goal = self._maneuver_goal_passed(State.PARK_OUT)
            if reached_by_distance or reached_by_passed_goal:
                reason = "distance" if reached_by_distance else "passed_goal"
                dist_text = "unknown" if dist is None else f"{dist:.3f}"
                self.get_logger().info(
                    f"Park-out path goal reached (dist={dist_text}, reason={reason})"
                )
                self._on_park_out_path_goal_reached()
            elif self._path_park_out_timed_out():
                self._complete_park_out_after_timeout(dist)
            return

    def _start_parking(self):
        if self.use_hardcoded_park_in:
            self._start_hardcoded_parking()
            return
        if self.use_path_based_park_in and self._start_path_based_park_in():
            return
        self.get_logger().warn("Path-based park-in failed. Falling back to hardcoded parking.")
        self._start_hardcoded_parking()

    def _start_hardcoded_parking(self):
        park_in_steps = self._park_in_steps_for_side()
        park_out_steps = self._park_out_steps_for_side()
        if not park_in_steps or not park_out_steps:
            self.get_logger().warn("Park steps are empty. Finishing mission without hardcoded parking.")
            self.finish_mission(publish_stop=True)
            return

        self._clear_forward_target()
        self.forward_stop_start_time = None
        self.forward_stop_stable_count = 0
        self.park_in_arming_start_time = None
        self.state = State.PARK_IN
        self.park_in_goal_abs = None
        self.park_out_goal_abs = None
        self.path_park_in_start_time = None
        self.park_in_entry_yaw = (
            self._quat_to_yaw(self.current_map_pose.orientation)
            if self.current_map_pose is not None
            else None
        )
        self._active_maneuver_path = None
        self._active_maneuver_yaws = None
        self._set_parking_maneuver_active(False)
        self.control_pause_pub.publish(Bool(data=True))
        self.publish_stop_speed()
        self.get_logger().info(f"Start hardcoded parking: side={self.parking_side}")
        self._run_sequence(park_in_steps, on_complete=self._on_park_in_complete)

    def _start_path_based_park_in(self) -> bool:
        built_path = self._build_path_based_park_in()
        if built_path is None:
            return False
        abs_points, abs_yaws = built_path
        if not abs_points:
            return False

        self._clear_forward_target()
        self.forward_stop_start_time = None
        self.forward_stop_stable_count = 0
        self.park_in_arming_start_time = self.get_clock().now()
        self.state = State.PARK_IN_ARMING
        self._set_parking_maneuver_active(False)
        self.park_in_goal_abs = abs_points[-1]
        self.park_out_goal_abs = abs_points[0]
        self.path_park_in_start_time = None
        self.park_in_entry_yaw = (
            self._quat_to_yaw(self.current_map_pose.orientation)
            if self.current_map_pose is not None
            else None
        )
        self._active_maneuver_path = abs_points
        self._active_maneuver_yaws = abs_yaws
        self._last_park_in_path = list(abs_points)
        self._last_park_in_yaws = list(abs_yaws)

        path_msg = self._build_path_msg(abs_points, abs_yaws)
        self._publish_maneuver_path(path_msg)
        self.control_pause_pub.publish(Bool(data=True))
        self._publish_longitudinal(float(-abs(self.parking_target_speed)))
        gx, gy = self.park_in_goal_abs
        self.get_logger().info(
            f"Arm path-based park IN: side={self.parking_side}, "
            f"goal=({gx:.4f}, {gy:.4f}), points={len(abs_points)}, "
            f"arming={max(0.0, self.park_in_arming_sec):.2f}s"
        )
        return True

    def _release_path_based_park_in(self):
        if self.state != State.PARK_IN_ARMING:
            return
        if not self._active_maneuver_path:
            self.get_logger().warn("Park-in arming had no active path. Falling back to hardcoded parking.")
            self._start_hardcoded_parking()
            return
        self.state = State.PARK_IN
        self._set_parking_maneuver_active(True)
        self.path_park_in_start_time = self.get_clock().now()
        path_msg = self._build_path_msg(self._active_maneuver_path, self._active_maneuver_yaws)
        self._publish_maneuver_path(path_msg)
        self._publish_longitudinal(float(-abs(self.parking_target_speed)))
        self.control_pause_pub.publish(Bool(data=False))
        gx, gy = self.park_in_goal_abs if self.park_in_goal_abs is not None else (0.0, 0.0)
        self.get_logger().info(
            f"Start path-based park IN after arming: side={self.parking_side}, "
            f"goal=({gx:.4f}, {gy:.4f}), points={len(self._active_maneuver_path)}"
        )

    def _build_path_based_park_in(self) -> Optional[Tuple[List[Tuple[float, float]], List[float]]]:
        template_path = self._build_left_template_park_in_path()
        if template_path is not None:
            return template_path
        template_path = self._build_right_target_slot_template_park_in_path()
        if template_path is not None:
            return template_path
        return self._build_shifted_park_in_path()

    def _shift_segment_index(self) -> Optional[int]:
        n = min(
            len(self.park_shift_source_start_rows),
            len(self.park_shift_source_end_rows),
        )
        if n <= 0:
            return None
        return min(max(self.current_idx, 0), n - 1)

    def _normal_side_for_parking(self) -> str:
        return "left" if self.parking_side == "left" else "right"

    @staticmethod
    def _target_slot_to_row_idx(target_slot_id: int) -> int:
        return (target_slot_id - 1) // 2

    @staticmethod
    def _path_normal_at_index(points: List[Tuple[float, float]], idx: int, side: str) -> Tuple[float, float]:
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

    def _park_in_shift_y_offset_final(self, slot_idx: int) -> float:
        if (
            self.parking_side == "right"
            and 0 <= slot_idx < len(self.park_in_right_shift_y_offset_finals)
        ):
            return float(self.park_in_right_shift_y_offset_finals[slot_idx])
        return float(self.park_shift_y_offset_final)

    def _build_shifted_park_in_core(
        self, slot_idx: int, side: str
    ) -> Optional[Tuple[List[Tuple[float, float]], List[float], int, int, int, float]]:
        if slot_idx is None:
            return None
        if not (0 <= slot_idx < len(self.park_shift_source_start_rows)):
            self.get_logger().warn(f"No shifted park-in start row for slot_idx={slot_idx}.")
            return None
        if slot_idx >= len(self.park_in_shift_ramp_done_rows):
            self.get_logger().warn(f"No park-in ramp_done row for slot_idx={slot_idx}.")
            return None
        if slot_idx >= len(self.park_shift_source_end_rows):
            self.get_logger().warn(f"No shifted park-in end row for slot_idx={slot_idx}.")
            return None

        start_row = self.park_shift_source_start_rows[slot_idx]
        ramp_done_row = self.park_in_shift_ramp_done_rows[slot_idx]
        end_row = self.park_shift_source_end_rows[slot_idx]
        if not (start_row <= ramp_done_row <= end_row):
            self.get_logger().warn(
                f"Invalid shifted park-in rows for slot_idx={slot_idx}: "
                f"start={start_row}, ramp_done={ramp_done_row}, end={end_row}"
            )
            return None
        if start_row < 2 or end_row - 2 >= len(self.parking_path_points):
            self.get_logger().warn(
                f"Shifted park-in rows out of range: start={start_row}, end={end_row}, "
                f"path_points={len(self.parking_path_points)}"
            )
            return None

        final_offset = self._park_in_shift_y_offset_final(slot_idx)
        ramp_len = max(1, end_row - ramp_done_row)
        points: List[Tuple[float, float]] = []
        for row in range(end_row, start_row - 1, -1):
            source_idx = row - 2
            x, y = self.parking_path_points[source_idx]
            if row >= ramp_done_row:
                t = float(end_row - row) / float(ramp_len)
                offset = self.park_shift_y_offset_start + (
                    final_offset - self.park_shift_y_offset_start
                ) * self._smoothstep(t)
            else:
                offset = final_offset
            nx, ny = self._path_normal_at_index(self.parking_path_points, source_idx, side)
            points.append((x + nx * offset, y + ny * offset))

        yaws = self._recompute_yaws_from_points(points, reverse=True)
        return points, yaws, start_row, ramp_done_row, end_row, final_offset

    def _build_left_template_park_in_path(self) -> Optional[Tuple[List[Tuple[float, float]], List[float]]]:
        if self.parking_side != "left":
            return None
        slot_idx = self._shift_segment_index()
        if slot_idx is None:
            return None
        slot_number = slot_idx + 1
        if slot_number not in self.park_in_left_template_apply_slots:
            return None

        template_slot_idx = int(self.park_in_left_template_source_slot) - 1
        if template_slot_idx == slot_idx:
            return None
        if not (0 <= template_slot_idx < len(self.forward_targets_xy)):
            self.get_logger().warn(
                f"Invalid park_in_left_template_source_slot={self.park_in_left_template_source_slot}"
            )
            return None
        if not (0 <= slot_idx < len(self.forward_targets_xy)):
            self.get_logger().warn(
                f"No forward target for template park-in slot={slot_number}"
            )
            return None

        built = self._build_shifted_park_in_core(template_slot_idx, "left")
        if built is None:
            return None
        template_points, template_yaws, start_row, ramp_done_row, end_row, final_offset = built
        if not template_points:
            return None

        src_fx, src_fy = self.forward_targets_xy[template_slot_idx]
        dst_fx, dst_fy = self.forward_targets_xy[slot_idx]
        dx = float(dst_fx) - float(src_fx)
        dy = float(dst_fy) - float(src_fy)
        points = [(x + dx, y + dy) for x, y in template_points]
        yaws = list(template_yaws)

        pose = self.pose_for_checks()
        if pose is not None:
            points, yaws = self._prepend_pose_bridge(
                pose, points, yaws, reverse=True, samples=self.park_in_bridge_samples
            )

        if 0 <= slot_idx < len(self.park_shift_source_start_rows):
            self.current_shifted_park_start_row = self.park_shift_source_start_rows[slot_idx]
        else:
            self.current_shifted_park_start_row = start_row

        self.get_logger().info(
            f"Template left park-in path: source_slot={template_slot_idx + 1} -> "
            f"slot={slot_number}, template_rows={end_row}->{start_row}, "
            f"ramp_done={ramp_done_row}, offset={self.park_shift_y_offset_start:.3f}->{final_offset:.3f}, "
            f"forward_shift=({dx:.4f}, {dy:.4f}), points={len(points)}, "
            f"goal=({points[-1][0]:.4f}, {points[-1][1]:.4f})"
        )
        return points, yaws

    def _build_right_target_slot_template_park_in_path(
        self,
    ) -> Optional[Tuple[List[Tuple[float, float]], List[float]]]:
        if self.parking_side != "right":
            return None
        if self.target_slot_id is None:
            return None
        if self.target_slot_id not in self.park_in_right_template_apply_target_slots:
            return None

        source_target_slot = int(self.park_in_right_template_source_target_slot)
        max_target_slot = len(self.forward_targets_xy) * 2
        if not (1 <= source_target_slot <= max_target_slot):
            self.get_logger().warn(
                f"Invalid park_in_right_template_source_target_slot={source_target_slot}"
            )
            return None
        if not (1 <= self.target_slot_id <= max_target_slot):
            self.get_logger().warn(
                f"No forward target for right template target_slot={self.target_slot_id}"
            )
            return None

        source_row_idx = self._target_slot_to_row_idx(source_target_slot)
        source_side = "right"
        dst_row_idx = self._target_slot_to_row_idx(self.target_slot_id)
        if not (0 <= source_row_idx < len(self.forward_targets_xy)):
            self.get_logger().warn(
                f"No source forward target for right template target_slot={source_target_slot}"
            )
            return None
        if not (0 <= dst_row_idx < len(self.forward_targets_xy)):
            self.get_logger().warn(
                f"No destination forward target for right template target_slot={self.target_slot_id}"
            )
            return None

        built = self._build_shifted_park_in_core(source_row_idx, source_side)
        if built is None:
            return None
        template_points, template_yaws, start_row, ramp_done_row, end_row, final_offset = built
        if not template_points:
            return None

        src_fx, src_fy = self.forward_targets_xy[source_row_idx]
        dst_fx, dst_fy = self.forward_targets_xy[dst_row_idx]
        dx = float(dst_fx) - float(src_fx)
        dy = float(dst_fy) - float(src_fy)
        points = [(x + dx, y + dy) for x, y in template_points]
        yaws = list(template_yaws)

        pose = self.pose_for_checks()
        if pose is not None:
            points, yaws = self._prepend_pose_bridge(
                pose, points, yaws, reverse=True, samples=self.park_in_bridge_samples
            )

        if 0 <= dst_row_idx < len(self.park_shift_source_start_rows):
            self.current_shifted_park_start_row = self.park_shift_source_start_rows[dst_row_idx]
        else:
            self.current_shifted_park_start_row = start_row

        self.get_logger().info(
            f"Template right target-slot park-in path: source_target_slot={source_target_slot} "
            f"mirrored_to={source_side} -> target_slot={self.target_slot_id}, "
            f"template_rows={end_row}->{start_row}, ramp_done={ramp_done_row}, "
            f"offset={self.park_shift_y_offset_start:.3f}->{final_offset:.3f}, "
            f"forward_shift=({dx:.4f}, {dy:.4f}), points={len(points)}, "
            f"goal=({points[-1][0]:.4f}, {points[-1][1]:.4f})"
        )
        return points, yaws

    def _build_shifted_park_in_path(self) -> Optional[Tuple[List[Tuple[float, float]], List[float]]]:
        slot_idx = self._shift_segment_index()
        if slot_idx is None:
            self.get_logger().warn("No shifted park-in rows configured.")
            return None
        side = self._normal_side_for_parking()
        built = self._build_shifted_park_in_core(slot_idx, side)
        if built is None:
            return None
        points, yaws, start_row, ramp_done_row, end_row, final_offset = built
        pose = self.pose_for_checks()
        if pose is not None:
            points, yaws = self._prepend_pose_bridge(
                pose, points, yaws, reverse=True, samples=self.park_in_bridge_samples
            )
        self.current_shifted_park_start_row = start_row
        self.get_logger().info(
            f"Shifted park-in path: slot={slot_idx + 1}, side={side}, rows={end_row}->{start_row}, "
            f"offset={self.park_shift_y_offset_start:.3f}->{final_offset:.3f}, "
            f"points={len(points)}, goal=({points[-1][0]:.4f}, {points[-1][1]:.4f})"
        )
        return points, yaws

    def _build_shifted_park_out_path(self) -> Optional[Tuple[List[Tuple[float, float]], List[float]]]:
        slot_idx = self._shift_segment_index()
        if slot_idx is None:
            self.get_logger().warn("No shifted park-out rows configured.")
            return None
        start_row = self.park_shift_source_start_rows[slot_idx]
        if self.current_shifted_park_start_row > 0:
            start_row = self.current_shifted_park_start_row
        ramp_start_row = start_row
        ramp_done_row = (
            self.park_out_shift_ramp_done_rows[slot_idx]
            if slot_idx < len(self.park_out_shift_ramp_done_rows)
            else self.park_shift_source_end_rows[slot_idx]
        )
        end_row = self.park_shift_source_end_rows[slot_idx]
        if not (start_row <= ramp_start_row <= ramp_done_row <= end_row):
            self.get_logger().warn(
                f"Invalid shifted park-out rows for slot_idx={slot_idx}: "
                f"start={start_row}, ramp_start={ramp_start_row}, "
                f"ramp_done={ramp_done_row}, end={end_row}"
            )
            return None
        if start_row < 2 or end_row - 2 >= len(self.parking_path_points):
            self.get_logger().warn(
                f"Shifted park-out rows out of range: start={start_row}, end={end_row}, "
                f"path_points={len(self.parking_path_points)}"
            )
            return None

        side = self._normal_side_for_parking()
        ramp_len = max(1, ramp_done_row - ramp_start_row)
        points: List[Tuple[float, float]] = []
        for row in range(start_row, end_row + 1):
            source_idx = row - 2
            x, y = self.parking_path_points[source_idx]
            if row <= ramp_start_row:
                offset = self.park_shift_y_offset_final
            elif row < ramp_done_row:
                t = float(row - ramp_start_row) / float(ramp_len)
                offset = self.park_shift_y_offset_final + (
                    self.park_shift_y_offset_start - self.park_shift_y_offset_final
                ) * self._smoothstep(t)
            else:
                offset = self.park_shift_y_offset_start
            nx, ny = self._path_normal_at_index(self.parking_path_points, source_idx, side)
            points.append((x + nx * offset, y + ny * offset))

        yaws = self._recompute_yaws_from_points(points, reverse=False)
        pose = self.pose_for_checks()
        if pose is not None:
            points, yaws = self._prepend_pose_bridge(
                pose, points, yaws, reverse=False, samples=self.park_out_bridge_samples
            )
        self.get_logger().info(
            f"Shifted park-out path: slot={slot_idx + 1}, side={side}, "
            f"rows={start_row}->{end_row}, ramp={ramp_start_row}->{ramp_done_row}, "
            f"offset={self.park_shift_y_offset_final:.3f}->{self.park_shift_y_offset_start:.3f}, "
            f"points={len(points)}, goal=({points[-1][0]:.4f}, {points[-1][1]:.4f})"
        )
        return points, yaws

    def _build_path_msg(self, points: List[Tuple[float, float]], yaws=None) -> NavPath:
        path_msg = NavPath()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"
        use_yaws = bool(yaws) and len(yaws) == len(points)
        for idx, (x, y) in enumerate(points):
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            if use_yaws:
                yaw = float(yaws[idx])
                ps.pose.orientation.z = math.sin(0.5 * yaw)
                ps.pose.orientation.w = math.cos(0.5 * yaw)
            else:
                ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        return path_msg

    def _publish_maneuver_path(self, path_msg: NavPath):
        self.global_path_pub.publish(path_msg)
        self.control_path_pub.publish(path_msg)

    def _publish_longitudinal(self, target_speed: float):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = float(target_speed)
        self.longitudinal_cmd_pub.publish(msg)

    @staticmethod
    def _smoothstep(t: float) -> float:
        t = max(0.0, min(1.0, t))
        return t * t * (3.0 - 2.0 * t)

    def _recompute_yaws_from_points(
        self, points: List[Tuple[float, float]], reverse: bool = False
    ) -> List[float]:
        if len(points) < 2:
            return [0.0 for _ in points]
        yaws: List[float] = []
        n = len(points)
        for i in range(n):
            if i == 0:
                a, b = 0, 1
            elif i == n - 1:
                a, b = n - 2, n - 1
            else:
                a, b = i - 1, i + 1
            dx = points[b][0] - points[a][0]
            dy = points[b][1] - points[a][1]
            yaw = math.atan2(dy, dx)
            if reverse:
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
        syaw = self._quat_to_yaw(pose.orientation)
        ex, ey = points[0]
        eyaw = yaws[0]
        dist = math.hypot(ex - sx, ey - sy)
        samples = max(0, int(samples))
        if dist < 0.03 or samples <= 0:
            return points, yaws

        sdir = syaw + math.pi if reverse else syaw
        edir = eyaw + math.pi if reverse else eyaw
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

    def _start_forward_drive(self) -> bool:
        # v6: current_idx 는 target_slot 에서 산출된 row_idx. 1:1 매핑.
        row_idx = self.current_idx
        if not self.forward_targets_xy or not (
            0 <= row_idx < len(self.forward_targets_xy)
        ):
            return False
        base_fx, base_fy = self.forward_targets_xy[row_idx]
        path_idx = (
            self.forward_path_indices[row_idx]
            if 0 <= row_idx < len(self.forward_path_indices)
            else -1
        )
        fx, fy = base_fx, base_fy
        applied_x_offset = 0.0
        if self.parking_side == "right" and abs(self.right_forward_x_offset) > 1e-9:
            requested_x = float(base_fx) + float(self.right_forward_x_offset)
            offset_idx = self._nearest_path_index_by_x(requested_x)
            if offset_idx >= 0:
                fx, fy = self.parking_path_points[offset_idx]
                path_idx = offset_idx
            else:
                fx = requested_x
            applied_x_offset = float(fx) - float(base_fx)

        self.current_forward_target_idx = row_idx
        self.current_forward_path_idx = path_idx
        self.current_forward_xy = (fx, fy)
        self.state = State.DRIVE_FORWARD
        self.forward_stop_start_time = None

        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()
        self.get_logger().info(
            f"Row {row_idx}: forward target "
            f"{row_idx + 1}/{len(self.forward_targets_xy)} "
            f"(path_idx={path_idx}, xy=({fx:.4f}, {fy:.4f}), "
            f"side={self.parking_side}, "
            f"base_xy=({base_fx:.4f}, {base_fy:.4f}), "
            f"x_offset={applied_x_offset:.3f})"
        )
        return True

    def _clear_forward_target(self):
        self.current_forward_target_idx = -1
        self.current_forward_path_idx = -1
        self.current_forward_xy = None

    def _enter_parking_mode_if_needed(self):
        if self.parking_mode_active:
            return
        self.mode_enter_pub.publish(Bool(data=True))
        self.parking_mode_active = True
        self.get_logger().info(
            f"Parking mode entered -> publish {self.parking_mode_enter_topic}=true"
        )

    def _set_parking_maneuver_active(self, active: bool):
        active = bool(active)
        if self.parking_maneuver_active == active:
            return
        self.parking_maneuver_active = active
        self.maneuver_active_pub.publish(Bool(data=active))

    def _on_park_in_complete(self):
        self.publish_stop_speed()
        self.path_park_in_start_time = None
        self._active_maneuver_path = None
        self._active_maneuver_yaws = None
        self._set_parking_maneuver_active(False)
        self.get_logger().info(
            f"Park IN complete (side={self.parking_side})"
        )
        if self._maybe_start_park_in_imu_yaw_align():
            return
        self._on_park_in_imu_yaw_align_complete()

    def _begin_wait_park_out(self):
        if self.skip_park_out:
            self._begin_skip_park_out_wait()
            return

        self.state = State.WAIT_PARK_OUT
        self._set_parking_maneuver_active(False)
        self.control_pause_pub.publish(Bool(data=True))
        self._brake()
        self.publish_stop_speed()
        self.park_in_goal_abs = None
        self.get_logger().info(
            f"Wait {self.park_in_to_park_out_wait_sec:.1f}s before park OUT"
        )

        def _start_out():
            self._start_park_out()

        self._schedule_once(self.park_in_to_park_out_wait_sec, _start_out)

    def _begin_skip_park_out_wait(self):
        wait_sec = max(0.0, float(self.skip_park_out_wait_sec))
        if wait_sec <= 0.0:
            self._skip_park_out_and_finish()
            return

        self.state = State.WAIT_PARK_OUT
        self._set_parking_maneuver_active(False)
        self.control_pause_pub.publish(Bool(data=True))
        self._brake()
        self.publish_stop_speed()
        self.park_in_goal_abs = None
        self.get_logger().info(
            f"skip_park_out=true -> hold {wait_sec:.1f}s before default mode"
        )
        self._schedule_once(wait_sec, self._skip_park_out_and_finish)

    def _skip_park_out_and_finish(self):
        self.path_park_out_start_time = None
        self.park_out_goal_abs = None
        self.park_out_target_yaw = None
        self._active_maneuver_path = None
        self._active_maneuver_yaws = None
        self._set_parking_maneuver_active(False)
        self.publish_stop_speed()
        self._brake()
        self.get_logger().info(
            "skip_park_out=true -> bypass park OUT and exit parking mode"
        )
        self.finish_mission(publish_stop=False)

    def _path_park_in_timed_out(self) -> bool:
        if not self.path_park_in_timeout_hardcoded_park_out:
            return False
        if self.path_park_in_timeout_sec <= 0.0 or self.path_park_in_start_time is None:
            return False
        elapsed = (self.get_clock().now() - self.path_park_in_start_time).nanoseconds / 1e9
        return elapsed >= self.path_park_in_timeout_sec

    def _path_park_out_timed_out(self) -> bool:
        if self.path_park_out_timeout_sec <= 0.0 or self.path_park_out_start_time is None:
            return False
        elapsed = (self.get_clock().now() - self.path_park_out_start_time).nanoseconds / 1e9
        return elapsed >= self.path_park_out_timeout_sec

    def _complete_park_out_after_timeout(self, dist: Optional[float]):
        elapsed = 0.0
        if self.path_park_out_start_time is not None:
            elapsed = (self.get_clock().now() - self.path_park_out_start_time).nanoseconds / 1e9
        dist_text = "unknown" if dist is None else f"{dist:.3f}"
        self.get_logger().warn(
            f"Path-based park OUT timeout after {elapsed:.1f}s "
            f"(goal_dist={dist_text}, side={self.parking_side}) -> force exit parking mode"
        )
        self._complete_park_out()

    def _fallback_to_hardcoded_park_out_after_park_in_timeout(self, dist: Optional[float]):
        elapsed = 0.0
        if self.path_park_in_start_time is not None:
            elapsed = (self.get_clock().now() - self.path_park_in_start_time).nanoseconds / 1e9
        self.path_park_in_start_time = None
        self.publish_stop_speed()
        self._active_maneuver_path = None
        self._active_maneuver_yaws = None
        self.park_in_goal_abs = None
        self._set_parking_maneuver_active(False)
        self.state = State.WAIT_PARK_OUT
        self.control_pause_pub.publish(Bool(data=True))
        self._brake()
        dist_text = "unknown" if dist is None else f"{dist:.3f}"
        if self.skip_park_out:
            self.get_logger().warn(
                f"Path-based park IN timeout after {elapsed:.1f}s "
                f"(goal_dist={dist_text}, side={self.parking_side}) -> skip park OUT"
            )
            self._skip_park_out_and_finish()
            return

        self.get_logger().warn(
            f"Path-based park IN timeout after {elapsed:.1f}s "
            f"(goal_dist={dist_text}, side={self.parking_side}) -> fallback hardcoded park OUT"
        )

        # Attempt yaw realignment using global_pose before hardcoded park-out.
        # On success, _on_park_in_imu_yaw_align_complete -> _begin_wait_park_out -> _start_hardcoded_park_out.
        if not self._maybe_start_park_in_imu_yaw_align():
            self.get_logger().info(
                f"Wait {self.park_in_to_park_out_wait_sec:.1f}s before fallback hardcoded park OUT"
            )
            self._schedule_once(self.park_in_to_park_out_wait_sec, self._start_hardcoded_park_out)

    def _maybe_start_park_in_imu_yaw_align(self) -> bool:
        if not self.use_park_in_imu_yaw_align:
            return False
        target_yaw = self.park_in_entry_yaw
        pose = self.current_map_pose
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
        self._set_parking_maneuver_active(False)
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
            log_prefix="Park-in IMU yaw align",
        )
        return True

    def _on_park_in_imu_yaw_align_complete(self):
        self.get_logger().info("Park-in alignment stage complete")
        if self.park_in_imu_yaw_align_post_steps and self.park_in_goal_abs is not None:
            goal_x, goal_y = self.park_in_goal_abs
            dist = self._distance_to_point(goal_x, goal_y, use_euclidean=True)
            if dist is not None and dist <= self.parking_goal_stop_dist:
                self.get_logger().info(
                    f"Skip post yaw-align move: parking target already reached "
                    f"(dist={dist:.3f}, stop_dist={self.parking_goal_stop_dist:.3f})"
                )
                self._begin_wait_park_out()
                return

            self.state = State.PARK_IN_POST_MOVE
            self._set_parking_maneuver_active(False)
            self.control_pause_pub.publish(Bool(data=True))
            steer_deg, speed_mps, _ = self.park_in_imu_yaw_align_post_steps[0]
            self.get_logger().info(
                f"Run post yaw-align move to parking target: "
                f"target=({goal_x:.4f}, {goal_y:.4f}), "
                f"dist={'unknown' if dist is None else f'{dist:.3f}'}, "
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
        self._begin_wait_park_out()

    def _start_park_out(self):
        if self.skip_park_out:
            self._skip_park_out_and_finish()
            return
        if not self.use_hardcoded_park_out:
            self._start_path_based_park_out()
            return
        self._start_hardcoded_park_out()

    def _start_hardcoded_park_out(self):
        park_out_steps = self._park_out_steps_for_side()
        if not park_out_steps:
            self.get_logger().warn("Hardcoded park-out requested but park-out steps are empty.")
            self.finish_mission(publish_stop=True)
            return

        self.state = State.PARK_OUT
        self.control_pause_pub.publish(Bool(data=True))
        self.publish_stop_speed()
        self.park_out_target_yaw = self.park_out_final_target_yaw

        def _after_steps():
            if not self.use_park_out_final_align:
                self.get_logger().info(
                    "Park OUT steps complete -> skip final yaw align and exit parking mode"
                )
                self._complete_park_out()
                return
            final_steer = (
                -abs(self.park_out_final_steer_deg)
                if self.parking_side == "left"
                else abs(self.park_out_final_steer_deg)
            )
            self._run_until_yaw(
                final_steer,
                self.park_out_final_speed,
                self.park_out_final_target_yaw,
                on_complete=self._complete_park_out,
                tol=self.park_out_final_yaw_tol,
                max_sec=self.park_out_final_yaw_max_sec,
            )

        self._run_sequence(park_out_steps, on_complete=_after_steps)

    def _start_path_based_park_out(self):
        if self.park_out_path_mode == "shifted_default_path":
            built_path = self._build_shifted_park_out_path()
            if built_path is None:
                self.get_logger().warn(
                    "Shifted park-out failed. Falling back to hardcoded park-out."
                )
                self._start_hardcoded_park_out()
                return
            else:
                abs_points, abs_yaws = built_path
                self.state = State.PARK_OUT
                self._set_parking_maneuver_active(True)
                self.park_out_goal_abs = abs_points[-1]
                self.park_out_target_yaw = (
                    abs_yaws[-1] if abs_yaws else self.park_out_final_target_yaw
                )
                self.path_park_out_start_time = self.get_clock().now()
                self._active_maneuver_path = abs_points
                self._active_maneuver_yaws = abs_yaws
                path_msg = self._build_path_msg(abs_points, abs_yaws)
                self._publish_maneuver_path(path_msg)
                self.control_pause_pub.publish(Bool(data=False))
                self._publish_longitudinal(float(abs(self.parking_target_speed)))
                gx, gy = self.park_out_goal_abs
                self.get_logger().info(
                    f"Start shifted path-based park OUT: goal=({gx:.4f}, {gy:.4f}), "
                    f"points={len(abs_points)}"
                )
                return

        if not self._last_park_in_path:
            self.get_logger().warn(
                "use_hardcoded_park_out=false but no cached park-in path exists. Finishing with stop."
            )
            self.finish_mission(publish_stop=True)
            return

        reversed_points = list(reversed(self._last_park_in_path))
        reversed_yaws = list(reversed(self._last_park_in_yaws)) if self._last_park_in_yaws else None
        self.state = State.PARK_OUT
        self._set_parking_maneuver_active(True)
        self.park_out_goal_abs = reversed_points[-1]
        self.park_out_target_yaw = (
            reversed_yaws[-1] if reversed_yaws else self.park_out_final_target_yaw
        )
        self.path_park_out_start_time = self.get_clock().now()
        self._active_maneuver_path = reversed_points
        self._active_maneuver_yaws = reversed_yaws

        path_msg = self._build_path_msg(reversed_points, reversed_yaws)
        self._publish_maneuver_path(path_msg)
        self.control_pause_pub.publish(Bool(data=False))
        self._publish_longitudinal(float(abs(self.parking_target_speed)))
        gx, gy = self.park_out_goal_abs
        self.get_logger().info(
            f"Start path-based park OUT: goal=({gx:.4f}, {gy:.4f}), points={len(reversed_points)}"
        )

    def _on_park_out_path_goal_reached(self):
        self.path_park_out_start_time = None
        self.park_out_goal_abs = None
        if self._maybe_start_park_out_final_yaw_align():
            return
        self._complete_park_out()

    def _maybe_start_park_out_final_yaw_align(self) -> bool:
        if not self.use_park_out_final_align:
            return False
        pose = self.pose_for_checks()
        target_yaw = self.park_out_target_yaw
        if pose is None or target_yaw is None:
            self.get_logger().warn(
                "Park-out final yaw align requested but pose/target yaw is unavailable."
            )
            return False

        target_yaw = self._normalize_angle(target_yaw)
        current_yaw = self._quat_to_yaw(pose.orientation)
        yaw_err = self._normalize_angle(target_yaw - current_yaw)
        yaw_tol = abs(self.park_out_final_yaw_tol)
        if abs(yaw_err) <= yaw_tol:
            self.get_logger().info(
                f"Park-out final yaw align skipped: yaw_err={yaw_err:.3f} "
                f"tol={yaw_tol:.3f}"
            )
            return False

        self.state = State.PARK_OUT_ALIGN
        self._set_parking_maneuver_active(False)
        self.control_pause_pub.publish(Bool(data=True))
        self.publish_stop_speed()
        self.get_logger().info(
            f"Park-out final yaw align started: yaw_err={yaw_err:.3f}, "
            f"target_yaw={target_yaw:.3f}, current_yaw={current_yaw:.3f}, "
            f"tol={yaw_tol:.3f}"
        )
        self._run_until_yaw_signed(
            target_yaw,
            self._complete_park_out,
            tol=self.park_out_final_yaw_tol,
            max_sec=self.park_out_final_yaw_max_sec,
            steer_limit_deg=self.park_out_final_steer_deg,
            speed_mps=self.park_out_final_speed,
            reverse_steer_sign=self.park_out_final_reverse_steer_sign,
            log_prefix="Park-out final yaw align",
        )
        return True

    def _complete_park_out(self):
        self.path_park_out_start_time = None
        self.park_out_target_yaw = None
        self._set_parking_maneuver_active(False)
        self.get_logger().info(f"Park OUT complete (side={self.parking_side}) -> exit parking mode")
        self.finish_mission(publish_stop=False)

    def _park_in_steps_for_side(self) -> List[Tuple[float, float, float]]:
        if self.parking_side == "left":
            return self.park_in_left_steps or self.park_in_steps
        return self.park_in_right_steps or self.park_in_steps

    def _park_out_steps_for_side(self) -> List[Tuple[float, float, float]]:
        if self.parking_side == "left":
            return self.park_out_left_steps or self.park_out_steps
        return self.park_out_right_steps or self.park_out_steps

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

        def _cb():
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            if elapsed >= duration:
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
            x_reached = False
            pose = self.pose_for_checks()
            cur_x = None
            if pose is not None:
                cur_x = float(pose.position.x)
                x_tol = max(0.01, reach_dist)
                if speed_mps < 0.0:
                    x_reached = cur_x <= float(target_x) + x_tol
                elif speed_mps > 0.0:
                    x_reached = cur_x >= float(target_x) - x_tol
            if reached or x_reached or elapsed >= max_duration:
                self._cancel_hardcoded_timer()
                self._brake()
                if reached:
                    self.get_logger().info(
                        f"Post yaw-align parking target reached: dist={dist:.3f}"
                    )
                elif x_reached:
                    self.get_logger().info(
                        "Post yaw-align parking target x reached -> stop "
                        f"(x={'unknown' if cur_x is None else f'{cur_x:.4f}'}, "
                        f"target_x={target_x:.4f}, "
                        f"dist={'unknown' if dist is None else f'{dist:.3f}'})"
                    )
                else:
                    self.get_logger().warn(
                        f"Post yaw-align target drive timed out after {elapsed:.1f}s "
                        f"(target=({target_x:.4f}, {target_y:.4f}), "
                        f"x={'unknown' if cur_x is None else f'{cur_x:.4f}'}, "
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

    def _run_until_yaw_signed(
        self,
        target_yaw: float,
        on_complete: Optional[Callable[[], None]] = None,
        tol: float = 0.05,
        max_sec: float = 3.0,
        steer_limit_deg: float = 25.0,
        speed_mps: float = 15.0,
        reverse_steer_sign: float = -1.0,
        log_prefix: str = "Yaw align",
    ):
        self._cancel_hardcoded_timer()
        start = self.get_clock().now()
        yaw_tol = abs(tol)
        max_duration = max(0.1, max_sec)
        steer_abs = abs(steer_limit_deg)
        direction_sign = -1.0 if reverse_steer_sign < 0.0 else 1.0

        def _cb():
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            pose = self.current_map_pose
            if pose is None:
                self._cancel_hardcoded_timer()
                self._brake()
                self.get_logger().warn(f"{log_prefix} stopped: global_pose unavailable")
                if on_complete:
                    on_complete()
                return

            yaw = self._quat_to_yaw(pose.orientation)
            yaw_err = self._normalize_angle(target_yaw - yaw)
            reached = abs(yaw_err) <= yaw_tol or abs(yaw_err) < 1e-6

            if reached or elapsed >= max_duration:
                self._cancel_hardcoded_timer()
                self._brake()
                if reached:
                    self.get_logger().info(
                        f"{log_prefix} reached: yaw_err={yaw_err:.3f}, "
                        f"elapsed={elapsed:.1f}s"
                    )
                else:
                    self.get_logger().warn(
                        f"{log_prefix} timed out after {elapsed:.1f}s "
                        f"(yaw_err={yaw_err:.3f}, target_yaw={target_yaw:.3f}, "
                        f"current_yaw={yaw:.3f})"
                    )
                if on_complete:
                    on_complete()
                return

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

    def _fresh_odom_speed_abs(self) -> Optional[float]:
        if self.current_odom_speed_abs is None or self.current_odom_speed_stamp is None:
            return None
        age = (self.get_clock().now() - self.current_odom_speed_stamp).nanoseconds / 1e9
        if age < 0.0 or age > max(0.0, self.forward_stop_odom_timeout_sec):
            return None
        return float(self.current_odom_speed_abs)

    def _forward_target_overshot_by_x(self, target_x: float) -> bool:
        # parking path 는 +x 방향. ego_x >= target_x 면 overshoot.
        pose = self.pose_for_checks()
        if pose is None:
            return False
        return float(pose.position.x) >= float(target_x)

    def pose_for_checks(self) -> Optional[Pose]:
        if self.current_map_pose is not None:
            return self.current_map_pose
        return self.current_odom_pose

    def yaw_pose_for_checks(self) -> Optional[Pose]:
        if self.current_odom_pose is not None:
            return self.current_odom_pose
        return self.current_map_pose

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

    @staticmethod
    def _path_yaw_at_index(points: List[Tuple[float, float]], idx: int) -> float:
        if len(points) < 2:
            return 0.0
        n = len(points)
        i = max(0, min(int(idx), n - 1))
        if i == 0:
            a, b = 0, 1
        elif i == n - 1:
            a, b = n - 2, n - 1
        else:
            a, b = i - 1, i + 1
        dx = points[b][0] - points[a][0]
        dy = points[b][1] - points[a][1]
        return math.atan2(dy, dx)

    @staticmethod
    def _advance_path_index_by_distance(
        points: List[Tuple[float, float]], start_idx: int, distance: float
    ) -> int:
        if not points:
            return -1
        idx = max(0, min(int(start_idx), len(points) - 1))
        remaining = max(0.0, float(distance))
        while idx + 1 < len(points) and remaining > 0.0:
            x0, y0 = points[idx]
            x1, y1 = points[idx + 1]
            remaining -= math.hypot(x1 - x0, y1 - y0)
            idx += 1
        return idx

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

    def _maneuver_goal_passed(self, expected_state: State) -> bool:
        path = self._active_maneuver_path
        pose = self.pose_for_checks()
        if self.state != expected_state or pose is None or not path or len(path) < 2:
            return False
        prev_x, prev_y = path[-2]
        goal_x, goal_y = path[-1]
        seg_x = goal_x - prev_x
        seg_y = goal_y - prev_y
        seg_len = math.hypot(seg_x, seg_y)
        if seg_len <= 1e-6:
            return False
        rel_x = float(pose.position.x) - goal_x
        rel_y = float(pose.position.y) - goal_y
        along = (rel_x * seg_x + rel_y * seg_y) / seg_len
        lateral = abs(rel_x * seg_y - rel_y * seg_x) / seg_len
        lateral_tol = max(0.12, 2.0 * max(0.0, self.parking_goal_stop_dist))
        return along >= 0.0 and lateral <= lateral_tol

    def publish_cruise_speed(self):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = int(self.drive_cruise_reason)
        msg.highway_mode = False
        msg.target_speed = float(self.drive_cruise_speed)
        self.longitudinal_cmd_pub.publish(msg)

    def publish_stop_speed(self):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_STOP
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = 0.0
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
    node = BfmcParkingOrchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()
