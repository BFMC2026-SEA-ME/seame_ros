#!/usr/bin/env python3

import csv
import json
import math
from enum import Enum
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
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
    PARK_OUT = 7
    DONE = 8


class BfmcParkingOrchestrator(Node):
    def __init__(self):
        super().__init__("bfmc_parking_orchestrator")

        self._load_params()
        self.parking_path_points, self.parking_path_node_ids = self._load_parking_path_points(
            self.parking_path_file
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
        self.stop_start_time = None
        self.forward_stop_start_time = None
        self.sign_stop_start_time = None
        self.detection_result: Optional[str] = None
        self.parking_side = "right"
        self.mission_started = False
        self.mission_done = False
        self.parking_mode_active = False

        self._hardcoded_timer = None
        self._once_timer = None

        self.create_subscription(Bool, self.sign_topic, self.on_sign, 10)
        self.create_subscription(PoseStamped, self.map_pose_topic, self.on_map_pose, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
        self.create_subscription(String, self.detection_topic, self.on_detection, 10)

        self.longitudinal_cmd_pub = self.create_publisher(
            LongitudinalCommand, self.longitudinal_cmd_topic, 10
        )
        self.control_pause_pub = self.create_publisher(Bool, self.control_pause_topic, 10)
        self.mode_enter_pub = self.create_publisher(Bool, self.parking_mode_enter_topic, 10)
        self.mode_exit_pub = self.create_publisher(Bool, self.parking_mode_exit_topic, 10)
        self.succeeded_pub = self.create_publisher(Bool, self.succeeded_topic, 10)
        self.auto_cmd_pub = self.create_publisher(String, self.command_topic, 10)

        self.timer = self.create_timer(0.1, self.on_timer)
        self.speed_timer = self.create_timer(
            1.0 / max(1.0, self.parking_speed_publish_hz), self.on_speed_timer
        )

        self.get_logger().info(
            f"bfmc_parking_orchestrator ready: checkpoints={len(self.checkpoints_xy)} "
            f"stop={self.checkpoint_stop_sec:.1f}s speed={self.checkpoint_target_speed:.1f} "
            f"reach={self.checkpoint_reach_dist:.2f} metric={self.distance_mode} "
            f"path_points={len(self.parking_path_points)} forward_targets={len(self.forward_targets_xy)} "
            f"detection={self.detection_topic}"
        )
        if self.autostart:
            self.start_mission()

    def _load_params(self):
        defaults = {
            "config_file": "",
            "parking_path_file": "",
            # Do not use [] as default. In ROS 2 Humble + rclpy, empty list can be
            # inferred as BYTE_ARRAY and conflict with INTEGER_ARRAY YAML overrides.
            "checkpoint_indices": [-1],
            "forward_indices": [-1],
            # Optional: select checkpoints/forward targets by graph node id
            # contained in parking_path_file CSV "node_id" column.
            # Do not use [] as default due to ROS 2 array type inference.
            "checkpoint_node_ids": [""],
            "forward_node_ids": [""],
            # Optional: select checkpoints/forward targets by x-coordinates.
            # Each value is matched to nearest parking_path_file point by x,
            # in non-decreasing path order.
            # Do not use [] as default due to ROS 2 array type inference.
            "checkpoint_x_values": [-1.0],
            "forward_x_values": [-1.0],
            "sign_topic": "/parking/sign",
            "map_pose_topic": "/global_pose",
            "odom_topic": "/odometry/filtered",
            "detection_topic": "/vehicle_detection",
            "longitudinal_cmd_topic": "/longitudinal_cmd",
            "control_pause_topic": "/parking/control_pause",
            "parking_mode_enter_topic": "/parking/mode_enter",
            "parking_mode_exit_topic": "/parking/mode_exit",
            "succeeded_topic": "/parking/succeeded",
            "command_topic": "/parking/legacy_command",
            "parking_target_speed": 12.0,
            # Cruise speed for checkpoint/forward driving.
            # If <= 0.0, parking_target_speed is used.
            "checkpoint_target_speed": -1.0,
            # LongitudinalCommand reason for checkpoint/forward cruise.
            # Use "none" to avoid parking-specific speed floor/slowdown chain in global_control.
            # Allowed: none | parking
            "checkpoint_cruise_reason": "none",
            "parking_speed_publish_hz": 10.0,
            # When sign is detected, force immediate stop for this duration before
            # entering parking mode/logic. 0.0 disables this pre-stop behavior.
            "sign_stop_sec": 2.0,
            "checkpoint_reach_dist": 0.10,
            "checkpoint_stop_sec": 3.0,
            # Stop duration after reaching forward target before hardcoded parking starts.
            "forward_stop_sec": 0.5,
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

        self.checkpoint_indices_raw = self._parse_nonnegative_int_list(
            list(self.get_parameter("checkpoint_indices").value)
        )
        self.forward_indices_raw = self._parse_nonnegative_int_list(
            list(self.get_parameter("forward_indices").value)
        )
        self.checkpoint_node_ids_raw = self._parse_nonnegative_int_list(
            list(self.get_parameter("checkpoint_node_ids").value)
        )
        self.forward_node_ids_raw = self._parse_nonnegative_int_list(
            list(self.get_parameter("forward_node_ids").value)
        )
        self.checkpoint_x_values_raw = self._parse_nonnegative_float_list(
            list(self.get_parameter("checkpoint_x_values").value)
        )
        self.forward_x_values_raw = self._parse_nonnegative_float_list(
            list(self.get_parameter("forward_x_values").value)
        )

        self.sign_topic = str(self.get_parameter("sign_topic").value)
        self.map_pose_topic = str(self.get_parameter("map_pose_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.detection_topic = str(self.get_parameter("detection_topic").value)
        self.longitudinal_cmd_topic = str(self.get_parameter("longitudinal_cmd_topic").value)
        self.control_pause_topic = str(self.get_parameter("control_pause_topic").value)
        self.parking_mode_enter_topic = str(self.get_parameter("parking_mode_enter_topic").value)
        self.parking_mode_exit_topic = str(self.get_parameter("parking_mode_exit_topic").value)
        self.succeeded_topic = str(self.get_parameter("succeeded_topic").value)
        self.command_topic = str(self.get_parameter("command_topic").value)

        self.parking_target_speed = float(self.get_parameter("parking_target_speed").value)
        self.checkpoint_target_speed = float(self.get_parameter("checkpoint_target_speed").value)
        if self.checkpoint_target_speed <= 0.0:
            self.checkpoint_target_speed = self.parking_target_speed
        checkpoint_reason_raw = (
            str(self.get_parameter("checkpoint_cruise_reason").value).strip().lower()
        )
        if checkpoint_reason_raw in ("parking", "park"):
            self.checkpoint_cruise_reason = LongitudinalCommand.REASON_PARKING
        elif checkpoint_reason_raw in ("none", "normal", "default", ""):
            self.checkpoint_cruise_reason = LongitudinalCommand.REASON_NONE
        else:
            self.checkpoint_cruise_reason = LongitudinalCommand.REASON_NONE
            self.get_logger().warn(
                f"Unknown checkpoint_cruise_reason='{checkpoint_reason_raw}'. Fallback to 'none'."
            )
        self.parking_speed_publish_hz = float(self.get_parameter("parking_speed_publish_hz").value)
        self.sign_stop_sec = float(self.get_parameter("sign_stop_sec").value)
        self.checkpoint_reach_dist = float(self.get_parameter("checkpoint_reach_dist").value)
        self.checkpoint_stop_sec = float(self.get_parameter("checkpoint_stop_sec").value)
        self.forward_stop_sec = float(self.get_parameter("forward_stop_sec").value)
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

        self.checkpoints_raw = [float(v) for v in list(self.get_parameter("checkpoints").value)]

        if self.distance_mode not in ("x_only", "euclidean"):
            self.get_logger().warn(
                f"Unknown distance_mode='{self.distance_mode}'. Fallback to 'x_only'."
            )
            self.distance_mode = "x_only"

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

    def _build_checkpoints(self) -> Tuple[List[Tuple[float, float]], List[int]]:
        if self.parking_path_points:
            cp_idx = self._resolve_path_indices(self.checkpoint_indices_raw, "checkpoint_indices")
            if not cp_idx:
                cp_idx = self._indices_from_node_ids(
                    self.checkpoint_node_ids_raw, "checkpoint_node_ids"
                )
            if not cp_idx:
                cp_idx = self._indices_from_x_values(
                    self.checkpoint_x_values_raw, "checkpoint_x_values"
                )

            if cp_idx:
                cp_xy: List[Tuple[float, float]] = [self.parking_path_points[i] for i in cp_idx]
                return cp_xy, cp_idx

            if (
                self.checkpoint_indices_raw
                or self.checkpoint_node_ids_raw
                or self.checkpoint_x_values_raw
            ):
                self.get_logger().warn(
                    "No valid checkpoint_indices/checkpoint_node_ids/checkpoint_x_values found. "
                    "Fallback to 'checkpoints' coordinates."
                )
        cp_xy = self._parse_checkpoints(self.checkpoints_raw)
        cp_idx = [-1 for _ in cp_xy]
        return cp_xy, cp_idx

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

    def on_detection(self, msg: String):
        self.detection_result = str(msg.data)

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
        if not self.checkpoints_xy:
            self.get_logger().error("No valid checkpoints. Mission cannot start.")
            return

        self._start_drive_mission()

    def _start_drive_mission(self):
        self.mission_started = True
        self.mission_done = False
        self.state = State.DRIVE
        self.current_idx = self.select_start_checkpoint_index()
        self._clear_forward_target()
        self.stop_start_time = None
        self.forward_stop_start_time = None
        self.sign_stop_start_time = None
        self.detection_result = None
        self.parking_side = "right"

        if self.current_idx >= len(self.checkpoints_xy):
            self.get_logger().info("All checkpoints are already behind current position. Mission done.")
            self.finish_mission(publish_stop=True)
            return

        self._enter_parking_mode_if_needed()
        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()

        tx, ty = self.checkpoints_xy[self.current_idx]
        self.get_logger().info(
            f"Mission started. target checkpoint {self.current_idx + 1}/{len(self.checkpoints_xy)} "
            f"= ({tx:.4f}, {ty:.4f})"
        )

    def finish_mission(self, publish_stop: bool = True):
        self._cancel_timers()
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
        self.parking_side = "right"
        self.get_logger().info("Mission complete.")

    def on_speed_timer(self):
        if not self.mission_started:
            return
        if self.state in (State.DRIVE, State.DRIVE_FORWARD):
            self.publish_cruise_speed()
            return
        if self.state in (State.WAIT_SIGN_STOP, State.WAIT_STOP, State.WAIT_FORWARD_STOP):
            self.publish_stop_speed()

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

        if self.state == State.DRIVE:
            if self.current_idx >= len(self.checkpoints_xy):
                self.finish_mission(publish_stop=True)
                return

            dist = self.distance_to_checkpoint(self.current_idx)
            if dist is None:
                return
            tx, ty = self.checkpoints_xy[self.current_idx]

            if dist <= self.checkpoint_reach_dist:
                self.get_logger().info(
                    f"Checkpoint {self.current_idx + 1}/{len(self.checkpoints_xy)} reached "
                    f"(target=({tx:.4f}, {ty:.4f}), dist={dist:.3f}) -> stop {self.checkpoint_stop_sec:.1f}s"
                )
                self.detection_result = None
                self.control_pause_pub.publish(Bool(data=False))
                self.publish_stop_speed()
                self.state = State.WAIT_STOP
                self.stop_start_time = self.get_clock().now()
            return

        if self.state == State.DRIVE_FORWARD:
            if self.current_forward_xy is None:
                self.get_logger().warn(
                    "Forward target missing while DRIVE_FORWARD. Skip this checkpoint without parking."
                )
                self._advance_to_next_checkpoint("forward_target_missing")
                return
            fx, fy = self.current_forward_xy
            dist = self._distance_to_point(fx, fy, use_euclidean=True)
            if dist is None:
                return
            if dist <= self.checkpoint_reach_dist:
                self.state = State.WAIT_FORWARD_STOP
                self.forward_stop_start_time = self.get_clock().now()
                self.control_pause_pub.publish(Bool(data=False))
                self.publish_stop_speed()
                self.get_logger().info(
                    f"Forward target reached idx={self.current_forward_target_idx + 1}/"
                    f"{len(self.forward_targets_xy)} "
                    f"(path_idx={self.current_forward_path_idx}, "
                    f"target=({fx:.4f}, {fy:.4f}), dist={dist:.3f}) -> stop {self.forward_stop_sec:.1f}s"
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
            self.get_logger().info("Forward stop complete -> start hardcoded parking")
            self._start_hardcoded_parking()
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

            det = self._normalized_detection(self.detection_result)
            if det == "both":
                self._advance_to_next_checkpoint("both")
                return

            if det == "right":
                self.parking_side = "left"
            elif det in ("left", "none"):
                self.parking_side = "right"
            else:
                reason = det if det is not None else "unknown"
                self.get_logger().warn(
                    f"Checkpoint {self.current_idx + 1}: unsupported detection='{reason}' -> skip"
                )
                self._advance_to_next_checkpoint(reason)
                return

            self.get_logger().info(
                f"Checkpoint {self.current_idx + 1}: detection={det} -> park side={self.parking_side} "
                "via forward target"
            )
            if not self._start_forward_drive():
                self.get_logger().warn(
                    "No valid forward target for this checkpoint. Skip this checkpoint without parking."
                )
                self._advance_to_next_checkpoint("forward_target_missing")
            return

    def _advance_to_next_checkpoint(self, reason: str):
        self.current_idx += 1
        self._clear_forward_target()
        self.stop_start_time = None
        self.detection_result = None
        self.parking_side = "right"

        if self.current_idx >= len(self.checkpoints_xy):
            self.get_logger().info(f"All checkpoints checked (last decision={reason}).")
            self.finish_mission(publish_stop=True)
            return

        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()
        self.state = State.DRIVE

        tx, ty = self.checkpoints_xy[self.current_idx]
        self.get_logger().info(
            f"Checkpoint decision={reason} -> proceed to checkpoint {self.current_idx + 1}/{len(self.checkpoints_xy)} "
            f"= ({tx:.4f}, {ty:.4f})"
        )

    def _start_hardcoded_parking(self):
        park_in_steps = self._park_in_steps_for_side()
        park_out_steps = self._park_out_steps_for_side()
        if not park_in_steps or not park_out_steps:
            self.get_logger().warn("Park steps are empty. Finishing mission without hardcoded parking.")
            self.finish_mission(publish_stop=True)
            return

        self._clear_forward_target()
        self.forward_stop_start_time = None
        self.state = State.PARK_IN
        self.control_pause_pub.publish(Bool(data=True))
        self.publish_stop_speed()
        self.get_logger().info(f"Start hardcoded parking: side={self.parking_side}")
        self._run_sequence(park_in_steps, on_complete=self._on_park_in_complete)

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
        self.get_logger().info(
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

    def _on_park_in_complete(self):
        self.get_logger().info(
            f"Park IN complete (side={self.parking_side}) -> "
            f"wait {self.park_in_to_park_out_wait_sec:.1f}s before park OUT"
        )

        def _start_out():
            self._start_park_out()

        self._schedule_once(self.park_in_to_park_out_wait_sec, _start_out)

    def _start_park_out(self):
        self.state = State.PARK_OUT
        park_out_steps = self._park_out_steps_for_side()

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

    def _complete_park_out(self):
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

    def select_start_checkpoint_index(self) -> int:
        pose = self.pose_for_checks()
        if pose is None or not self.checkpoints_xy:
            return 0

        if self.parking_path_points and any(i >= 0 for i in self.checkpoint_path_indices):
            nearest_path_idx = self._nearest_path_index(pose)
            if nearest_path_idx >= 0:
                for k, cp_idx in enumerate(self.checkpoint_path_indices):
                    if cp_idx >= 0 and cp_idx >= nearest_path_idx:
                        self.get_logger().info(
                            f"Start index selected by path order: nearest_path_idx={nearest_path_idx}, "
                            f"checkpoint_idx={k} (path_idx={cp_idx})"
                        )
                        return k
                self.get_logger().info(
                    f"Nearest path idx={nearest_path_idx} is past all checkpoint path indices."
                )
                return len(self.checkpoints_xy)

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
        self.get_logger().info(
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

    def publish_cruise_speed(self):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = int(self.checkpoint_cruise_reason)
        msg.highway_mode = False
        msg.target_speed = float(self.checkpoint_target_speed)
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
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
