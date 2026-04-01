#!/usr/bin/env python3

import csv
import math
from pathlib import Path
from enum import Enum
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from seame_msgs.msg import LongitudinalCommand
from std_msgs.msg import Bool


class State(Enum):
    IDLE = 0
    DRIVE = 1
    WAIT_STOP = 2
    DONE = 3


class SimpleParkingOrchestrator(Node):
    def __init__(self):
        super().__init__("simple_parking_orchestrator")

        self._load_params()
        self.parking_path_points = self._load_parking_path_points(self.parking_path_file)
        self.checkpoints_xy, self.checkpoint_path_indices = self._build_checkpoints()

        self.state = State.IDLE
        self.current_map_pose: Optional[Pose] = None
        self.current_odom_pose: Optional[Pose] = None
        self.current_idx = 0
        self.stop_start_time = None
        self.mission_started = False
        self.mission_done = False

        self.create_subscription(Bool, self.sign_topic, self.on_sign, 10)
        self.create_subscription(PoseStamped, self.map_pose_topic, self.on_map_pose, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)

        self.longitudinal_cmd_pub = self.create_publisher(
            LongitudinalCommand, self.longitudinal_cmd_topic, 10
        )
        self.control_pause_pub = self.create_publisher(Bool, self.control_pause_topic, 10)
        self.mode_enter_pub = self.create_publisher(Bool, self.parking_mode_enter_topic, 10)
        self.mode_exit_pub = self.create_publisher(Bool, self.parking_mode_exit_topic, 10)
        self.succeeded_pub = self.create_publisher(Bool, self.succeeded_topic, 10)

        self.timer = self.create_timer(0.1, self.on_timer)
        self.speed_timer = self.create_timer(
            1.0 / max(1.0, self.parking_speed_publish_hz), self.on_speed_timer
        )

        self.get_logger().info(
            f"simple_parking_orchestrator ready: checkpoints={len(self.checkpoints_xy)} "
            f"stop={self.checkpoint_stop_sec:.1f}s speed={self.parking_target_speed:.1f} "
            f"reach={self.checkpoint_reach_dist:.2f} metric={self.distance_mode} "
            f"path_points={len(self.parking_path_points)}"
        )
        if self.autostart:
            self.start_mission()

    def _load_params(self):
        defaults = {
            "config_file": "",
            "parking_path_file": "",
            # NOTE:
            # Do not use [] as default. In ROS 2 Humble + rclpy, empty list can be
            # inferred as BYTE_ARRAY and conflict with INTEGER_ARRAY YAML overrides.
            "checkpoint_indices": [-1],
            "sign_topic": "/parking/sign",
            "map_pose_topic": "/global_pose",
            "odom_topic": "/odometry/filtered",
            "longitudinal_cmd_topic": "/longitudinal_cmd",
            "control_pause_topic": "/parking/control_pause",
            "parking_mode_enter_topic": "/parking/mode_enter",
            "parking_mode_exit_topic": "/parking/mode_exit",
            "succeeded_topic": "/parking/succeeded",
            "parking_target_speed": 12.0,
            "parking_speed_publish_hz": 5.0,
            "checkpoint_reach_dist": 0.20,
            "checkpoint_stop_sec": 3.0,
            "distance_mode": "x_only",  # x_only | euclidean
            "autostart": False,
            "allow_restart": False,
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
        self.checkpoint_indices_raw = []
        for v in list(self.get_parameter("checkpoint_indices").value):
            try:
                iv = int(v)
            except Exception:
                continue
            if iv >= 0:
                self.checkpoint_indices_raw.append(iv)
        self.sign_topic = str(self.get_parameter("sign_topic").value)
        self.map_pose_topic = str(self.get_parameter("map_pose_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.longitudinal_cmd_topic = str(self.get_parameter("longitudinal_cmd_topic").value)
        self.control_pause_topic = str(self.get_parameter("control_pause_topic").value)
        self.parking_mode_enter_topic = str(self.get_parameter("parking_mode_enter_topic").value)
        self.parking_mode_exit_topic = str(self.get_parameter("parking_mode_exit_topic").value)
        self.succeeded_topic = str(self.get_parameter("succeeded_topic").value)
        self.parking_target_speed = float(self.get_parameter("parking_target_speed").value)
        self.parking_speed_publish_hz = float(self.get_parameter("parking_speed_publish_hz").value)
        self.checkpoint_reach_dist = float(self.get_parameter("checkpoint_reach_dist").value)
        self.checkpoint_stop_sec = float(self.get_parameter("checkpoint_stop_sec").value)
        self.distance_mode = str(self.get_parameter("distance_mode").value).strip().lower()
        self.autostart = bool(self.get_parameter("autostart").value)
        self.allow_restart = bool(self.get_parameter("allow_restart").value)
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

    def _load_parking_path_points(self, path: str) -> List[Tuple[float, float]]:
        if not path:
            return []
        p = Path(path)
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

    def on_map_pose(self, msg: PoseStamped):
        self.current_map_pose = msg.pose

    def on_odom(self, msg: Odometry):
        self.current_odom_pose = msg.pose.pose

    def on_sign(self, msg: Bool):
        if not msg.data:
            return
        if self.mission_started:
            return
        if self.mission_done and not self.allow_restart:
            return
        self.start_mission()

    def start_mission(self):
        if not self.checkpoints_xy:
            self.get_logger().error("No valid checkpoints. Mission cannot start.")
            return

        self.mission_started = True
        self.mission_done = False
        self.state = State.DRIVE
        self.current_idx = self.select_start_checkpoint_index()
        self.stop_start_time = None

        if self.current_idx >= len(self.checkpoints_xy):
            self.get_logger().info("All checkpoints are already behind current position. Mission done.")
            self.finish_mission()
            return

        self.mode_enter_pub.publish(Bool(data=True))
        self.control_pause_pub.publish(Bool(data=False))
        self.publish_cruise_speed()

        tx, ty = self.checkpoints_xy[self.current_idx]
        self.get_logger().info(
            f"Mission started. target checkpoint {self.current_idx + 1}/{len(self.checkpoints_xy)} "
            f"= ({tx:.4f}, {ty:.4f})"
        )

    def finish_mission(self):
        self.publish_stop_speed()
        self.control_pause_pub.publish(Bool(data=False))
        self.mode_exit_pub.publish(Bool(data=True))
        self.succeeded_pub.publish(Bool(data=True))

        self.mission_started = False
        self.mission_done = True
        self.state = State.DONE
        self.stop_start_time = None
        self.get_logger().info("Mission complete. All checkpoints visited.")

    def on_speed_timer(self):
        if not self.mission_started:
            return
        if self.state != State.DRIVE:
            return
        self.publish_cruise_speed()

    def on_timer(self):
        if not self.mission_started:
            return

        if self.state == State.DRIVE:
            if self.current_idx >= len(self.checkpoints_xy):
                self.finish_mission()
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
                # Keep global_control running so continuous COMMAND_STOP is honored.
                self.control_pause_pub.publish(Bool(data=False))
                self.publish_stop_speed()
                self.state = State.WAIT_STOP
                self.stop_start_time = self.get_clock().now()
                return
            return

        if self.state == State.WAIT_STOP:
            # Do not pause global_control here; publish STOP continuously instead.
            self.control_pause_pub.publish(Bool(data=False))
            self.publish_stop_speed()
            if self.stop_start_time is None:
                self.stop_start_time = self.get_clock().now()
                return
            elapsed = (self.get_clock().now() - self.stop_start_time).nanoseconds / 1e9
            if elapsed < self.checkpoint_stop_sec:
                return

            self.current_idx += 1
            if self.current_idx >= len(self.checkpoints_xy):
                self.finish_mission()
                return

            self.control_pause_pub.publish(Bool(data=False))
            self.publish_cruise_speed()
            self.state = State.DRIVE
            self.stop_start_time = None

            tx, ty = self.checkpoints_xy[self.current_idx]
            self.get_logger().info(
                f"Proceed to checkpoint {self.current_idx + 1}/{len(self.checkpoints_xy)} "
                f"= ({tx:.4f}, {ty:.4f})"
            )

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
        pose = self.pose_for_checks()
        if pose is None:
            return None
        if idx < 0 or idx >= len(self.checkpoints_xy):
            return None
        tx, ty = self.checkpoints_xy[idx]
        px = float(pose.position.x)
        py = float(pose.position.y)
        if self.distance_mode == "x_only":
            return abs(tx - px)
        return math.hypot(tx - px, ty - py)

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


def main(args=None):
    rclpy.init(args=args)
    node = SimpleParkingOrchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
