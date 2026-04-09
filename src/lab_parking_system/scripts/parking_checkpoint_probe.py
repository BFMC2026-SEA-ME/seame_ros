#!/usr/bin/env python3
"""
Checkpoint-only parking probe.

Purpose:
- Ignore vehicle detection and park-in/park-out logic.
- In parking mode, verify that the vehicle reaches each configured checkpoint.
- At each checkpoint: stop for checkpoint_stop_sec, then proceed to next checkpoint.
"""

import math
from enum import Enum
from typing import List, Optional, Tuple

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from seame_msgs.msg import LongitudinalCommand
from std_msgs.msg import Bool


class ProbeState(Enum):
    IDLE = 0
    DRIVE = 1
    WAIT_STOP = 2
    DONE = 3


class ParkingCheckpointProbe(Node):
    def __init__(self):
        super().__init__("parking_checkpoint_probe")

        self._declare_and_load_params()
        self._checkpoints_xy = self._parse_checkpoints(self._checkpoints_raw)

        self.state = ProbeState.IDLE
        self.mode_active = False
        self.current_map_pose: Optional[Pose] = None
        self.current_odom_pose: Optional[Pose] = None
        self.checkpoint_idx = 0
        self.stop_wait_start = None
        self.last_progress_log_time = None

        self.create_subscription(PoseStamped, self.map_pose_topic, self._map_pose_cb, 10)
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, 10)
        self.create_subscription(Bool, self.sign_topic, self._sign_cb, 10)

        self.mode_enter_pub = self.create_publisher(Bool, self.parking_mode_enter_topic, 10)
        self.mode_exit_pub = self.create_publisher(Bool, self.parking_mode_exit_topic, 10)
        self.control_pause_pub = self.create_publisher(Bool, self.control_pause_topic, 10)
        self.succeeded_pub = self.create_publisher(Bool, self.succeeded_topic, 10)
        self.longitudinal_cmd_pub = self.create_publisher(
            LongitudinalCommand, self.longitudinal_cmd_topic, 10
        )
        self.ackermann_cmd_pub = self.create_publisher(
            AckermannDriveStamped, self.ackermann_cmd_topic, 10
        )

        self.timer = self.create_timer(0.1, self._on_timer)
        self.speed_timer = self.create_timer(
            1.0 / max(1.0, self.parking_speed_publish_hz), self._on_speed_timer
        )

        self.get_logger().info(
            "parking_checkpoint_probe ready: "
            f"checkpoints={len(self._checkpoints_xy)} "
            f"reach_dist={self.checkpoint_reach_dist:.2f}({self._distance_metric_name()}) "
            f"stop={self.checkpoint_stop_sec:.1f}s "
            f"speed={self.parking_target_speed:.1f} "
            f"force_straight={self.force_straight_drive}"
        )
        if self.autostart:
            self._start_probe()

    def _declare_and_load_params(self):
        defaults = {
            "map_pose_topic": "/global_pose",
            "odom_topic": "/odometry/filtered",
            "sign_topic": "/parking/sign",
            "longitudinal_cmd_topic": "/longitudinal_cmd",
            "ackermann_cmd_topic": "/ackermann_cmd",
            "parking_mode_enter_topic": "/parking/mode_enter",
            "parking_mode_exit_topic": "/parking/mode_exit",
            "control_pause_topic": "/parking/control_pause",
            "succeeded_topic": "/parking/succeeded",
            "checkpoint_reach_dist": 0.20,
            "use_x_only_distance": True,
            "checkpoint_stop_sec": 1.0,
            "parking_target_speed": 12.0,
            "parking_speed_publish_hz": 5.0,
            "force_straight_drive": True,
            "straight_steering_angle": 0.0,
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
        for key, value in defaults.items():
            self.declare_parameter(key, value)

        self.map_pose_topic = str(self.get_parameter("map_pose_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.sign_topic = str(self.get_parameter("sign_topic").value)
        self.longitudinal_cmd_topic = str(self.get_parameter("longitudinal_cmd_topic").value)
        self.ackermann_cmd_topic = str(self.get_parameter("ackermann_cmd_topic").value)
        self.parking_mode_enter_topic = str(self.get_parameter("parking_mode_enter_topic").value)
        self.parking_mode_exit_topic = str(self.get_parameter("parking_mode_exit_topic").value)
        self.control_pause_topic = str(self.get_parameter("control_pause_topic").value)
        self.succeeded_topic = str(self.get_parameter("succeeded_topic").value)
        self.checkpoint_reach_dist = float(self.get_parameter("checkpoint_reach_dist").value)
        self.use_x_only_distance = bool(self.get_parameter("use_x_only_distance").value)
        self.checkpoint_stop_sec = float(self.get_parameter("checkpoint_stop_sec").value)
        self.parking_target_speed = float(self.get_parameter("parking_target_speed").value)
        self.parking_speed_publish_hz = float(self.get_parameter("parking_speed_publish_hz").value)
        self.force_straight_drive = bool(self.get_parameter("force_straight_drive").value)
        self.straight_steering_angle = float(self.get_parameter("straight_steering_angle").value)
        self.autostart = bool(self.get_parameter("autostart").value)
        self.allow_restart = bool(self.get_parameter("allow_restart").value)
        self._checkpoints_raw = [float(v) for v in list(self.get_parameter("checkpoints").value)]

    def _parse_checkpoints(self, raw: List[float]) -> List[Tuple[float, float]]:
        if not raw:
            self.get_logger().warn("No checkpoints configured.")
            return []
        stride = 0
        if len(raw) % 3 == 0:
            stride = 3
        elif len(raw) % 2 == 0:
            stride = 2
        else:
            self.get_logger().error(
                f"Invalid checkpoints length={len(raw)} (must be 2N or 3N)."
            )
            return []

        out: List[Tuple[float, float]] = []
        for i in range(0, len(raw), stride):
            out.append((float(raw[i]), float(raw[i + 1])))
        return out

    def _map_pose_cb(self, msg: PoseStamped):
        self.current_map_pose = msg.pose

    def _odom_cb(self, msg: Odometry):
        self.current_odom_pose = msg.pose.pose

    def _sign_cb(self, msg: Bool):
        if not msg.data:
            return
        if self.mode_active:
            return
        if self.state == ProbeState.DONE and not self.allow_restart:
            self.get_logger().info("Sign received but probe already done (allow_restart=false).")
            return
        self._start_probe()

    def _start_probe(self):
        if not self._checkpoints_xy:
            self.get_logger().error("Cannot start probe: no valid checkpoints.")
            return

        self.mode_active = True
        self.state = ProbeState.DRIVE
        self.stop_wait_start = None
        self.last_progress_log_time = None
        self.checkpoint_idx = self._select_start_checkpoint_index()

        self.mode_enter_pub.publish(Bool(data=True))
        if self.force_straight_drive:
            # Keep global_control paused while probe publishes direct straight Ackermann commands.
            self.control_pause_pub.publish(Bool(data=True))
            self._publish_direct_cmd(self.parking_target_speed)
        else:
            self.control_pause_pub.publish(Bool(data=False))
            self._publish_speed_cmd()

        tx, ty = self._checkpoints_xy[self.checkpoint_idx]
        self.get_logger().info(
            f"Probe started: start_idx={self.checkpoint_idx}/{len(self._checkpoints_xy)} "
            f"target=({tx:.4f}, {ty:.4f})"
        )

    def _finish_probe(self):
        self.mode_active = False
        self.state = ProbeState.DONE
        self.stop_wait_start = None
        if self.force_straight_drive:
            self._publish_direct_cmd(0.0)
        self.control_pause_pub.publish(Bool(data=False))
        self.mode_exit_pub.publish(Bool(data=True))
        self.succeeded_pub.publish(Bool(data=True))
        self.get_logger().info("Checkpoint probe complete: all checkpoints visited.")

    def _on_timer(self):
        if self.state in (ProbeState.IDLE, ProbeState.DONE):
            return

        if self.state == ProbeState.DRIVE:
            if self.checkpoint_idx >= len(self._checkpoints_xy):
                self._finish_probe()
                return

            if self._is_checkpoint_reached(self.checkpoint_idx):
                tx, ty = self._checkpoints_xy[self.checkpoint_idx]
                self.get_logger().info(
                    f"Checkpoint {self.checkpoint_idx} reached at ({tx:.4f}, {ty:.4f}) "
                    f"-> stop {self.checkpoint_stop_sec:.1f}s"
                )
                if self.force_straight_drive:
                    self._publish_direct_cmd(0.0)
                else:
                    self.control_pause_pub.publish(Bool(data=True))
                self.state = ProbeState.WAIT_STOP
                self.stop_wait_start = self.get_clock().now()
                return

            self._log_progress_throttled()
            return

        if self.state == ProbeState.WAIT_STOP:
            if self.stop_wait_start is None:
                self.stop_wait_start = self.get_clock().now()
                return
            elapsed = (self.get_clock().now() - self.stop_wait_start).nanoseconds / 1e9
            if elapsed < self.checkpoint_stop_sec:
                return

            self.checkpoint_idx += 1
            if self.checkpoint_idx >= len(self._checkpoints_xy):
                self._finish_probe()
                return

            if self.force_straight_drive:
                self.control_pause_pub.publish(Bool(data=True))
                self._publish_direct_cmd(self.parking_target_speed)
            else:
                self.control_pause_pub.publish(Bool(data=False))
                self._publish_speed_cmd()
            tx, ty = self._checkpoints_xy[self.checkpoint_idx]
            self.get_logger().info(
                f"Proceed to checkpoint {self.checkpoint_idx}/{len(self._checkpoints_xy) - 1} "
                f"target=({tx:.4f}, {ty:.4f})"
            )
            self.state = ProbeState.DRIVE
            self.stop_wait_start = None

    def _on_speed_timer(self):
        if not self.mode_active:
            return
        if self.state != ProbeState.DRIVE:
            return
        if self.force_straight_drive:
            self._publish_direct_cmd(self.parking_target_speed)
        else:
            self._publish_speed_cmd()

    def _publish_speed_cmd(self):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = float(self.parking_target_speed)
        self.longitudinal_cmd_pub.publish(msg)

    def _publish_direct_cmd(self, speed: float):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.speed = float(speed)
        cmd.drive.steering_angle = float(self.straight_steering_angle)
        self.ackermann_cmd_pub.publish(cmd)

    def _distance_metric_name(self) -> str:
        return "abs_dx" if self.use_x_only_distance else "euclidean"

    def _pose_for_checks(self) -> Optional[Pose]:
        if self.current_map_pose is not None:
            return self.current_map_pose
        return self.current_odom_pose

    def _select_start_checkpoint_index(self) -> int:
        pose = self._pose_for_checks()
        if pose is None or not self._checkpoints_xy:
            return 0
        px = float(pose.position.x)
        py = float(pose.position.y)

        best_idx = 0
        best_dist = float("inf")
        for i, (cx, cy) in enumerate(self._checkpoints_xy):
            if self.use_x_only_distance:
                d = abs(px - cx)
            else:
                d = math.hypot(px - cx, py - cy)
            if d < best_dist:
                best_dist = d
                best_idx = i
        return best_idx

    def _distance_to_checkpoint(self, idx: int) -> Optional[float]:
        pose = self._pose_for_checks()
        if pose is None:
            return None
        if idx < 0 or idx >= len(self._checkpoints_xy):
            return None
        tx, ty = self._checkpoints_xy[idx]
        x = float(pose.position.x)
        if self.use_x_only_distance:
            return abs(tx - x)
        y = float(pose.position.y)
        return math.hypot(tx - x, ty - y)

    def _is_checkpoint_reached(self, idx: int) -> bool:
        d = self._distance_to_checkpoint(idx)
        if d is None:
            return False
        return d <= self.checkpoint_reach_dist

    def _log_progress_throttled(self):
        now = self.get_clock().now()
        if self.last_progress_log_time is not None:
            dt = (now - self.last_progress_log_time).nanoseconds / 1e9
            if dt < 1.0:
                return
        self.last_progress_log_time = now

        d = self._distance_to_checkpoint(self.checkpoint_idx)
        if d is None or self.checkpoint_idx >= len(self._checkpoints_xy):
            return
        tx, ty = self._checkpoints_xy[self.checkpoint_idx]
        pose = self._pose_for_checks()
        if pose is None:
            return
        x = float(pose.position.x)
        y = float(pose.position.y)
        dx = abs(tx - x)
        dy = abs(ty - y)
        self.get_logger().info(
            f"DRIVE checkpoint {self.checkpoint_idx}/{len(self._checkpoints_xy) - 1} "
            f"target=({tx:.4f}, {ty:.4f}) "
            f"pose=({x:.4f}, {y:.4f}) "
            f"dx={dx:.3f} dy={dy:.3f} {self._distance_metric_name()}={d:.3f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = ParkingCheckpointProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
