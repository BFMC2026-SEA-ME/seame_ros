#!/usr/bin/env python3
"""
Parking Orchestrator

Flow:
1) Wait /parking/sign_detected=true
2) Enter parking mode (/parking/mode_enter), force parking cruise speed
3) Drive by global_planning/global_control to checkpoint (monitor odom)
4) Pause global_control for 1s at checkpoint
5) Check obstacle detector result
6) Occupied -> resume and move to next checkpoint
7) Empty -> run hardcoded parking/park-out by direct command output
8) Exit parking mode (/parking/mode_exit) and resume normal driving
"""

import json
import math
import re
from enum import Enum
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from seame_msgs.msg import LongitudinalCommand

try:
    from nav2_msgs.action import ComputePathToPose

    NAV2_ACTION_AVAILABLE = True
except Exception:
    ComputePathToPose = None
    NAV2_ACTION_AVAILABLE = False


TARGET_YAW = -3.139


class State(Enum):
    IDLE = 0
    DRIVE = 1
    WAIT_STOP = 2
    WAIT_DETECT = 3
    PARK_IN = 4
    PARK_OUT = 5
    MISSION_DONE = 6


class ParkingOrchestrator(Node):
    def __init__(self):
        super().__init__("parking_orchestrator")
        self._init_parameters()
        self._init_slots()

        self.state = State.IDLE
        self.current_pose = None
        self.current_map_pose = None
        self.detection_result: Optional[str] = None
        self.stop_wait_start = None
        self.wait_detect_start = None
        self.checkpoint_idx = 0
        self.goal_sent_idx = None
        self.last_goal_publish_time = None
        self.parking_slot_idx = None
        self.parking_mode_active = False
        self.parking_cycle_completed = False
        self.latest_global_path: Optional[Path] = None
        self.active_goal_node_id: Optional[str] = None

        self.park_out_timer = None
        self._hardcoded_timer = None

        self._init_communication()
        self.timer = self.create_timer(0.1, self.state_machine)
        self.speed_timer = self.create_timer(
            1.0 / max(1.0, self.parking_speed_publish_hz),
            self._publish_parking_speed_if_needed,
        )
        self.get_logger().info("=== Parking Orchestrator Started ===")

    def _init_parameters(self):
        params = {
            "frame_id": "map",
            "odom_topic": "/odometry/filtered",
            "map_pose_topic": "/global_pose",
            "detection_topic": "/vehicle_detection",
            "sign_detected_topic": "/parking/sign_detected",
            "goal_topic": "/global_planning/goal_node_id",
            "start_goal_topic": "/global_planning/start_goal",
            "global_path_topic": "/global_path",
            "longitudinal_cmd_topic": "/longitudinal_cmd",
            "parking_mode_enter_topic": "/parking/mode_enter",
            "parking_mode_exit_topic": "/parking/mode_exit",
            "control_pause_topic": "/parking/control_pause",
            "succeeded_topic": "/parking/succeeded",
            "command_topic": "/parking/legacy_command",
            "path_preview_topic": "/received_global_plan",
            "compute_path_action_name": "compute_path_to_pose",
            "enable_path_preview": False,
            "nav_server_wait_timeout": 10.0,
            "checkpoint_reach_dist": 0.20,
            "goal_reach_dist": 0.10,
            "checkpoint_stop_sec": 1.0,
            "detection_wait_timeout": 2.0,
            "parking_target_speed": 0.15,
            "parking_speed_publish_hz": 5.0,
            "goal_republish_sec": 0.5,
            "phase2_ref_right_slot_x": 9.44,
            "phase2_ref_right_slot_y": 0.5655,
            "phase2_ref_right_goal_x": 9.316,
            "phase2_ref_right_goal_y": 0.559,
            # NOTE:
            # Do not use [] as default here. In ROS 2 Humble + rclpy, an empty list
            # can be inferred as BYTE_ARRAY, which later conflicts with STRING_ARRAY
            # overrides from YAML (e.g. ["47", "51", "56"]).
            "checkpoint_goal_node_ids": [""],
        }
        for k, v in params.items():
            self.declare_parameter(k, v)

        self.frame = str(self.get_parameter("frame_id").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.map_pose_topic = str(self.get_parameter("map_pose_topic").value)
        self.detection_topic = str(self.get_parameter("detection_topic").value)
        self.sign_detected_topic = str(self.get_parameter("sign_detected_topic").value)
        self.goal_topic = str(self.get_parameter("goal_topic").value)
        self.start_goal_topic = str(self.get_parameter("start_goal_topic").value)
        self.global_path_topic = str(self.get_parameter("global_path_topic").value)
        self.longitudinal_cmd_topic = str(self.get_parameter("longitudinal_cmd_topic").value)
        self.parking_mode_enter_topic = str(self.get_parameter("parking_mode_enter_topic").value)
        self.parking_mode_exit_topic = str(self.get_parameter("parking_mode_exit_topic").value)
        self.control_pause_topic = str(self.get_parameter("control_pause_topic").value)
        self.succeeded_topic = str(self.get_parameter("succeeded_topic").value)
        self.command_topic = str(self.get_parameter("command_topic").value)
        self.path_preview_topic = str(self.get_parameter("path_preview_topic").value)
        self.compute_path_action_name = str(self.get_parameter("compute_path_action_name").value)
        self.enable_path_preview = bool(self.get_parameter("enable_path_preview").value)
        self.nav_wait_timeout = float(self.get_parameter("nav_server_wait_timeout").value)
        self.checkpoint_reach_dist = float(self.get_parameter("checkpoint_reach_dist").value)
        self.goal_reach_dist = float(self.get_parameter("goal_reach_dist").value)
        self.checkpoint_stop_sec = float(self.get_parameter("checkpoint_stop_sec").value)
        self.detection_wait_timeout = float(self.get_parameter("detection_wait_timeout").value)
        self.parking_target_speed = float(self.get_parameter("parking_target_speed").value)
        self.parking_speed_publish_hz = float(self.get_parameter("parking_speed_publish_hz").value)
        self.goal_republish_sec = float(self.get_parameter("goal_republish_sec").value)
        self.checkpoint_goal_node_ids = [
            str(v).strip()
            for v in list(self.get_parameter("checkpoint_goal_node_ids").value)
            if str(v).strip()
        ]

        ref_x = float(self.get_parameter("phase2_ref_right_slot_x").value)
        ref_y = float(self.get_parameter("phase2_ref_right_slot_y").value)
        self.phase2_dx = float(self.get_parameter("phase2_ref_right_goal_x").value) - ref_x
        self.phase2_dy = float(self.get_parameter("phase2_ref_right_goal_y").value) - ref_y

    def _init_slots(self):
        checkpoints = [
            4.9340,
            5.2964,
            TARGET_YAW,
            4.1549,
            5.3078,
            TARGET_YAW,
            3.3258,
            5.3247,
            TARGET_YAW,
            2.438,
            5.3247,
            TARGET_YAW,
        ]
        right_slots = [
            4.222,
            5.2675,
            TARGET_YAW,
            3.461,
            5.2675,
            TARGET_YAW,
            2.706,
            5.2675,
            TARGET_YAW,
        ]

        for name, val in [("checkpoints", checkpoints), ("right_slots", right_slots)]:
            self.declare_parameter(name, val)

        self.checkpoints = list(self.get_parameter("checkpoints").value)
        self.right_slots = list(self.get_parameter("right_slots").value)
        self.num_checkpoints = len(self.checkpoints) // 3
        self.num_slots = min(self.num_checkpoints, len(self.right_slots) // 3)

    def _init_communication(self):
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        self.create_subscription(PoseStamped, self.map_pose_topic, self.map_pose_cb, 10)
        self.create_subscription(String, self.detection_topic, self.detect_cb, 10)
        self.create_subscription(Bool, self.sign_detected_topic, self.sign_cb, 10)
        self.create_subscription(Path, self.global_path_topic, self.global_path_cb, 10)
        self.create_subscription(String, self.start_goal_topic, self.start_goal_cb, 10)

        self.control_pause_pub = self.create_publisher(Bool, self.control_pause_topic, 10)
        self.mode_enter_pub = self.create_publisher(Bool, self.parking_mode_enter_topic, 10)
        self.mode_exit_pub = self.create_publisher(Bool, self.parking_mode_exit_topic, 10)
        self.succeeded_pub = self.create_publisher(Bool, self.succeeded_topic, 10)
        self.goal_pub = self.create_publisher(String, self.goal_topic, 10)
        self.longitudinal_cmd_pub = self.create_publisher(
            LongitudinalCommand, self.longitudinal_cmd_topic, 10
        )
        self.auto_cmd_pub = self.create_publisher(String, self.command_topic, 10)

        preview_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.path_preview_pub = self.create_publisher(Path, self.path_preview_topic, preview_qos)

        self.compute_path_client = None
        if self.enable_path_preview and NAV2_ACTION_AVAILABLE:
            self.compute_path_client = ActionClient(self, ComputePathToPose, self.compute_path_action_name)
        elif not self.enable_path_preview:
            self.get_logger().info("Path preview disabled by parameter. Using hardcoded parking path.")
        else:
            self.get_logger().warn("nav2_msgs not available. Path preview disabled; using hardcoded parking path.")

    def odom_cb(self, msg: Odometry):
        self.current_pose = msg.pose.pose

    def map_pose_cb(self, msg: PoseStamped):
        self.current_map_pose = msg.pose

    def detect_cb(self, msg: String):
        self.detection_result = msg.data

    def global_path_cb(self, msg: Path):
        self.latest_global_path = msg

    def start_goal_cb(self, msg: String):
        text = str(msg.data)
        m = re.search(r"goal\s*=\s*([0-9]+)", text)
        if m:
            self.active_goal_node_id = m.group(1)

    def sign_cb(self, msg: Bool):
        if not msg.data:
            return
        if self.parking_mode_active or self.parking_cycle_completed:
            return
        self._begin_parking_mode()

    def _begin_parking_mode(self):
        self.parking_mode_active = True
        self.state = State.DRIVE
        self.detection_result = None
        self.wait_detect_start = None
        self.parking_slot_idx = None
        self.goal_sent_idx = None
        self.last_goal_publish_time = None
        self.checkpoint_idx = self._select_start_checkpoint_index()

        self.mode_enter_pub.publish(Bool(data=True))
        self.control_pause_pub.publish(Bool(data=False))
        self._publish_parking_speed_cmd()
        self._publish_checkpoint_goal_if_configured(self.checkpoint_idx)

        self.get_logger().info(
            f"Parking sign detected -> enter parking mode, start checkpoint idx={self.checkpoint_idx}"
        )

    def state_machine(self):
        if self.state in (State.IDLE, State.MISSION_DONE):
            return

        if self.state == State.DRIVE:
            self._state_drive()
            return

        if self.state == State.WAIT_STOP:
            self._state_wait_stop()
            return

        if self.state == State.WAIT_DETECT:
            self._state_wait_detect()
            return

    def _state_drive(self):
        if self.checkpoint_idx >= self.num_slots:
            self._finish_without_parking("No empty slot found in configured checkpoints")
            return
        if self.current_pose is None:
            return

        self._publish_checkpoint_goal_if_configured(self.checkpoint_idx)

        if not self._is_drive_goal_reached(self.checkpoint_idx):
            return

        self.state = State.WAIT_STOP
        self.stop_wait_start = self.get_clock().now()
        self.control_pause_pub.publish(Bool(data=True))
        self.get_logger().info(
            f"Checkpoint idx={self.checkpoint_idx} reached -> WAIT_STOP ({self.checkpoint_stop_sec:.1f}s)"
        )

    def _state_wait_stop(self):
        if self.stop_wait_start is None:
            self.stop_wait_start = self.get_clock().now()
            return
        elapsed = (self.get_clock().now() - self.stop_wait_start).nanoseconds / 1e9
        if elapsed < self.checkpoint_stop_sec:
            return

        self.state = State.WAIT_DETECT
        self.wait_detect_start = self.get_clock().now()
        self.stop_wait_start = None
        self.detection_result = None
        self.get_logger().info(f"Checkpoint idx={self.checkpoint_idx} stop complete -> WAIT_DETECT")

    def _state_wait_detect(self):
        det = self._normalized_detection(self.detection_result)
        if det is None:
            if self.wait_detect_start is None:
                self.wait_detect_start = self.get_clock().now()
                return
            elapsed = (self.get_clock().now() - self.wait_detect_start).nanoseconds / 1e9
            if elapsed < self.detection_wait_timeout:
                return
            det = "occupied_timeout"
            self.get_logger().warn("Detection timeout -> treat as occupied and continue")

        if det == "none":
            self._start_parking_sequence()
            return

        self.get_logger().info(f"Checkpoint idx={self.checkpoint_idx}: occupied ({det}) -> next checkpoint")
        self.checkpoint_idx += 1
        self.state = State.DRIVE
        self.stop_wait_start = None
        self.wait_detect_start = None
        self.detection_result = None
        self.control_pause_pub.publish(Bool(data=False))
        self._publish_parking_speed_cmd()
        self._publish_checkpoint_goal_if_configured(self.checkpoint_idx)

    def _start_parking_sequence(self):
        if self.checkpoint_idx >= self.num_slots:
            self._finish_without_parking("No valid parking slot index")
            return
        self.parking_slot_idx = self.checkpoint_idx
        self.state = State.PARK_IN
        self.control_pause_pub.publish(Bool(data=True))
        self.get_logger().info(f"Empty slot at checkpoint idx={self.checkpoint_idx} -> start parking")
        self._request_path_preview_and_park()

    def _request_path_preview_and_park(self):
        x, y = self._get_pos(self.right_slots, self.parking_slot_idx)
        goal_x = x + self.phase2_dx
        goal_y = y + self.phase2_dy

        if self.compute_path_client is None:
            self._execute_hardcoded_parking()
            return
        if not self.compute_path_client.wait_for_server(timeout_sec=self.nav_wait_timeout):
            self.get_logger().warn("Path preview planner unavailable, fallback to hardcoded parking")
            self._execute_hardcoded_parking()
            return

        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = self.frame
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = float(goal_x)
        goal.goal.pose.position.y = float(goal_y)
        goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = self._yaw_to_quat(TARGET_YAW)
        goal.planner_id = ""
        goal.use_start = False

        future = self.compute_path_client.send_goal_async(goal)
        future.add_done_callback(self._path_goal_response)

    def _path_goal_response(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Path preview goal response error: {exc}")
            self._execute_hardcoded_parking()
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn("Path preview goal rejected")
            self._execute_hardcoded_parking()
            return

        goal_handle.get_result_async().add_done_callback(self._path_preview_result)

    def _path_preview_result(self, future):
        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().error(f"Path preview result error: {exc}")
            self._execute_hardcoded_parking()
            return

        status = int(res.status)
        num_poses = len(res.result.path.poses)
        if status == 4 and num_poses > 0:
            self.path_preview_pub.publish(res.result.path)
        self._execute_hardcoded_parking()

    def _execute_hardcoded_parking(self):
        self._run_sequence(
            [
                (25.0, -0.10, 4.0),
                (0.0, -0.10, 2.0),
                (-25.0, -0.10, 4.0),
                (0.0, 0.10, 1.5),
            ],
            on_complete=self._complete_park_in,
        )

    def _complete_park_in(self):
        self.get_logger().info("Park IN complete -> wait 3s")
        self._schedule_once(3.0, self.park_out)

    def park_out(self):
        self.state = State.PARK_OUT
        self._run_sequence(
            [
                (0.0, 0.00, 2.0),
                (0.0, -0.10, 1.5),
                (-25.0, 0.10, 4.0),
                (0.0, 0.10, 2.0),
            ],
            on_complete=lambda: self._run_until_yaw(25.0, 0.10, TARGET_YAW, self._complete_park_out),
        )

    def _complete_park_out(self):
        self.get_logger().info("Park OUT complete -> exit parking mode")
        self.parking_cycle_completed = True
        self.parking_mode_active = False
        self.control_pause_pub.publish(Bool(data=False))
        self.mode_exit_pub.publish(Bool(data=True))
        self.succeeded_pub.publish(Bool(data=True))
        self._reset_parking_state()
        self.state = State.MISSION_DONE

    def _finish_without_parking(self, reason: str):
        self.get_logger().warn(reason)
        self.parking_mode_active = False
        self.control_pause_pub.publish(Bool(data=False))
        self.mode_exit_pub.publish(Bool(data=True))
        self._reset_parking_state()
        self.state = State.MISSION_DONE

    def _reset_parking_state(self):
        self.stop_wait_start = None
        self.wait_detect_start = None
        self.parking_slot_idx = None
        self.goal_sent_idx = None
        self.last_goal_publish_time = None

    def _publish_checkpoint_goal_if_configured(self, idx: int):
        if idx < 0 or idx >= len(self.checkpoint_goal_node_ids):
            self.goal_sent_idx = idx
            return
        goal = self.checkpoint_goal_node_ids[idx].strip()
        if not goal:
            self.goal_sent_idx = idx
            return

        if idx == self.goal_sent_idx and self.last_goal_publish_time is not None:
            elapsed = (self.get_clock().now() - self.last_goal_publish_time).nanoseconds / 1e9
            if elapsed < self.goal_republish_sec:
                return

        msg = String()
        msg.data = goal
        self.goal_pub.publish(msg)
        self.goal_sent_idx = idx
        self.last_goal_publish_time = self.get_clock().now()
        self.get_logger().info(f"Published parking checkpoint goal node: {goal} (idx={idx})")

    def _goal_for_checkpoint(self, idx: int) -> str:
        if idx < 0 or idx >= len(self.checkpoint_goal_node_ids):
            return ""
        return self.checkpoint_goal_node_ids[idx].strip()

    def _is_drive_goal_reached(self, idx: int) -> bool:
        # Prefer node-goal based arrival when goal node ids are configured.
        configured_goal = self._goal_for_checkpoint(idx)
        if configured_goal:
            return self._is_current_goal_path_reached(configured_goal)
        return self._is_checkpoint_reached(idx)

    def _is_current_goal_path_reached(self, expected_goal_node: str) -> bool:
        pose = self._pose_for_goal_checks()
        if pose is None:
            return False
        if self.active_goal_node_id and self.active_goal_node_id != expected_goal_node:
            return False
        if self.latest_global_path is None or not self.latest_global_path.poses:
            return False

        goal_pose = self.latest_global_path.poses[-1].pose.position
        x = float(pose.position.x)
        y = float(pose.position.y)
        return math.hypot(goal_pose.x - x, goal_pose.y - y) <= self.goal_reach_dist

    def _select_start_checkpoint_index(self) -> int:
        pose = self._pose_for_goal_checks()
        if pose is None or self.num_slots <= 0:
            return 0
        best_idx = 0
        best_dist = float("inf")
        px = float(pose.position.x)
        py = float(pose.position.y)
        for i in range(self.num_slots):
            cx, cy = self._get_pos(self.checkpoints, i)
            d = math.hypot(px - cx, py - cy)
            if d < best_dist:
                best_dist = d
                best_idx = i
        return best_idx

    def _is_checkpoint_reached(self, idx: int) -> bool:
        pose = self._pose_for_goal_checks()
        if pose is None or idx < 0 or idx >= self.num_checkpoints:
            return False
        tx, ty = self._get_pos(self.checkpoints, idx)
        x = float(pose.position.x)
        y = float(pose.position.y)
        return math.hypot(tx - x, ty - y) <= self.checkpoint_reach_dist

    def _pose_for_goal_checks(self):
        if self.current_map_pose is not None:
            return self.current_map_pose
        return self.current_pose

    @staticmethod
    def _normalized_detection(raw: Optional[str]) -> Optional[str]:
        if raw is None:
            return None
        txt = str(raw).strip().lower()
        return txt if txt else None

    def _publish_parking_speed_cmd(self):
        msg = LongitudinalCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.command = LongitudinalCommand.COMMAND_CRUISE
        msg.reason = LongitudinalCommand.REASON_PARKING
        msg.highway_mode = False
        msg.target_speed = float(self.parking_target_speed)
        self.longitudinal_cmd_pub.publish(msg)

    def _publish_parking_speed_if_needed(self):
        if not self.parking_mode_active:
            return
        # parking maneuver 단계에서는 global_control를 pause 시키므로 speed override 불필요
        if self.state in (State.PARK_IN, State.PARK_OUT, State.MISSION_DONE, State.IDLE):
            return
        self._publish_parking_speed_cmd()

    def _run_sequence(self, steps, on_complete=None):
        def run_step(i):
            if i >= len(steps):
                self._brake()
                if on_complete:
                    on_complete()
                return
            steer, speed, duration = steps[i]
            self._run_for_seconds(steer, speed, duration, lambda: run_step(i + 1))

        run_step(0)

    def _run_for_seconds(self, steer, speed, duration, on_complete=None):
        self._cancel_timer()
        self._set_steer(steer)
        self._set_speed(speed)

        def _cb():
            self._cancel_timer()
            if on_complete:
                on_complete()

        self._hardcoded_timer = self.create_timer(duration, _cb)

    def _run_until_yaw(self, steer, speed, target_yaw, on_complete=None, tol=0.05, max_sec=8.0):
        self._cancel_timer()
        self._set_steer(steer)
        self._set_speed(speed)
        start = self.get_clock().now()

        def _cb():
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            reached = False
            if self.current_pose:
                yaw_err = self._normalize_angle(
                    target_yaw - self._quat_to_yaw(self.current_pose.orientation.z, self.current_pose.orientation.w)
                )
                reached = abs(yaw_err) <= tol
            if reached or elapsed >= max_sec:
                self._cancel_timer()
                self._brake()
                if on_complete:
                    on_complete()

        self._hardcoded_timer = self.create_timer(0.05, _cb)

    def _set_steer(self, deg):
        self._publish_cmd({"action": "2", "steerAngle": float(deg)})

    def _set_speed(self, spd):
        self._publish_cmd({"action": "1", "speed": float(spd)})

    def _brake(self):
        self._set_speed(0.0)
        self._publish_cmd({"action": "3", "steerAngle": 0.0})

    def _publish_cmd(self, payload):
        msg = String()
        msg.data = json.dumps(payload)
        self.auto_cmd_pub.publish(msg)

    def _cancel_timer(self):
        if self._hardcoded_timer:
            self._hardcoded_timer.cancel()
            self.destroy_timer(self._hardcoded_timer)
            self._hardcoded_timer = None

    def _schedule_once(self, delay, callback):
        if self.park_out_timer:
            self.park_out_timer.cancel()
            self.destroy_timer(self.park_out_timer)

        def _cb():
            if self.park_out_timer:
                self.park_out_timer.cancel()
                self.destroy_timer(self.park_out_timer)
                self.park_out_timer = None
            callback()

        self.park_out_timer = self.create_timer(delay, _cb)

    @staticmethod
    def _get_pos(arr, idx):
        return float(arr[idx * 3]), float(arr[idx * 3 + 1])

    @staticmethod
    def _yaw_to_quat(yaw):
        return math.sin(yaw / 2.0), math.cos(yaw / 2.0)

    @staticmethod
    def _quat_to_yaw(qz, qw):
        return math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)

    @staticmethod
    def _normalize_angle(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a


def main():
    rclpy.init()
    node = ParkingOrchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
