#!/usr/bin/env python3

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import String
from ackermann_msgs.msg import AckermannDriveStamped


class BfmcLegacyToAckermann(Node):
    def __init__(self) -> None:
        super().__init__("bfmc_legacy2ackermann")

        self.declare_parameter("input_topic", "/parking/legacy_command")
        self.declare_parameter("output_topic", "/ackermann_cmd")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("command_timeout_sec", 0.5)
        self.declare_parameter("steer_sign", -1.0)
        self.declare_parameter("steer_in_degrees", True)

        self.input_topic = str(self.get_parameter("input_topic").value)
        self.output_topic = str(self.get_parameter("output_topic").value)
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.command_timeout_sec = float(self.get_parameter("command_timeout_sec").value)
        self.steer_sign = float(self.get_parameter("steer_sign").value)
        self.steer_in_degrees = bool(self.get_parameter("steer_in_degrees").value)

        self._latest_speed = 0.0
        self._latest_steer_input = 0.0
        self._last_cmd_time = self.get_clock().now()

        low_latency_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.sub = self.create_subscription(String, self.input_topic, self._on_legacy_command, 20)
        self.pub = self.create_publisher(AckermannDriveStamped, self.output_topic, low_latency_qos)

        period = 1.0 / max(1.0, self.publish_rate_hz)
        self.timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f"Legacy->Ackermann adapter started | in={self.input_topic} out={self.output_topic} "
            f"steer_sign={self.steer_sign} deg={self.steer_in_degrees}"
        )

    def _on_legacy_command(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            self.get_logger().warn("Invalid JSON on legacy command topic", throttle_duration_sec=2.0)
            return

        action = str(payload.get("action", ""))

        if action == "1":
            self._latest_speed = float(payload.get("speed", 0.0))
            self._last_cmd_time = self.get_clock().now()
            self._publish_now()
            return

        if action == "2":
            self._latest_steer_input = float(payload.get("steerAngle", 0.0))
            self._last_cmd_time = self.get_clock().now()
            self._publish_now()
            return

        if action == "3":
            self._latest_speed = 0.0
            self._latest_steer_input = 0.0
            self._last_cmd_time = self.get_clock().now()
            self._publish_now()
            return

    def _convert_steer_to_ackermann(self, steer_input: float) -> float:
        if self.steer_in_degrees:
            steer_rad = math.radians(steer_input)
        else:
            steer_rad = steer_input
        return self.steer_sign * steer_rad

    def _publish_now(self) -> None:
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.drive.speed = float(self._latest_speed)
        out.drive.steering_angle = float(self._convert_steer_to_ackermann(self._latest_steer_input))
        self.pub.publish(out)

    def _on_timer(self) -> None:
        age = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        if age > self.command_timeout_sec:
            if self._latest_speed != 0.0:
                self._latest_speed = 0.0
                self._publish_now()
            return
        self._publish_now()


def main() -> None:
    rclpy.init()
    node = BfmcLegacyToAckermann()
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
