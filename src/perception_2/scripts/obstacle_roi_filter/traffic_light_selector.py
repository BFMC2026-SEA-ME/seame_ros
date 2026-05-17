#!/usr/bin/env python3
# coding: utf-8
"""Select nearest traffic light color from raw semaphore JSON stream."""

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32, String


STATE_TO_COLOR = {
    "red": 0,
    "yellow": 1,
    "green": 2,
}


class TrafficLightSelector(Node):
    def __init__(self):
        super().__init__("traffic_light_selector")

        self.declare_parameter("raw_traffic_topic", "/traffic_color")
        self.declare_parameter("nearest_color_topic", "/traffic_color_nearest")
        self.declare_parameter("pf_pose_topic", "/global_pose")
        self.declare_parameter("cache_timeout_sec", 2.0)
        self.declare_parameter("publish_rate_hz", 10.0)

        gp = lambda name: self.get_parameter(name).value
        self.raw_traffic_topic = str(gp("raw_traffic_topic"))
        self.nearest_color_topic = str(gp("nearest_color_topic"))
        self.pf_pose_topic = str(gp("pf_pose_topic"))
        self.cache_timeout_sec = max(0.0, float(gp("cache_timeout_sec")))
        self.publish_rate_hz = max(1.0, float(gp("publish_rate_hz")))

        self._pf_pose = None
        self._signal_cache = {}
        low_latency_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.create_subscription(
            String, self.raw_traffic_topic, self._raw_traffic_cb, low_latency_qos
        )
        self.create_subscription(
            PoseStamped, self.pf_pose_topic, self._pf_pose_cb, low_latency_qos
        )
        self.nearest_color_pub = self.create_publisher(
            Int32, self.nearest_color_topic, low_latency_qos
        )

        self.timer = self.create_timer(
            1.0 / self.publish_rate_hz,
            self._publish_nearest_color,
        )

        self.get_logger().info(
            "TrafficLightSelector started. "
            f"raw_traffic_topic={self.raw_traffic_topic}, "
            f"nearest_color_topic={self.nearest_color_topic}, "
            f"pf_pose_topic={self.pf_pose_topic}"
        )

    def _pf_pose_cb(self, msg: PoseStamped):
        self._pf_pose = msg.pose

    def _raw_traffic_cb(self, msg: String):
        parsed = self._parse_signal(msg.data)
        if parsed is None:
            return
        signal_id, x, y, color = parsed
        now_ns = self.get_clock().now().nanoseconds
        self._signal_cache[signal_id] = (x, y, color, now_ns)

    def _parse_signal(self, raw_data):
        text = str(raw_data).strip()
        if not text:
            return None

        try:
            payload = json.loads(text)
        except Exception:
            self.get_logger().warn(
                f"Ignoring invalid traffic payload: {text}",
                throttle_duration_sec=2.0,
            )
            return None

        if not isinstance(payload, dict):
            return None

        device = str(payload.get("device", "")).strip().lower()
        if device and device != "semaphore":
            return None

        color = None
        color_raw = payload.get("color")
        if color_raw is not None:
            try:
                color = int(color_raw)
            except (TypeError, ValueError):
                color = None

        if color not in (0, 1, 2):
            state = str(payload.get("state", "")).strip().lower()
            color = STATE_TO_COLOR.get(state)
        if color not in (0, 1, 2):
            return None

        try:
            x = float(payload["x"])
            y = float(payload["y"])
        except (KeyError, TypeError, ValueError):
            return None

        signal_id_raw = payload.get("id")
        try:
            signal_id = int(signal_id_raw)
        except (TypeError, ValueError):
            signal_id = f"xy:{x:.3f}:{y:.3f}"

        return signal_id, x, y, color

    def _prune_cache(self, now_ns: int):
        if self.cache_timeout_sec <= 0.0 or not self._signal_cache:
            return

        timeout_ns = int(self.cache_timeout_sec * 1e9)
        stale = [
            key
            for key, (_, _, _, ts_ns) in self._signal_cache.items()
            if (now_ns - ts_ns) > timeout_ns
        ]
        for key in stale:
            self._signal_cache.pop(key, None)

    def _select_nearest_color(self, now_ns: int):
        self._prune_cache(now_ns)
        if not self._signal_cache or self._pf_pose is None:
            return -1

        px = float(self._pf_pose.position.x)
        py = float(self._pf_pose.position.y)

        best_d2 = None
        best_color = -1
        for x, y, color, _ in self._signal_cache.values():
            dx = x - px
            dy = y - py
            d2 = dx * dx + dy * dy
            if best_d2 is None or d2 < best_d2:
                best_d2 = d2
                best_color = int(color)
        return best_color

    def _publish_nearest_color(self):
        now_ns = self.get_clock().now().nanoseconds
        color = self._select_nearest_color(now_ns)
        msg = Int32()
        msg.data = int(color)
        self.nearest_color_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLightSelector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
