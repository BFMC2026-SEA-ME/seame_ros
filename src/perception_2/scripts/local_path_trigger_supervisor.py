#!/usr/bin/env python3
# coding: utf-8

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path
from std_msgs.msg import Bool


NS_PER_SEC = int(1e9)


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * NS_PER_SEC + int(stamp.nanosec)


class LocalPathTriggerSupervisor(Node):
    def __init__(self):
        super().__init__("local_path_trigger_supervisor")

        self.declare_parameter("enabled", True)
        self.declare_parameter("local_path_topic", "/local_path")
        self.declare_parameter("global_path_topic", "/global_path")
        self.declare_parameter(
            "lane_change_path_active_topic", "/lane_change_path_active"
        )
        self.declare_parameter("lane_change_started_topic", "/lane_change_started")
        self.declare_parameter("lane_return_completed_topic", "/lane_return_completed")
        self.declare_parameter("local_path_timeout_sec", 0.30)
        self.declare_parameter("global_path_timeout_sec", 0.50)
        self.declare_parameter("lane_change_path_active_timeout_sec", 0.30)
        self.declare_parameter("local_path_enter_confirm_sec", 0.10)
        self.declare_parameter("local_path_exit_confirm_sec", 0.20)
        self.declare_parameter("require_global_path_for_return", True)
        self.declare_parameter("trigger_repeat_count", 3)
        self.declare_parameter("trigger_repeat_interval_sec", 0.05)
        self.declare_parameter("supervisor_rate_hz", 20.0)

        gp = lambda name: self.get_parameter(name).value

        self.enabled = bool(gp("enabled"))
        self.local_path_topic = str(gp("local_path_topic"))
        self.global_path_topic = str(gp("global_path_topic"))
        self.lane_change_path_active_topic = str(gp("lane_change_path_active_topic"))
        self.lane_change_started_topic = str(gp("lane_change_started_topic"))
        self.lane_return_completed_topic = str(gp("lane_return_completed_topic"))
        self.local_path_timeout_sec = max(0.0, float(gp("local_path_timeout_sec")))
        self.global_path_timeout_sec = max(0.0, float(gp("global_path_timeout_sec")))
        self.lane_change_path_active_timeout_sec = max(
            0.0, float(gp("lane_change_path_active_timeout_sec"))
        )
        self.local_path_enter_confirm_sec = max(
            0.0, float(gp("local_path_enter_confirm_sec"))
        )
        self.local_path_exit_confirm_sec = max(
            0.0, float(gp("local_path_exit_confirm_sec"))
        )
        self.require_global_path_for_return = bool(gp("require_global_path_for_return"))
        self.trigger_repeat_count = max(1, int(gp("trigger_repeat_count")))
        self.trigger_repeat_interval_sec = max(
            0.0, float(gp("trigger_repeat_interval_sec"))
        )
        self.supervisor_rate_hz = max(1.0, float(gp("supervisor_rate_hz")))

        self.local_path_valid = False
        self.local_path_stamp_ns = 0
        self.local_path_msg = None
        self.global_path_valid = False
        self.global_path_stamp_ns = 0
        self.lane_change_path_active = False
        self.lane_change_path_active_stamp_ns = 0

        self.active = False
        self.local_ready_since_ns = 0
        self.local_not_ready_since_ns = 0
        self.override_active_since_ns = 0
        self.override_not_active_since_ns = 0
        self.block_start_until_local_clears = False

        self.pending_start_pulses = 0
        self.pending_return_pulses = 0
        self.next_start_pulse_ns = 0
        self.next_return_pulse_ns = 0

        self._last_local_ready = None
        self._last_global_ready = None
        self._last_override_active = None

        self.create_subscription(Path, self.local_path_topic, self.local_path_callback, 10)
        self.create_subscription(
            Path, self.global_path_topic, self.global_path_callback, 10
        )
        self.create_subscription(
            Bool,
            self.lane_change_path_active_topic,
            self.lane_change_path_active_callback,
            10,
        )

        self.lane_change_started_pub = self.create_publisher(
            Bool, self.lane_change_started_topic, 10
        )
        self.lane_return_completed_pub = self.create_publisher(
            Bool, self.lane_return_completed_topic, 10
        )

        self.timer = self.create_timer(1.0 / self.supervisor_rate_hz, self.on_timer)

        self.get_logger().info(
            "LocalPathTriggerSupervisor started. "
            f"enabled={self.enabled} "
            f"local_path={self.local_path_topic} "
            f"global_path={self.global_path_topic} "
            f"lane_change_path_active={self.lane_change_path_active_topic} "
            f"lane_change_started={self.lane_change_started_topic} "
            f"lane_return_completed={self.lane_return_completed_topic}"
        )

    def local_path_callback(self, msg: Path):
        self.local_path_valid = len(msg.poses) >= 2
        self.local_path_msg = msg
        self.local_path_stamp_ns = self._message_stamp_ns(msg.header.stamp)

    def global_path_callback(self, msg: Path):
        self.global_path_valid = len(msg.poses) >= 2
        self.global_path_stamp_ns = self._message_stamp_ns(msg.header.stamp)

    def lane_change_path_active_callback(self, msg: Bool):
        self.lane_change_path_active = bool(msg.data)
        self.lane_change_path_active_stamp_ns = self.get_clock().now().nanoseconds

    def _message_stamp_ns(self, stamp) -> int:
        ns = stamp_to_ns(stamp)
        if ns > 0:
            return ns
        return self.get_clock().now().nanoseconds

    def _is_fresh(self, stamp_ns: int, timeout_sec: float) -> bool:
        if stamp_ns <= 0:
            return False
        if timeout_sec <= 0.0:
            return True
        age_ns = self.get_clock().now().nanoseconds - int(stamp_ns)
        return age_ns <= int(timeout_sec * NS_PER_SEC)

    def _local_ready(self) -> bool:
        return self.local_path_valid and self._is_fresh(
            self.local_path_stamp_ns, self.local_path_timeout_sec
        )

    def _global_ready(self) -> bool:
        return self.global_path_valid and self._is_fresh(
            self.global_path_stamp_ns, self.global_path_timeout_sec
        )

    def _override_active(self) -> bool:
        if self._is_fresh(
            self.lane_change_path_active_stamp_ns,
            self.lane_change_path_active_timeout_sec,
        ):
            return bool(self.lane_change_path_active)
        return self._local_ready()

    def _elapsed_sec(self, since_ns: int, now_ns: int) -> float:
        if since_ns <= 0:
            return 0.0
        return max(0.0, float(now_ns - since_ns) / NS_PER_SEC)

    def _queue_start_pulses(self, now_ns: int):
        self.pending_start_pulses = self.trigger_repeat_count
        self.next_start_pulse_ns = now_ns

    def _queue_return_pulses(self, now_ns: int):
        self.pending_return_pulses = self.trigger_repeat_count
        self.next_return_pulse_ns = now_ns

    def _publish_pending_pulses(self, now_ns: int):
        interval_ns = int(self.trigger_repeat_interval_sec * NS_PER_SEC)

        if (
            self.pending_start_pulses > 0
            and now_ns >= self.next_start_pulse_ns
            and self.enabled
        ):
            msg = Bool()
            msg.data = True
            self.lane_change_started_pub.publish(msg)
            self.pending_start_pulses -= 1
            self.next_start_pulse_ns = now_ns + interval_ns

        if (
            self.pending_return_pulses > 0
            and now_ns >= self.next_return_pulse_ns
            and self.enabled
        ):
            msg = Bool()
            msg.data = True
            self.lane_return_completed_pub.publish(msg)
            self.pending_return_pulses -= 1
            self.next_return_pulse_ns = now_ns + interval_ns

    def on_timer(self):
        now_ns = self.get_clock().now().nanoseconds
        local_ready = self._local_ready()
        global_ready = self._global_ready()
        override_active = self._override_active()

        if local_ready != self._last_local_ready:
            self._last_local_ready = local_ready
            self.get_logger().info(f"local_path ready -> {local_ready}")
        if global_ready != self._last_global_ready:
            self._last_global_ready = global_ready
            self.get_logger().info(f"global_path ready -> {global_ready}")
        if override_active != self._last_override_active:
            self._last_override_active = override_active
            self.get_logger().info(f"local override active -> {override_active}")

        if local_ready:
            if self.local_ready_since_ns <= 0:
                self.local_ready_since_ns = now_ns
            self.local_not_ready_since_ns = 0
        else:
            if self.local_not_ready_since_ns <= 0:
                self.local_not_ready_since_ns = now_ns
            self.local_ready_since_ns = 0
            if self.block_start_until_local_clears:
                self.block_start_until_local_clears = False
                self.get_logger().info(
                    "local_path cleared after return -> supervisor can accept next start"
                )

        if override_active:
            if self.override_active_since_ns <= 0:
                self.override_active_since_ns = now_ns
            self.override_not_active_since_ns = 0
        else:
            if self.override_not_active_since_ns <= 0:
                self.override_not_active_since_ns = now_ns
            self.override_active_since_ns = 0

        if not self.active:
            if override_active and local_ready and not self.block_start_until_local_clears:
                enter_elapsed = min(
                    self._elapsed_sec(self.local_ready_since_ns, now_ns),
                    self._elapsed_sec(self.override_active_since_ns, now_ns),
                )
                if enter_elapsed >= self.local_path_enter_confirm_sec:
                    self.active = True
                    self._queue_start_pulses(now_ns)
                    self.get_logger().info(
                        "local_path became active -> publish lane_change_started"
                    )
        else:
            if not self.active and self.block_start_until_local_clears:
                pass
            elif not override_active:
                exit_elapsed = self._elapsed_sec(
                    self.override_not_active_since_ns, now_ns
                )
                can_return = exit_elapsed >= self.local_path_exit_confirm_sec
                if can_return and self.require_global_path_for_return:
                    can_return = global_ready

                if can_return:
                    self.active = False
                    self.block_start_until_local_clears = True
                    self._queue_return_pulses(now_ns)
                    self.get_logger().info(
                        "local override became inactive -> publish lane_return_completed"
                    )

        self._publish_pending_pulses(now_ns)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPathTriggerSupervisor()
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
