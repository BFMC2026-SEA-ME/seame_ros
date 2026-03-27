#!/usr/bin/env python3
"""
Sequential Drive Node - 체크포인트 순차 주행 제어

- 체크포인트 순서: 현재위치 → (4.80, 4.9177) → (4.00, 4.9177) → (3.219, 4.9177) → (2.438, 4.9177)
- 각 체크포인트 도달 시 STOP_DURATION 동안 정지 후 다음으로 이동
- yaw = -3.139 (좌측 방향) 유지
- Parking Orchestrator 연동: pause/resume, checkpoint_arrived
"""

import json
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Int32
from nav_msgs.msg import Odometry


CHECKPOINTS = [
    (4.80, 4.9177),
    (4.00,  4.9177),
    (3.200, 4.9177),
    (2.438, 4.9177),
]

TARGET_YAW    = -3.139
DRIVE_SPEED   =  0.3
STOP_DURATION =  3.0
ARRIVE_DIST   =  0.15


class SequentialDrive(Node):
    def __init__(self):
        super().__init__('sequential_drive')
        self.declare_parameter('odom_topic', '/odometry/global')
        self.declare_parameter('command_topic', '/automobile/command')
        self.declare_parameter('checkpoint_arrived_topic', '/checkpoint_arrived')
        self.declare_parameter('checkpoint_arrived_idx_topic', '/checkpoint_arrived_idx')
        self.declare_parameter('pause_topic', '/parking/sequential_pause')
        self.declare_parameter('parking_succeeded_topic', '/parking/succeeded')

        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.command_topic = str(self.get_parameter('command_topic').value)
        self.checkpoint_arrived_topic = str(self.get_parameter('checkpoint_arrived_topic').value)
        self.checkpoint_arrived_idx_topic = str(self.get_parameter('checkpoint_arrived_idx_topic').value)
        self.pause_topic = str(self.get_parameter('pause_topic').value)
        self.parking_succeeded_topic = str(self.get_parameter('parking_succeeded_topic').value)

        # 위치 / yaw
        self.current_x        = 0.0
        self.current_y        = 0.0
        self.current_yaw      = 0.0
        self.current_yaw_rate = 0.0

        # 체크포인트 상태
        self.checkpoint_idx  = 0
        self.is_stopping     = False
        self.stop_start_time = None
        self.is_paused       = False
        self.is_parking_done = False
        self.sent_arrival    = False
        self.prev_steer_deg  = 0.0

        # Publishers
        self.cmd_pub = self.create_publisher(String, self.command_topic, 10)
        self.arrived_bool_pub = self.create_publisher(Bool, self.checkpoint_arrived_topic, 10)
        self.arrived_idx_pub = self.create_publisher(Int32, self.checkpoint_arrived_idx_topic, 10)

        # Subscribers
        self.create_subscription(Odometry, self.odom_topic,                 self.odom_callback,              10)
        self.create_subscription(Bool, self.pause_topic, self.pause_callback, 10)
        self.create_subscription(Bool, self.parking_succeeded_topic, self.parking_succeeded_callback, 10)

        self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info('=== Sequential Drive Started ===')
        self.get_logger().info(f'Checkpoints: {CHECKPOINTS}, target_yaw: {TARGET_YAW:.3f} rad')

    # ── 콜백 ──────────────────────────────────────────────────────────

    def odom_callback(self, msg: Odometry):
        self.current_x        = msg.pose.pose.position.x
        self.current_y        = msg.pose.pose.position.y
        q                     = msg.pose.pose.orientation
        self.current_yaw      = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
        self.current_yaw_rate = float(msg.twist.twist.angular.z)

    def pause_callback(self, msg: Bool):
        if self.is_parking_done:
            return
        self.is_paused = msg.data
        self.get_logger().info('⏸️  Paused' if self.is_paused else '▶️  Resumed')
        if self.is_paused:
            self._brake()

    def parking_succeeded_callback(self, msg: Bool):
        if not msg.data:
            return
        self.is_parking_done = True
        self.is_paused       = True
        self.is_stopping     = False
        self._brake()
        self.get_logger().info('🏁 Parking succeeded. Holding stop.')

    # ── 제어 루프 ─────────────────────────────────────────────────────

    def control_loop(self):
        if self.is_parking_done:
            self._brake()
            return

        if self.is_paused:
            return

        if self.checkpoint_idx >= len(CHECKPOINTS):
            self._brake()
            return

        tx, ty = CHECKPOINTS[self.checkpoint_idx]
        dist   = math.hypot(tx - self.current_x, ty - self.current_y)

        # ── 정지 중 ──
        if self.is_stopping:
            if not self.sent_arrival:
                self._publish_arrived(self.checkpoint_idx)
                self.sent_arrival = True

            elapsed_ns = (self.get_clock().now() - self.stop_start_time).nanoseconds
            elapsed_s  = elapsed_ns / 1e9

            if elapsed_s >= STOP_DURATION:
                self.get_logger().info('✅ Resuming → next checkpoint')
                self.is_stopping     = False
                self.sent_arrival    = False
                self.checkpoint_idx += 1
            else:
                self._brake()
            return

        # ── 체크포인트 도달 ──
        if dist <= ARRIVE_DIST:
            self.get_logger().info(
                f'📍 Checkpoint {self.checkpoint_idx + 1}/{len(CHECKPOINTS)} reached! '
                f'({self.current_x:.3f}, {self.current_y:.3f}) - Stopping {STOP_DURATION}s'
            )
            self.is_stopping     = True
            self.stop_start_time = self.get_clock().now()
            self._brake()
            if not self.sent_arrival:
                self._publish_arrived(self.checkpoint_idx)
                self.sent_arrival = True
            return

        # ── 주행 ──
        self._drive_with_yaw_hold()

    # ── 조향 / 속도 ───────────────────────────────────────────────────

    def _drive_with_yaw_hold(self):
        if self.checkpoint_idx < len(CHECKPOINTS):
            tx, ty = CHECKPOINTS[self.checkpoint_idx]
        else:
            tx, ty = CHECKPOINTS[-1]

        bearing  = math.atan2(ty - self.current_y, tx - self.current_x)
        path_err = self._wrap(bearing    - self.current_yaw)
        yaw_err  = self._wrap(TARGET_YAW - self.current_yaw)
        blended  = 0.7 * path_err + 0.3 * yaw_err

        err_deg  = math.degrees(blended)
        rate_deg = math.degrees(self.current_yaw_rate)
        abs_err  = abs(err_deg)

        if   abs_err < 0.3: gain = 0.0
        elif abs_err < 1.5: gain = -1.1
        elif abs_err < 3.0: gain = -1.5
        else:               gain = -1.8

        target_steer = max(-25.0, min(25.0, gain * err_deg + 0.35 * rate_deg))
        smoothed     = 0.72 * self.prev_steer_deg + 0.28 * target_steer
        delta        = max(-0.6, min(0.6, smoothed - self.prev_steer_deg))
        steer_deg    = self.prev_steer_deg + delta
        self.prev_steer_deg = steer_deg

        if   abs_err > 3.0: speed = 0.06
        elif abs_err > 2.0: speed = 0.08
        elif abs_err > 1.0: speed = 0.10
        else:               speed = DRIVE_SPEED

        self._send({"action": "2", "steerAngle": float(steer_deg)})
        self._send({"action": "1", "speed":      float(speed)})

    def _brake(self):
        self._send({"action": "1", "speed": 0.0})
        self._send({"action": "3", "steerAngle": 0.0})

    def _send(self, payload: dict):
        msg = String()
        msg.data = json.dumps(payload)
        self.cmd_pub.publish(msg)

    def _publish_arrived(self, idx: int):
        self.arrived_bool_pub.publish(Bool(data=True))
        self.arrived_idx_pub.publish(Int32(data=int(idx)))
        self.get_logger().info(f'📢 checkpoint_arrived idx={idx}')

    @staticmethod
    def _wrap(a: float) -> float:
        while a >  math.pi: a -= 2.0 * math.pi
        while a < -math.pi: a += 2.0 * math.pi
        return a

    def destroy_node(self):
        self._brake()
        super().destroy_node()


def main():
    rclpy.init()
    node = SequentialDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
