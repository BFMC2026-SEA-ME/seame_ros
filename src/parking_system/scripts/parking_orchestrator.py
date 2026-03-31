#!/usr/bin/env python3
"""
Parking Orchestrator - 체크포인트 순회 + 우측 하드코딩 주차 통합 제어

WAIT_DETECT 정책:
  - none  → 우측 주차
  - 그 외 → 주차 스킵, DRIVE 복귀

주행 방향: -x 방향 (yaw = -3.139)
"""
import json
import math
from enum import Enum

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String, Bool, Int32

try:
    from nav2_msgs.action import ComputePathToPose
    NAV2_ACTION_AVAILABLE = True
except Exception:
    ComputePathToPose = None
    NAV2_ACTION_AVAILABLE = False


TARGET_YAW  = -3.139  # 좌측(-x) 방향 고정 yaw


class State(Enum):
    DRIVE        = 0
    WAIT_DETECT  = 1
    PARK_IN      = 2
    PARK_OUT     = 3
    MISSION_DONE = 4


class ParkingOrchestrator(Node):
    def __init__(self):
        super().__init__('parking_orchestrator')
        self._init_parameters()
        self._init_slots()

        # 상태
        self.state                   = State.DRIVE
        self.checkpoint_idx          = 0
        self.current_pose            = None
        self.detection_result        = None
        self.parking_slot_idx        = None
        self.checkpoint_reached      = False
        self.parking_cycle_completed = False
        self.last_arrived_idx        = None

        # Phase1 (체크포인트 → 다음 체크포인트 도달 시 즉시 주차)
        self.phase1_target_idx = None
        self.waiting_phase1    = False
        self.phase1_reached    = False

        # 타이머 핸들
        self.park_out_timer   = None
        self._hardcoded_timer = None

        self._init_communication()
        self.timer = self.create_timer(0.5, self.state_machine)
        self.get_logger().info('=== Parking Orchestrator Started ===')

    # ── 파라미터 ────────────────────────────────────────────────────

    def _init_parameters(self):
        params = {
            'frame_id':                 'map',
            'odom_topic':               '/odometry/global',
            'detection_topic':          '/vehicle_detection',
            'checkpoint_arrived_idx_topic': '/checkpoint_arrived_idx',
            'pause_topic':              '/parking/sequential_pause',
            'succeeded_topic':          '/parking/succeeded',
            'command_topic':            '/automobile/command',
            'path_preview_topic':       '/received_global_plan',
            'compute_path_action_name': 'compute_path_to_pose',
            'enable_path_preview':      True,
            'nav_server_wait_timeout':  10.0,
            'phase1_forward_extra_x':   0.60,  # 다음 체크포인트 도달 후 추가 전진할 거리 (m)
            'phase1_forward_speed':     0.10,
            'phase2_ref_right_slot_x':  9.44,
            'phase2_ref_right_slot_y':  0.5655,
            'phase2_ref_right_goal_x':  9.316,
            'phase2_ref_right_goal_y':  0.559,
        }
        for k, v in params.items():
            self.declare_parameter(k, v)

        self.frame            = self.get_parameter('frame_id').value
        self.odom_topic       = self.get_parameter('odom_topic').value
        self.detection_topic = self.get_parameter('detection_topic').value
        self.checkpoint_arrived_idx_topic = self.get_parameter('checkpoint_arrived_idx_topic').value
        self.pause_topic = self.get_parameter('pause_topic').value
        self.succeeded_topic = self.get_parameter('succeeded_topic').value
        self.command_topic = self.get_parameter('command_topic').value
        self.path_preview_topic = self.get_parameter('path_preview_topic').value
        self.compute_path_action_name = self.get_parameter('compute_path_action_name').value
        self.enable_path_preview = bool(self.get_parameter('enable_path_preview').value)
        self.nav_wait_timeout = self.get_parameter('nav_server_wait_timeout').value
        self.phase1_extra_x   = self.get_parameter('phase1_forward_extra_x').value
        self.phase1_speed     = self.get_parameter('phase1_forward_speed').value

        ref_x = self.get_parameter('phase2_ref_right_slot_x').value
        ref_y = self.get_parameter('phase2_ref_right_slot_y').value
        self.phase2_dx = self.get_parameter('phase2_ref_right_goal_x').value - ref_x
        self.phase2_dy = self.get_parameter('phase2_ref_right_goal_y').value - ref_y

    def _init_slots(self):
        checkpoints = [
            4.800, 4.9177, TARGET_YAW,
            4.00,  4.9177, TARGET_YAW,
            3.300, 4.9177, TARGET_YAW,
            2.438, 4.9177, TARGET_YAW,
        ]
        right_slots = [
            4.222, 5.2675, TARGET_YAW,
            3.461, 5.2675, TARGET_YAW,
            2.706, 5.2675, TARGET_YAW,
        ]

        for name, val in [('checkpoints', checkpoints), ('right_slots', right_slots)]:
            self.declare_parameter(name, val)

        self.checkpoints    = self.get_parameter('checkpoints').value
        self.right_slots    = self.get_parameter('right_slots').value
        self.num_checkpoints = len(self.checkpoints) // 3
        self.num_slots       = min(self.num_checkpoints, len(self.right_slots) // 3)

    # ── 통신 ────────────────────────────────────────────────────────

    def _init_communication(self):
        self.create_subscription(Odometry, self.odom_topic,           self.odom_cb,       10)
        self.create_subscription(String, self.detection_topic, self.detect_cb, 10)
        self.create_subscription(Int32, self.checkpoint_arrived_idx_topic, self.checkpoint_cb, 10)

        self.pause_pub = self.create_publisher(Bool, self.pause_topic, 10)
        self.succeeded_pub = self.create_publisher(Bool, self.succeeded_topic, 10)
        self.auto_cmd_pub = self.create_publisher(String, self.command_topic, 10)

        preview_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.path_preview_pub = self.create_publisher(Path, self.path_preview_topic, preview_qos)

        self.compute_path_client = None
        if self.enable_path_preview and NAV2_ACTION_AVAILABLE:
            self.compute_path_client = ActionClient(self, ComputePathToPose, self.compute_path_action_name)
        elif not self.enable_path_preview:
            self.get_logger().info('Path preview disabled by parameter. Using hardcoded parking path.')
        else:
            self.get_logger().warn('nav2_msgs not available. Path preview disabled; using hardcoded parking path.')

    # ── 콜백 ────────────────────────────────────────────────────────

    def odom_cb(self, msg: Odometry):
        self.current_pose = msg.pose.pose

    def detect_cb(self, msg: String):
        self.detection_result = msg.data

    def checkpoint_cb(self, msg: Int32):
        idx = msg.data
        if idx < 0 or idx >= self.num_checkpoints:
            return

        # Phase1 대기 중: 목표 체크포인트 도달 후 추가 전진(약 0.2m) 수행
        if self.waiting_phase1 and self.phase1_target_idx is not None and idx == self.phase1_target_idx:
            if not self.phase1_reached:
                self.phase1_reached = True
                self.waiting_phase1 = False
                self.get_logger().info(
                    f'Phase1 checkpoint reached (idx={idx}) → extra forward {self.phase1_extra_x:.2f}m'
                )
                self._run_phase1_extra_forward()
            return

        # 슬롯 매핑이 없는 체크포인트(예: 마지막 phase1 전용 체크포인트)는 감지 단계로 넘기지 않음
        if idx >= self.num_slots:
            return

        # 중복 수신 방지
        if self.last_arrived_idx == idx:
            return

        self.last_arrived_idx   = idx
        self.checkpoint_idx     = idx
        self.checkpoint_reached = True
        # self.get_logger().info(f'checkpoint_cb: idx={idx} → checkpoint_reached=True')

    # ── 상태머신 ─────────────────────────────────────────────────────

    def state_machine(self):
        if self.state == State.MISSION_DONE:
            return

        if self.state == State.DRIVE:
            if self.checkpoint_reached and self.checkpoint_idx < self.num_slots:
                self.get_logger().info(f'📍 Checkpoint {self.checkpoint_idx} reached → WAIT_DETECT')
                self.state              = State.WAIT_DETECT
                self.detection_result   = None
                self.checkpoint_reached = False

        elif self.state == State.WAIT_DETECT:
            if self.detection_result is not None:
                det = self.detection_result.strip().lower()
                self.get_logger().info(f'🔍 Detection: {det}')

                if det == 'none':
                    self.start_parking()
                else:
                    self.get_logger().info(f'⏭️  Slot occupied ({det}), skipping')
                    self.pause_pub.publish(Bool(data=False))
                    self.state = State.DRIVE

    # ── 주차 시작 / Phase 관리 ───────────────────────────────────────

    def start_parking(self):
        if self.parking_cycle_completed:
            return

        self.get_logger().info('🅿️  Parking IN (right)')
        self.parking_slot_idx = self.checkpoint_idx

        # 다음 체크포인트가 있으면 그 지점까지 이동 후 추가 전진.
        # 다음 체크포인트가 없으면 현재 위치에서 추가 전진 후 주차 실행.
        next_idx = self.parking_slot_idx + 1
        has_next = next_idx < self.num_checkpoints

        if has_next:
            self.phase1_target_idx = next_idx
            self.phase1_reached   = False
            self.pause_pub.publish(Bool(data=False))  # sequential_drive resume
            self.waiting_phase1   = True
            self.state            = State.PARK_IN
            self.get_logger().info(
                f'Phase1: waiting for checkpoint idx={self.phase1_target_idx}'
            )
        else:
            # 마지막 체크포인트 슬롯: sequential을 잠시 멈추고 추가 전진 후 Phase2
            self.phase1_target_idx = self.parking_slot_idx
            self.waiting_phase1   = False
            self.state            = State.PARK_IN
            self.get_logger().info(
                f'Last checkpoint slot: extra forward {self.phase1_extra_x:.2f}m before parking'
            )
            self._run_phase1_extra_forward()

    def _complete_phase1(self):
        self.get_logger().info('✅ Phase1 complete → Phase2 start')
        self.waiting_phase1 = False
        self.phase1_reached = False
        self.pause_pub.publish(Bool(data=True))   # sequential_drive pause
        self.state = State.PARK_IN
        self._request_path_preview_and_park()

    def _run_phase1_extra_forward(self):
        speed = max(0.10, float(self.phase1_speed))
        duration = max(0.0, float(self.phase1_extra_x)) / speed
        self.pause_pub.publish(Bool(data=True))   # sequential_drive pause
        if duration <= 0.0:
            self._complete_phase1()
            return
        # self.get_logger().info(
        #     f'Phase1 extra forward: speed={speed:.2f} m/s, duration={duration:.2f}s'
        # )
        self._run_sequence([
            (0.0, 0.00, 0.1),
            (0.0, speed, duration),
        ], on_complete=self._complete_phase1)

    # ── 경로 미리보기 + 주차 실행 ────────────────────────────────────

    def _request_path_preview_and_park(self):
        x, y   = self._get_pos(self.right_slots, self.parking_slot_idx)
        goal_x = x + self.phase2_dx
        goal_y = y + self.phase2_dy

        if self.current_pose is not None:
            start_x = float(self.current_pose.position.x)
            start_y = float(self.current_pose.position.y)
        else:
            start_x, start_y = float('nan'), float('nan')
            self.get_logger().warn('⚠️  Current pose unavailable. Planner will use Nav2 current robot pose.')

        if self.compute_path_client is None:
            self.get_logger().warn('⚠️  Path preview client unavailable, proceeding with parking')
            self._execute_hardcoded_parking()
            return

        if not self.compute_path_client.wait_for_server(timeout_sec=self.nav_wait_timeout):
            self.get_logger().warn('⚠️  Path planner unavailable, proceeding with parking')
            self._execute_hardcoded_parking()
            return

        preview_goal_yaw = TARGET_YAW

        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = self.frame
        goal.goal.header.stamp    = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = float(goal_x)
        goal.goal.pose.position.y = float(goal_y)
        goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = self._yaw_to_quat(preview_goal_yaw)
        goal.planner_id = ""
        goal.use_start  = False

        # self.get_logger().info(
        #     f'🗺️  Path preview A(current pose)→B: A=({start_x:.3f}, {start_y:.3f}) -> '
        #     f'B=({goal_x:.3f}, {goal_y:.3f}), yaw={preview_goal_yaw:.3f}'
        # )

        future = self.compute_path_client.send_goal_async(goal)
        future.add_done_callback(self._path_goal_response)

    def _path_goal_response(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'❌ Path preview goal response error: {exc}')
            self._execute_hardcoded_parking()
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn('⚠️  Path preview goal rejected')
            self._execute_hardcoded_parking()
            return

        self.get_logger().info('🗺️  Path preview goal accepted')
        goal_handle.get_result_async().add_done_callback(self._path_preview_result)

    def _path_preview_result(self, future):
        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().error(f'❌ Path preview result error: {exc}')
            self._execute_hardcoded_parking()
            return

        status = int(res.status)
        status_name = {
            0: 'UNKNOWN',
            1: 'ACCEPTED',
            2: 'EXECUTING',
            3: 'CANCELING',
            4: 'SUCCEEDED',
            5: 'CANCELED',
            6: 'ABORTED',
        }.get(status, f'CODE_{status}')
        num_poses = len(res.result.path.poses)

        # self.get_logger().info(
        #     f'🗺️  Path preview result: status={status}({status_name}), poses={num_poses}'
        # )

        if status == 4 and num_poses > 0:
            self.path_preview_pub.publish(res.result.path)
            self.get_logger().info('🗺️  Published /received_global_plan')
        else:
            if status == 4:
                self.get_logger().warn('⚠️  Planner succeeded but returned empty path')
            else:
                self.get_logger().warn('⚠️  Path preview not published due to planning failure')
        
        self._execute_hardcoded_parking()

    # ── 주차 시퀀스 ──────────────────────────────────────────────────

    def _execute_hardcoded_parking(self):
        """
        우측 주차 시퀀스
          1. +25.0°, -0.10 m/s, 4.0 s  (우회전 후진)
          2.   0.0°, -0.10 m/s, 2.0 s  (직진 후진)
          3. -25.0°, -0.10 m/s, 4.0 s  (좌회전 후진)
          4.   0.0°, +0.10 m/s, 1.5 s  (전진 정렬)
        """
        # self.get_logger().info('🔧 Executing hardcoded parking sequence')
        self._run_sequence([
            ( 25.0, -0.10, 4.0),
            (  0.0, -0.10, 2.0),
            (-25.0, -0.10, 4.0),
            (  0.0,  0.10, 1.5),
        ], on_complete=self._complete_park_in)

    def _complete_park_in(self):
        self.get_logger().info('✅ Park IN complete! Waiting 3s before park out.')
        self._schedule_once(3.0, self.park_out)

    # ── 출차 시퀀스 ──────────────────────────────────────────────────

    def park_out(self):
        self.get_logger().info('🚗 Parking OUT (right)')
        self.state = State.PARK_OUT
        """
        우측 출차 시퀀스
          1.   0.0°,  0.00 m/s, 2.0 s  (대기)
          2.   0.0°, -0.10 m/s, 1.5 s  (직진 후진)
          3. -25.0°, +0.10 m/s, 4.0 s  (좌회전 전진)
          4.   0.0°, +0.10 m/s, 2.0 s  (직진)
          5. +25.0°, +0.10 m/s, yaw≈TARGET_YAW 될 때까지 최대 8s (정렬)
        """
        self._run_sequence([
            (  0.0,  0.00, 2.0),
            (  0.0, -0.10, 1.5),
            (-25.0,  0.10, 4.0),
            (  0.0,  0.10, 2.0),
        ], on_complete=lambda: self._run_until_yaw(25.0, 0.10, TARGET_YAW, self._complete_park_out))

    def _complete_park_out(self):
        self.get_logger().info('✅ Park OUT complete!')
        if not self.parking_cycle_completed:
            self.parking_cycle_completed = True
            self.get_logger().info('🏁 Mission complete!')
            # Park out 종료 후에는 sequential을 재개하지 않고 정지 상태 유지
            self.pause_pub.publish(Bool(data=True))
            self.succeeded_pub.publish(Bool(data=True))
            self._reset_parking_state()
            self.state = State.MISSION_DONE
        else:
            self._reset_parking_state()
            self.state = State.DRIVE

    def _reset_parking_state(self):
        self.parking_slot_idx  = None
        self.phase1_target_idx = None
        self.waiting_phase1    = False
        self.phase1_reached    = False

    # ── 제어 유틸리티 ────────────────────────────────────────────────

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
                    target_yaw - self._quat_to_yaw(self.current_pose.orientation.z,
                                                   self.current_pose.orientation.w))
                reached = abs(yaw_err) <= tol
            if reached or elapsed >= max_sec:
                self._cancel_timer()
                self._brake()
                if on_complete:
                    on_complete()
        self._hardcoded_timer = self.create_timer(0.05, _cb)

    def _set_steer(self, deg): self._publish_cmd({"action": "2", "steerAngle": float(deg)})
    def _set_speed(self, spd): self._publish_cmd({"action": "1", "speed":      float(spd)})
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

    # ── 정적 유틸 ────────────────────────────────────────────────────

    @staticmethod
    def _get_pos(arr, idx):    return arr[idx * 3], arr[idx * 3 + 1]

    @staticmethod
    def _yaw_to_quat(yaw):     return math.sin(yaw / 2), math.cos(yaw / 2)

    @staticmethod
    def _quat_to_yaw(qz, qw): return math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)

    @staticmethod
    def _normalize_angle(a):
        while a >  math.pi: a -= 2.0 * math.pi
        while a < -math.pi: a += 2.0 * math.pi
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


if __name__ == '__main__':
    main()
