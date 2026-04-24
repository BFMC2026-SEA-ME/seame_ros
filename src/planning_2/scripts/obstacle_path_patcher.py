#!/usr/bin/env python3
# coding: utf-8

import copy
import math
import time
from typing import List, Optional, Sequence, Tuple
import bisect

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from seame_msgs.msg import ObstacleState
from std_msgs.msg import Bool

from local_path_planner.geometry_utils import build_arc_length, compute_path_yaws


Point2D = Tuple[float, float]
NS_PER_SEC = int(1e9)


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * NS_PER_SEC + int(stamp.nanosec)


def smootherstep01(x: float) -> float:
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    return x * x * x * (x * (x * 6.0 - 15.0) + 10.0)


def path_uid_from_points(points: Sequence[Point2D]) -> int:
    sig = 1469598103934665603
    prime = 1099511628211
    sig ^= int(len(points))
    sig *= prime
    for x, y in points:
        qx = int(round(float(x) * 1000.0))
        qy = int(round(float(y) * 1000.0))
        sig ^= qx & 0xFFFFFFFFFFFFFFFF
        sig *= prime
        sig ^= qy & 0xFFFFFFFFFFFFFFFF
        sig *= prime
    return sig & 0xFFFFFFFF


class ObstaclePathPatcher(Node):
    def __init__(self):
        super().__init__("obstacle_path_patcher")

        self.declare_parameter("base_path_topic", "/global_path")
        self.declare_parameter("pose_topic", "/global_pose")
        self.declare_parameter("locked_obstacle_topic", "/planning/locked_obstacle_state")
        self.declare_parameter("patch_path_topic", "/planning/patch_path")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("patch_obstacle_timeout_sec", 0.60)
        self.declare_parameter("patch_target_offset_m", 0.34)
        self.declare_parameter("patch_entry_ramp_m", 0.20)
        self.declare_parameter("patch_return_ramp_m", 0.20)
        self.declare_parameter("patch_front_clear_m", 0.35)
        self.declare_parameter("patch_rear_clear_m", 0.25)
        self.declare_parameter("patch_default_obstacle_length_m", 0.40)
        self.declare_parameter("patch_ego_length_m", 0.37)
        self.declare_parameter("patch_min_obstacle_ahead_m", 0.12)
        self.declare_parameter("patch_backtrack_allow_m", 0.20)
        self.declare_parameter("patch_completion_margin_m", 0.20)
        self.declare_parameter("patch_min_window_m", 0.80)
        self.declare_parameter("patch_max_obstacle_ahead_m", 4.50)
        self.declare_parameter("patch_force_left_for_blocking", True)
        self.declare_parameter("patch_min_hold_sec", 8.0)
        self.declare_parameter("patch_lock_loss_hold_sec", 1.0)
        self.declare_parameter("patch_clear_confirm_sec", 0.8)
        self.declare_parameter("patch_max_lifetime_sec", 12.0)
        self.declare_parameter("in_lane_change_zone_topic", "/in_lane_change_zone")
        self.declare_parameter("stop_outside_zone_enabled", False)
        self.declare_parameter("stop_outside_zone_margin_m", 0.30)

        gp = lambda name: self.get_parameter(name).value
        self.base_path_topic = str(gp("base_path_topic"))
        self.pose_topic = str(gp("pose_topic"))
        self.locked_obstacle_topic = str(gp("locked_obstacle_topic"))
        self.patch_path_topic = str(gp("patch_path_topic"))
        self.publish_rate_hz = max(1.0, float(gp("publish_rate_hz")))
        self.patch_obstacle_timeout_sec = max(0.0, float(gp("patch_obstacle_timeout_sec")))
        self.patch_target_offset_m = max(0.0, float(gp("patch_target_offset_m")))
        self.patch_entry_ramp_m = max(0.0, float(gp("patch_entry_ramp_m")))
        self.patch_return_ramp_m = max(0.0, float(gp("patch_return_ramp_m")))
        self.patch_front_clear_m = max(0.0, float(gp("patch_front_clear_m")))
        self.patch_rear_clear_m = max(0.0, float(gp("patch_rear_clear_m")))
        self.patch_default_obstacle_length_m = max(
            0.05, float(gp("patch_default_obstacle_length_m"))
        )
        self.patch_ego_length_m = max(0.05, float(gp("patch_ego_length_m")))
        self.patch_min_obstacle_ahead_m = max(
            0.0, float(gp("patch_min_obstacle_ahead_m"))
        )
        self.patch_backtrack_allow_m = max(0.0, float(gp("patch_backtrack_allow_m")))
        self.patch_completion_margin_m = max(
            0.0, float(gp("patch_completion_margin_m"))
        )
        self.patch_min_window_m = max(0.0, float(gp("patch_min_window_m")))
        self.patch_max_obstacle_ahead_m = max(
            0.0, float(gp("patch_max_obstacle_ahead_m"))
        )
        self.patch_force_left_for_blocking = bool(gp("patch_force_left_for_blocking"))
        self.patch_min_hold_sec = max(0.0, float(gp("patch_min_hold_sec")))
        self.patch_lock_loss_hold_sec = max(
            0.0, float(gp("patch_lock_loss_hold_sec"))
        )
        self.patch_clear_confirm_sec = max(0.0, float(gp("patch_clear_confirm_sec")))
        self.patch_max_lifetime_sec = max(0.0, float(gp("patch_max_lifetime_sec")))
        self.in_lane_change_zone_topic = str(gp("in_lane_change_zone_topic"))
        self.stop_outside_zone_enabled = bool(gp("stop_outside_zone_enabled"))
        self.stop_outside_zone_margin_m = max(0.0, float(gp("stop_outside_zone_margin_m")))

        self._base_path_msg: Optional[Path] = None
        self._base_points: List[Point2D] = []
        self._base_s: List[float] = []
        self._base_path_uid: int = 0
        self._last_base_frame_id = "map"
        self._latest_pose: Optional[PoseStamped] = None
        self._latest_locked_obstacle: Optional[ObstacleState] = None
        self._last_locked_obstacle_received_ns = 0

        self._patch_active = False
        self._patch_path_cache: Optional[Path] = None
        self._patch_base_path_uid = 0
        self._patch_track_id = -1
        self._patch_start_idx = 0
        self._patch_end_idx = 0
        self._patch_end_s = 0.0
        self._patch_last_shift_sign = 1.0
        self._patch_last_d_obs = math.nan
        self._patch_last_force_left_applied = False
        self._patch_applied_ns = 0
        self._patch_last_lock_valid_ns = 0
        self._patch_clear_pending = False
        self._patch_clear_candidate_ns = 0
        self._patch_clear_reason = ""
        self._inactive_state_published = False
        self._in_lane_change_zone = False
        self._stop_path_cache: Optional[Path] = None
        self._last_stop_valid_ns = 0

        # patch_path 생성 가속용 템플릿/캐시. copy.deepcopy + 4000회 attribute 루프를
        # 제거해 patch 생성을 100~350ms → 5~15ms 수준으로 단축. 템플릿은 base_path
        # (uid)가 바뀌면 재빌드되고, 평소엔 이전 patch 자국만 원복 + 새 window만
        # in-place overwrite한다. Publish 후 msg를 수정해도 rclpy가 이미 직렬화 완료.
        self._patch_msg_template: Optional[Path] = None
        self._patch_yaws_template: List[float] = []
        self._patch_template_base_uid: int = -1
        self._prev_patched_range: Optional[Tuple[int, int]] = None

        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        msg_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(Path, self.base_path_topic, self._base_path_cb, path_qos)
        self.create_subscription(PoseStamped, self.pose_topic, self._pose_cb, 20)
        self.create_subscription(
            ObstacleState,
            self.locked_obstacle_topic,
            self._locked_obstacle_cb,
            msg_qos,
        )
        if self.stop_outside_zone_enabled and self.in_lane_change_zone_topic:
            self.create_subscription(
                Bool,
                self.in_lane_change_zone_topic,
                self._in_lane_change_zone_cb,
                10,
            )
        self.patch_path_pub = self.create_publisher(Path, self.patch_path_topic, path_qos)

        self.timer = self.create_timer(
            1.0 / self.publish_rate_hz,
            self._timer_cb,
        )

        self.get_logger().info(
            "ObstaclePathPatcher started. "
            f"base_path={self.base_path_topic} pose={self.pose_topic} "
            f"locked_obstacle={self.locked_obstacle_topic} patch_path={self.patch_path_topic}"
        )

    def _base_path_cb(self, msg: Path):
        if not msg or len(msg.poses) < 2:
            self._base_path_msg = None
            self._base_points = []
            self._base_s = []
            self._base_path_uid = 0
            return

        self._base_path_msg = copy.deepcopy(msg)
        self._base_points = [
            (float(ps.pose.position.x), float(ps.pose.position.y)) for ps in msg.poses
        ]
        self._base_s = build_arc_length(self._base_points)
        self._base_path_uid = path_uid_from_points(self._base_points)
        self._last_base_frame_id = msg.header.frame_id or self._last_base_frame_id

    def _pose_cb(self, msg: PoseStamped):
        self._latest_pose = msg

    def _locked_obstacle_cb(self, msg: ObstacleState):
        self._latest_locked_obstacle = msg
        self._last_locked_obstacle_received_ns = self.get_clock().now().nanoseconds
        # Event-driven patch trigger: active obstacle (track_id >= 0)이 처음 들어오면
        # 20Hz timer 대기(최대 50ms) 없이 즉시 patch 계산+발행. locked_obstacle_state는
        # obstacle_roi_filter가 상태 전환 시 event로 발행하므로 여기서 즉시 반응해야
        # 지연이 50ms → ~0ms로 줄어듦. 이미 patch active면 timer가 이어서 관리.
        if self._patch_active:
            return
        try:
            if int(msg.track_id) < 0:
                return
        except Exception:
            return
        now_ns = self.get_clock().now().nanoseconds
        self._update_patch_state(now_ns)
        if self._patch_active and self._patch_path_cache is not None:
            self._publish_active_patch()
            self._inactive_state_published = False

    def _in_lane_change_zone_cb(self, msg: Bool):
        self._in_lane_change_zone = bool(msg.data)

    def _timer_cb(self):
        now_ns = self.get_clock().now().nanoseconds
        self._update_patch_state(now_ns)

        if self._patch_active and self._patch_path_cache is not None:
            self._publish_active_patch()
            self._inactive_state_published = False
            return

        # zone 밖에서 장애물이 감지됐을 때 → stop path 발행 (차선 변경 없이 정지).
        # stop_candidate=True(=장애물이 car_stop_s_max_m 이내 근접)일 때만 발동.
        # blocking_candidate 전체(더 먼 거리 포함)로 게이팅하면 stop이 너무 멀리서 걸린다.
        stop_valid = (
            self.stop_outside_zone_enabled
            and not self._in_lane_change_zone
            and self._locked_obstacle_patchable(now_ns)
            and self._latest_locked_obstacle is not None
            and bool(self._latest_locked_obstacle.stop_candidate)
        )

        if stop_valid:
            self._last_stop_valid_ns = now_ns
            stop_path = self._build_stop_path()
            if stop_path is not None:
                self._stop_path_cache = stop_path

        # Stop Path에 대한 Hold 로직 (신호가 튀어도 즉시 급출발 방지)
        held_stop_sec = float(now_ns - self._last_stop_valid_ns) * 1e-9
        if held_stop_sec < self.patch_lock_loss_hold_sec and self._stop_path_cache is not None:
            self._publish_stop_path(self._stop_path_cache)
            self._inactive_state_published = False
            return
        else:
            self._stop_path_cache = None

        if not self._inactive_state_published:
            self._publish_empty_patch()
            self._inactive_state_published = True

    def _update_patch_state(self, now_ns: int) -> None:
        if self._patch_active:
            self._update_active_patch_state(now_ns)
            if self._patch_active:
                return

        # 각 early-return 이유를 throttled log로 노출해 "왜 patch가 안 붙는지" 진단 가능하게.
        if not self._base_ready():
            self.get_logger().info(
                "patch skip: base_path not ready",
                throttle_duration_sec=1.0,
            )
            return
        if self._latest_pose is None:
            self.get_logger().info(
                "patch skip: no pose yet",
                throttle_duration_sec=1.0,
            )
            return
        if not self._locked_obstacle_patchable(now_ns):
            tid = -1
            if self._latest_locked_obstacle is not None:
                try:
                    tid = int(self._latest_locked_obstacle.track_id)
                except Exception:
                    tid = -1
            age_ms = (
                (now_ns - self._last_locked_obstacle_received_ns) * 1e-6
                if self._last_locked_obstacle_received_ns > 0
                else -1.0
            )
            self.get_logger().info(
                (
                    "patch skip: locked_obstacle not patchable "
                    f"(have_msg={self._latest_locked_obstacle is not None} "
                    f"track_id={tid} age_ms={age_ms:.0f} "
                    f"timeout_sec={self.patch_obstacle_timeout_sec:.2f})"
                ),
                throttle_duration_sec=1.0,
            )
            return
        # zone 밖이면 shift patch 미활성화 — stop path는 _timer_cb에서 처리
        if self.stop_outside_zone_enabled and not self._in_lane_change_zone:
            self.get_logger().info(
                (
                    "patch skip: outside lane_change_zone "
                    f"(in_zone={self._in_lane_change_zone} "
                    f"stop_outside_enabled={self.stop_outside_zone_enabled}) "
                    "→ stop_path 경로로 폴백"
                ),
                throttle_duration_sec=1.0,
            )
            return

        ego_idx = self._nearest_path_index_from_pose()
        if ego_idx is None:
            self.get_logger().info(
                "patch skip: _nearest_path_index_from_pose None",
                throttle_duration_sec=1.0,
            )
            return
        ego_s = float(self._base_s[ego_idx])

        built = self._build_patched_path(ego_idx, ego_s, now_ns)
        if built is None:
            self.get_logger().info(
                f"patch skip: _build_patched_path None (ego_idx={ego_idx} ego_s={ego_s:.2f})",
                throttle_duration_sec=1.0,
            )
            return

        patch_path, meta = built
        self._patch_active = True
        self._patch_path_cache = patch_path
        self._patch_base_path_uid = self._base_path_uid
        self._patch_track_id = int(meta["track_id"])
        self._patch_start_idx = int(meta["start_idx"])
        self._patch_end_idx = int(meta["end_idx"])
        self._patch_end_s = float(meta["end_s"])
        self._patch_last_shift_sign = float(meta["shift_sign"])
        self._patch_last_d_obs = float(meta["d_obs"])
        self._patch_last_force_left_applied = bool(meta["force_left_applied"])
        self._patch_applied_ns = int(now_ns)
        self._patch_last_lock_valid_ns = int(now_ns)
        self._patch_clear_pending = False
        self._patch_clear_candidate_ns = 0
        self._patch_clear_reason = ""

        self.get_logger().info(
            "Patch activated: "
            f"track_id={self._patch_track_id} "
            f"idx=[{self._patch_start_idx},{self._patch_end_idx}] "
            f"offset={self.patch_target_offset_m * self._patch_last_shift_sign:.3f} "
            f"end_s={self._patch_end_s:.2f} d_obs={self._patch_last_d_obs:.3f} "
            f"force_left_for_blocking={self._patch_last_force_left_applied}"
        )

    def _update_active_patch_state(self, now_ns: int) -> None:
        held_sec = 0.0
        if self._patch_applied_ns > 0 and now_ns > self._patch_applied_ns:
            held_sec = float(now_ns - self._patch_applied_ns) * 1e-9

        min_hold_elapsed = (
            self.patch_min_hold_sec <= 0.0 or held_sec >= self.patch_min_hold_sec
        )
        max_lifetime_elapsed = (
            self.patch_max_lifetime_sec > 0.0
            and held_sec >= self.patch_max_lifetime_sec
        )
        if max_lifetime_elapsed:
            self._clear_active_patch("max_lifetime", now_ns)
            return

        if not self._base_ready() or self._latest_pose is None:
            clear_reason = self._resolve_clear_candidate(
                "reference_missing",
                min_hold_elapsed=min_hold_elapsed,
                now_ns=now_ns,
            )
            if clear_reason is not None:
                self._clear_active_patch(clear_reason, now_ns)
            return

        ego_idx = self._nearest_path_index_from_pose()
        if ego_idx is None:
            clear_reason = self._resolve_clear_candidate(
                "pose_projection_failed",
                min_hold_elapsed=min_hold_elapsed,
                now_ns=now_ns,
            )
            if clear_reason is not None:
                self._clear_active_patch(clear_reason, now_ns)
            return
        ego_s = float(self._base_s[ego_idx])

        lock_valid_now = self._locked_obstacle_patchable(now_ns)
        if lock_valid_now:
            self._patch_last_lock_valid_ns = now_ns

        base_path_changed = self._patch_base_path_uid != self._base_path_uid
        patch_completed = ego_s > (
            self._patch_end_s + max(0.0, self.patch_completion_margin_m)
        )

        lock_loss_elapsed = False
        if not lock_valid_now:
            lock_ref_ns = (
                self._patch_last_lock_valid_ns
                if self._patch_last_lock_valid_ns > 0
                else self._patch_applied_ns
            )
            if lock_ref_ns <= 0:
                lock_loss_elapsed = True
            else:
                loss_sec = float(now_ns - lock_ref_ns) * 1e-9
                lock_loss_elapsed = loss_sec >= self.patch_lock_loss_hold_sec

        candidate_reason = None
        if base_path_changed:
            candidate_reason = "base_path_changed"
        elif patch_completed:
            candidate_reason = "patch_completed"
        elif lock_loss_elapsed:
            candidate_reason = "lock_lost"

        clear_reason = self._resolve_clear_candidate(
            candidate_reason,
            min_hold_elapsed=min_hold_elapsed,
            now_ns=now_ns,
        )
        if clear_reason is not None:
            self._clear_active_patch(clear_reason, now_ns)

    def _resolve_clear_candidate(
        self,
        candidate_reason: Optional[str],
        *,
        min_hold_elapsed: bool,
        now_ns: int,
    ) -> Optional[str]:
        if candidate_reason is None or not min_hold_elapsed:
            self._patch_clear_pending = False
            self._patch_clear_candidate_ns = 0
            self._patch_clear_reason = ""
            return None

        if self.patch_clear_confirm_sec <= 0.0:
            return candidate_reason

        if (
            not self._patch_clear_pending
            or self._patch_clear_reason != candidate_reason
        ):
            self._patch_clear_pending = True
            self._patch_clear_candidate_ns = now_ns
            self._patch_clear_reason = candidate_reason

        confirm_ns = int(round(self.patch_clear_confirm_sec * 1e9))
        if (now_ns - self._patch_clear_candidate_ns) >= confirm_ns:
            return self._patch_clear_reason or candidate_reason
        return None

    def _clear_active_patch(self, reason: str, now_ns: int) -> None:
        if not self._patch_active:
            self._patch_clear_pending = False
            self._patch_clear_candidate_ns = 0
            self._patch_clear_reason = ""
            return

        held_sec = 0.0
        if self._patch_applied_ns > 0 and now_ns > self._patch_applied_ns:
            held_sec = float(now_ns - self._patch_applied_ns) * 1e-9

        self._patch_active = False
        self._patch_path_cache = None
        self._patch_base_path_uid = 0
        self._patch_track_id = -1
        self._patch_start_idx = 0
        self._patch_end_idx = 0
        self._patch_end_s = 0.0
        self._patch_last_shift_sign = 1.0
        self._patch_last_d_obs = math.nan
        self._patch_last_force_left_applied = False
        self._patch_applied_ns = 0
        self._patch_last_lock_valid_ns = 0
        self._patch_clear_pending = False
        self._patch_clear_candidate_ns = 0
        self._patch_clear_reason = ""

        self.get_logger().info(
            f"Patch cleared: reason={reason} held={held_sec:.2f}s"
        )

    def _build_patched_path(
        self, ego_idx: int, ego_s: float, now_ns: int
    ) -> Optional[Tuple[Path, dict]]:
        if not self._base_ready() or not self._locked_obstacle_patchable(now_ns):
            return None

        obs = self._latest_locked_obstacle
        if obs is None:
            return None

        obs_idx = None
        try:
            s_obs_msg = float(obs.s_obs)
        except Exception:
            s_obs_msg = math.nan
        if math.isfinite(s_obs_msg) and s_obs_msg >= 0.0:
            obs_idx = self._index_from_path_s(s_obs_msg, ego_idx)

        if obs_idx is None:
            try:
                x_local = float(obs.x_local)
                y_local = float(obs.y_local)
            except Exception:
                x_local = math.nan
                y_local = math.nan
            if math.isfinite(x_local) and math.isfinite(y_local):
                obs_idx = self._find_nearest_index_by_xy_forward(x_local, y_local, ego_idx)

        if obs_idx is None or obs_idx >= len(self._base_points):
            return None

        obs_s = float(self._base_s[obs_idx])
        s_ahead = obs_s - ego_s
        if s_ahead < -max(0.0, self.patch_backtrack_allow_m):
            return None
        if s_ahead < self.patch_min_obstacle_ahead_m:
            return None
        if self.patch_max_obstacle_ahead_m > 0.0 and s_ahead > self.patch_max_obstacle_ahead_m:
            return None

        try:
            obs_len = float(obs.length_est)
        except Exception:
            obs_len = math.nan
        if not math.isfinite(obs_len) or obs_len < 0.05:
            obs_len = self.patch_default_obstacle_length_m

        front_extent = max(
            0.05,
            self.patch_front_clear_m + 0.5 * obs_len + 0.5 * self.patch_ego_length_m,
        )
        rear_extent = max(
            0.05,
            self.patch_rear_clear_m + 0.5 * obs_len + 0.5 * self.patch_ego_length_m,
        )

        start_s_target = max(ego_s, obs_s - rear_extent)
        end_s_target = obs_s + front_extent

        start_idx = self._index_from_path_s(start_s_target, ego_idx)
        if start_idx is None:
            start_idx = ego_idx
        end_idx = self._index_from_path_s(end_s_target, start_idx)
        if end_idx is None:
            end_idx = min(len(self._base_points) - 1, obs_idx + 1)
        if end_idx <= start_idx + 1:
            return None

        start_s = float(self._base_s[start_idx])
        if (float(self._base_s[end_idx]) - start_s) < self.patch_min_window_m:
            end_min_s = start_s + self.patch_min_window_m
            end_idx_min = self._index_from_path_s(end_min_s, end_idx)
            if end_idx_min is not None:
                end_idx = max(end_idx, end_idx_min)
            else:
                end_idx = len(self._base_points) - 1
            if end_idx <= start_idx + 1:
                return None

        try:
            d_obs = float(obs.d_obs)
        except Exception:
            d_obs = math.nan
        if not math.isfinite(d_obs) or abs(d_obs) < 1e-3:
            normal = self._tangent_normal_at_index(obs_idx)
            if normal is None:
                return None
            try:
                x_local = float(obs.x_local)
                y_local = float(obs.y_local)
            except Exception:
                return None
            px, py = self._base_points[obs_idx]
            vx = x_local - px
            vy = y_local - py
            d_obs = vx * normal[0] + vy * normal[1]

        shift_sign = -1.0 if d_obs >= 0.0 else 1.0
        force_left_applied = False
        if self.patch_force_left_for_blocking and bool(obs.blocking_candidate):
            shift_sign = 1.0
            force_left_applied = True
        target_offset = shift_sign * max(0.01, self.patch_target_offset_m)

        # Option A: patch msg를 template에 in-place 수정. copy.deepcopy + 4000회
        # attribute 루프 제거로 수백 ms 절감. 상세: 0421_research/
        # patch_path_full_path_republish_bottleneck.md
        if not self._ensure_patch_template():
            return None
        msg = self._patch_msg_template

        total_len = max(1e-6, float(self._base_s[end_idx]) - start_s)
        entry_len = min(max(0.01, self.patch_entry_ramp_m), 0.5 * total_len)
        return_len = min(max(0.01, self.patch_return_ramp_m), 0.5 * total_len)

        t_build_start = time.monotonic()

        # (A) 이전 patch 자국 원복 (template을 base와 동기화).
        #     처음 호출이거나 prev_range가 None이면 no-op.
        if self._prev_patched_range is not None:
            prev_start, prev_end = self._prev_patched_range
            prev_end = min(prev_end, len(self._base_points) - 1)
            prev_start = max(0, prev_start)
            for i in range(prev_start, prev_end + 1):
                ps = msg.poses[i]
                bx, by = self._base_points[i]
                ps.pose.position.x = float(bx)
                ps.pose.position.y = float(by)
                yaw = (
                    self._patch_yaws_template[i]
                    if i < len(self._patch_yaws_template)
                    else 0.0
                )
                ps.pose.orientation.z = math.sin(0.5 * yaw)
                ps.pose.orientation.w = math.cos(0.5 * yaw)

        # (B) 이번 patch window만 shift 반영 (수정 범위 ~20-80 points).
        #     yaw는 base yaw 유지 — offset이 작아 yaw 변화 무시 가능 수준이고,
        #     재계산하면 window마다 추가 atan2가 들어가 비용 증가.
        for i in range(start_idx, end_idx + 1):
            normal = self._tangent_normal_at_index(i)
            if normal is None:
                continue
            s_rel = float(self._base_s[i]) - start_s
            weight = 1.0
            if s_rel < entry_len:
                weight = smootherstep01(s_rel / entry_len)
            elif s_rel > (total_len - return_len):
                weight = smootherstep01((total_len - s_rel) / return_len)
            offset = target_offset * weight
            bx, by = self._base_points[i]
            new_x = bx + normal[0] * offset
            new_y = by + normal[1] * offset
            ps = msg.poses[i]
            ps.pose.position.x = float(new_x)
            ps.pose.position.y = float(new_y)

        self._prev_patched_range = (int(start_idx), int(end_idx))
        patch_path = msg

        build_ms = (time.monotonic() - t_build_start) * 1e3
        self.get_logger().info(
            f"patch build: {build_ms:.1f}ms "
            f"(window={end_idx - start_idx + 1}/{len(self._base_points)})",
            throttle_duration_sec=1.0,
        )
        meta = {
            "track_id": int(obs.track_id),
            "start_idx": int(start_idx),
            "end_idx": int(end_idx),
            "end_s": float(self._base_s[end_idx]),
            "shift_sign": float(shift_sign),
            "d_obs": float(d_obs),
            "force_left_applied": bool(force_left_applied),
        }
        return patch_path, meta

    def _ensure_patch_template(self) -> bool:
        """
        patch msg 템플릿을 base_path와 동기 유지. base_path(uid)가 바뀌지
        않았으면 기존 템플릿 재사용해 copy.deepcopy 비용 제거.
        Returns True if 템플릿 사용 가능, False면 base 미준비.
        """
        if not self._base_ready() or self._base_path_msg is None:
            return False
        if (
            self._patch_msg_template is not None
            and self._patch_template_base_uid == self._base_path_uid
            and len(self._patch_msg_template.poses) == len(self._base_points)
        ):
            return True
        # base 교체됨 → 템플릿 재빌드
        self._patch_msg_template = self._make_path_from_points(self._base_points)
        self._patch_yaws_template = list(compute_path_yaws(self._base_points))
        self._patch_template_base_uid = int(self._base_path_uid)
        self._prev_patched_range = None  # 새 base면 이전 자국 의미 없음
        return True

    def _publish_active_patch(self) -> None:
        if self._patch_path_cache is None:
            return
        now_msg = self.get_clock().now().to_msg()
        msg = self._patch_path_cache          # 참조만 가져옴
        msg.header.stamp = now_msg
        # per-pose header.stamp는 global_planning의 publish_control_path_now가
        # 다시 덮어쓰므로 여기서 4000번 루프할 필요 없음. frame_id는 템플릿
        # 생성 시점에 설정됨. Option A 최적화의 일부.
        self.patch_path_pub.publish(msg)

    def _build_stop_path(self) -> Optional[Path]:
        """장애물 앞에서 경로를 끊어 정지 유도하는 path를 반환한다."""
        if not self._base_ready() or self._latest_pose is None:
            return None
        obs = self._latest_locked_obstacle
        if obs is None:
            return None
        ego_idx = self._nearest_path_index_from_pose()
        if ego_idx is None:
            return None
        ego_s = float(self._base_s[ego_idx])
        try:
            s_obs = float(obs.s_obs)
        except Exception:
            s_obs = math.nan

        if not math.isfinite(s_obs):
            return None

        stop_s = s_obs - self.stop_outside_zone_margin_m
        if stop_s <= ego_s:
            # 이미 장애물에 너무 가깝거나 거리 역전 발생 → 내 차량 바로 앞(ego_idx+1)에서 잘라 제자리 정지 유도
            stop_idx = min(ego_idx + 1, len(self._base_points) - 1)
        else:
            stop_idx = self._index_from_path_s(stop_s, ego_idx)

        # 인덱스 해상도 문제로 못 찾았거나 역전된 경우 강제 안전망
        if stop_idx is None or stop_idx <= ego_idx:
            stop_idx = min(ego_idx + 1, len(self._base_points) - 1)

        pts = self._base_points[ego_idx : stop_idx + 1]
        if len(pts) < 2:
            if stop_idx + 1 < len(self._base_points):
                pts = self._base_points[ego_idx : stop_idx + 2]
            else:
                return None
        return self._make_path_from_points(pts)

    def _make_path_from_points(self, points: List[Point2D]) -> Path:
        """기본 path msg 포맷으로 points를 변환한다."""
        frame_id = (
            self._base_path_msg.header.frame_id
            if self._base_path_msg is not None and self._base_path_msg.header.frame_id
            else (self._last_base_frame_id or "map")
        )
        msg = Path()
        msg.header.frame_id = frame_id
        yaws = compute_path_yaws(points)
        for i, (x, y) in enumerate(points):
            ps = PoseStamped()
            ps.header.frame_id = frame_id
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            yaw = yaws[i] if i < len(yaws) else 0.0
            ps.pose.orientation.z = math.sin(0.5 * yaw)
            ps.pose.orientation.w = math.cos(0.5 * yaw)
            msg.poses.append(ps)
        return msg

    def _publish_stop_path(self, path: Path) -> None:
        now_msg = self.get_clock().now().to_msg()
        path.header.stamp = now_msg
        for ps in path.poses:
            ps.header.stamp = now_msg
        self.patch_path_pub.publish(path)

    def _publish_empty_patch(self) -> None:
        msg = Path()
        msg.header.frame_id = self._last_base_frame_id or "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        self.patch_path_pub.publish(msg)

    def _base_ready(self) -> bool:
        return (
            self._base_path_msg is not None
            and len(self._base_points) >= 2
            and len(self._base_s) == len(self._base_points)
        )

    def _locked_obstacle_patchable(self, now_ns: int) -> bool:
        obs = self._latest_locked_obstacle
        if obs is None:
            return False
        # track_id < 0 은 "감지 없음" 신호
        if int(obs.track_id) < 0:
            return False

        ref_ns = int(self._last_locked_obstacle_received_ns)
        header_ns = stamp_to_ns(obs.header.stamp)
        if header_ns > 0:
            ref_ns = header_ns
        if ref_ns <= 0:
            return False
        if self.patch_obstacle_timeout_sec > 0.0:
            timeout_ns = int(round(self.patch_obstacle_timeout_sec * 1e9))
            if (now_ns - ref_ns) > timeout_ns:
                return False
        return True

    def _nearest_path_index_from_pose(self) -> Optional[int]:
        if not self._base_ready() or self._latest_pose is None:
            return None
        px = float(self._latest_pose.pose.position.x)
        py = float(self._latest_pose.pose.position.y)
        pts = self._base_points
        n = len(pts)
        seed = self._last_ego_idx if hasattr(self, '_last_ego_idx') and self._last_ego_idx else 0
        window = 50
        start = max(0, seed - window)
        end = min(n - 1, seed + window)
        best_idx, best_d2 = None, None
        for i in range(start, end + 1):
            x, y = pts[i]
            d2 = (x - px) ** 2 + (y - py) ** 2
            if best_d2 is None or d2 < best_d2:
                best_d2, best_idx = d2, i
        # 경계에 걸렸으면 전체 재탐색
        if best_idx in (start, end):
            for i in range(n):
                x, y = pts[i]
                d2 = (x - px) ** 2 + (y - py) ** 2
                if best_d2 is None or d2 < best_d2:
                    best_d2, best_idx = d2, i
        self._last_ego_idx = best_idx
        return best_idx

    def _find_nearest_index_by_xy_forward(
        self, x: float, y: float, min_index: int
    ) -> Optional[int]:
        if not self._base_ready():
            return None
        begin = max(0, min(int(min_index), len(self._base_points) - 1))
        best_idx = None
        best_d2 = None
        for i in range(begin, len(self._base_points)):
            px, py = self._base_points[i]
            d2 = (px - x) ** 2 + (py - y) ** 2
            if best_d2 is None or d2 < best_d2:
                best_d2 = d2
                best_idx = i
        return best_idx

    def _index_from_path_s(self, target_s: float, min_index: int) -> Optional[int]:
        if not self._base_ready() or not math.isfinite(target_s) or target_s < 0.0:
            return None
        begin = max(0, min(int(min_index), len(self._base_s) - 1))
        # bisect_left: target_s 이상인 첫 인덱스
        idx = bisect.bisect_left(self._base_s, target_s, begin)
        n = len(self._base_s)
        if idx >= n:
            return n - 1
        if idx == begin:
            return begin
        # 인접 두 개 중 더 가까운 쪽 선택
        if abs(self._base_s[idx] - target_s) <= abs(self._base_s[idx - 1] - target_s):
            return idx
        return idx - 1

    def _tangent_normal_at_index(self, idx: int) -> Optional[Tuple[float, float]]:
        if not self._base_ready():
            return None
        if idx < 0 or idx >= len(self._base_points):
            return None
        if len(self._base_points) < 2:
            return None
        if idx == 0:
            i0, i1 = 0, 1
        elif idx + 1 >= len(self._base_points):
            i0, i1 = idx - 1, idx
        else:
            i0, i1 = idx - 1, idx + 1
        ax, ay = self._base_points[i0]
        bx, by = self._base_points[i1]
        dx = bx - ax
        dy = by - ay
        norm = math.hypot(dx, dy)
        if norm < 1e-9:
            return None
        tx = dx / norm
        ty = dy / norm
        return -ty, tx

    def _build_path_from_points(self, points: Sequence[Point2D]) -> Path:
        frame_id = (
            self._base_path_msg.header.frame_id
            if self._base_path_msg is not None and self._base_path_msg.header.frame_id
            else (self._last_base_frame_id or "map")
        )
        if self._base_path_msg is not None and len(self._base_path_msg.poses) == len(points):
            msg = copy.deepcopy(self._base_path_msg)
        else:
            msg = Path()
            msg.header.frame_id = frame_id

        yaws = compute_path_yaws(points)
        if len(msg.poses) != len(points):
            msg.poses = [PoseStamped() for _ in points]

        msg.header.frame_id = frame_id
        for i, (x, y) in enumerate(points):
            pose_stamped = msg.poses[i]
            pose_stamped.header.frame_id = frame_id
            pose_stamped.pose.position.x = float(x)
            pose_stamped.pose.position.y = float(y)
            yaw = yaws[i] if i < len(yaws) else 0.0
            pose_stamped.pose.orientation.x = 0.0
            pose_stamped.pose.orientation.y = 0.0
            pose_stamped.pose.orientation.z = math.sin(0.5 * yaw)
            pose_stamped.pose.orientation.w = math.cos(0.5 * yaw)
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = ObstaclePathPatcher()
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
