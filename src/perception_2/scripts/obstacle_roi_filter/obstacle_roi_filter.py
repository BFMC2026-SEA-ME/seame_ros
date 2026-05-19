#!/usr/bin/env python3
# coding: utf-8

import json
import math
import bisect
import struct
from collections import deque
from dataclasses import replace
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import Point, Pose, PoseStamped
from std_msgs.msg import String, Int32, Int8, Int8MultiArray, Bool
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection3DArray
from seame_msgs.msg import (
    LongitudinalCommand,
    ObstacleState,
    TrackedObjectArray,
    ZoneStates,
)

try:
    from seame_msgs.msg import ControlLookaheadState
except ImportError:
    ControlLookaheadState = None

from .config import declare_params, load_config
from .detection_utils import extract_class_id_and_score
from .path_utils import (
    apply_bl_to_map_transform,
    build_near_path_cache,
    build_path_cache,
    make_bl_to_map_transform,
    offset_point_with_normal,
    project_point_to_sd,
    quat_to_yaw,
    sample_point_tangent_at_s,
    transform_to_path_frame,
)
from .evaluator import (
    evaluate_detections,
)
from .projection import (
    estimate_crosswalk_release_s_from_points,
    project_vehicle_to_path,
)
from .state_tracker import (
    LATERAL_COMMAND_LANE_CHANGE,
    LONGITUDINAL_REASON_TRAFFIC_LIGHT,
    StateTracker,
)
from .vehicle_logic import (
    VehicleObstacle,
    overlaps_lane_band,
    point_in_lane_band,
    tangent_yaw_from_segment,
)


CUSTOM_CLASS_NAMES = [
    "ONEWAY",
    "HIGHWAYENTRANCE",
    "STOPSIGN",
    "ROUNDABOUT",
    "PARK",
    "CROSSWALK",
    "NOENTRY",
    "HIGHWAYEXIT",
    "PRIORITY",
    "PEDESTRIAN",
    "CAR",
    "RED_LIGHT",
    "YELLOW_LIGHT",
    "GREEN_LIGHT",
]

NS_PER_SEC = int(1e9)

# parking slot occupancy 3-state.
PARKING_SLOT_UNKNOWN = 0
PARKING_SLOT_OCCUPIED = 1
PARKING_SLOT_FREE = 2
PARKING_SLOT_COUNT = 10


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * NS_PER_SEC + int(stamp.nanosec)


class ObstacleRoiFilter(Node):
    def __init__(self):
        super().__init__("obstacle_roi_filter")

        declare_params(self)
        self.cfg = load_config(self)

        # Cached config for ROS wiring
        self.detections_topic = self.cfg.detections_topic
        self.longitudinal_cmd_topic = self.cfg.longitudinal_cmd_topic
        self.debug_topic = self.cfg.debug_topic
        self.publish_debug_topic = self.cfg.publish_debug_topic
        self.detection_event_topic = self.cfg.detection_event_topic
        self.publish_detection_event_topic = self.cfg.publish_detection_event_topic
        self.publish_locked_obstacle_markers = (
            self.cfg.publish_locked_obstacle_markers
        )
        self.locked_obstacle_marker_topic = self.cfg.locked_obstacle_marker_topic
        self.locked_obstacle_state_topic = self.cfg.locked_obstacle_state_topic
        self.publish_car_blocking_window_markers = (
            self.cfg.publish_car_blocking_window_markers
        )
        self.car_blocking_window_marker_topic = (
            self.cfg.car_blocking_window_marker_topic
        )
        self.persist_locked_obstacle_history = (
            self.cfg.persist_locked_obstacle_history
        )
        self.locked_obstacle_history_max_markers = max(
            0, int(self.cfg.locked_obstacle_history_max_markers)
        )
        self.blocking_reference_path_topic = self.cfg.blocking_reference_path_topic
        self.control_lookahead_state_topic = (
            self.cfg.control_lookahead_state_topic
        )
        self.use_control_lookahead_reference = bool(
            self.cfg.use_control_lookahead_reference
        )
        self.pf_pose_topic = self.cfg.pf_pose_topic
        self.traffic_color_topic = self.cfg.traffic_color_topic
        self.detections_timeout_sec = self.cfg.detections_timeout_sec
        self.publish_rate_hz = self.cfg.publish_rate_hz

        # Traffic color Unknown(-1) hold: keep the last valid color for up to
        # _traffic_color_unknown_hold_ns nanoseconds (1.0s) to absorb short
        # HSV classification flicker. After that, reset internal color to -1.
        self._traffic_color_last_valid_ns: Optional[int] = None
        self._traffic_color_unknown_hold_ns = int(1.0 * 1e9)

        # --- runtime state ---
        self._global_path = None
        self._last_global_ns = 0
        # Phase 1 tracking feature flag 관련 runtime state.
        # tracking_node가 발행한 /perception/tracked_objects 메시지 + 수신 시각.
        self._latest_tracked_objects = None
        self._last_tracked_objects_ns = 0
        # Path 교체 감지용 (lookahead v3 fix와 동일 패턴).
        # size 동일: patch 활성/해제 → seed 유지해 ROI 연속 추종.
        # size 다름: connector 제거, parking 전환 → seed 리셋 fresh 재시작.
        # 자세한 논거는 0421_research/obstacle_roi_filter_v3_pattern_adoption.md.
        self._prev_path_size = -1
        self._last_det_ns = 0
        self._last_car_seg = None
        # ego projection 의 path arc-length seed. stale recovery 시 bounded s range
        # 의 중심으로 사용. _last_progress_car_s 와 별도 (생명주기 다름).
        self._last_car_s = None
        # path-order 가드용. _last_car_seg / _last_car_s 가 stale 하면 bounded
        # recovery search 진입. ego projection 성공 시마다 동기 갱신.
        self._last_car_seg_update_ns = 0
        self._last_progress_car_seg = None
        self._last_progress_car_s = None
        self._last_progress_path_sig = None
        self._latest_car_obstacles = []
        self._latest_blocking_vehicle = None  # Point-ROI Trigger: best blocking of current frame
        self._last_car_obstacles_ns = 0
        self._vehicle_tracks = {}
        self._next_vehicle_track_id = 0
        self._car_blocking_window_debug = None
        self._car_blocking_window_debug_ns = 0
        self._car_blocking_suppress_until_ns = 0
        self._prev_lane_change_cmd = False
        self._lock_requested = False
        self._lock_request_start_ns = 0
        self._locked_obstacle_history = []
        # Zone SSOT: /zone_states (seame_msgs/ZoneStates). 5 zone (lane_change /
        # highway / tunnel / fog / ramp) 통합 메시지 단일 source. 한 시점의 5 zone
        # 상태가 atomic 으로 도착 → 의사결정 게이트 (lane_change/highway) +
        # rising edge event 발행 (tunnel/fog/ramp) 모두 단일 콜백에서 처리.
        self._latest_zone_states = None
        self._last_zone_states_ns = 0
        # TUNNEL/FOG/RAMP rising edge 추적 + chattering 안전망.
        self._zone_event_was_active = {
            "TUNNEL": False,
            "FOG": False,
            "RAMP": False,
            "CROSSWALK": False,
        }
        self._zone_event_last_pub_ns = {
            "TUNNEL": 0,
            "FOG": 0,
            "RAMP": 0,
            "CROSSWALK": 0,
        }
        self._lookahead_state = None
        self._last_lookahead_state_ns = 0
        self.pf_pose = None
        self._pose_buffer = deque()
        self._event_last_pub_ns = {}
        self._event_confirm_counts = {}
        self._parking_sign_zone_boxes = self._parse_zone_boxes(
            self.cfg.parking_sign_zone_boxes, "parking_sign_zone_boxes"
        )
        self._stopline_min_x: Optional[float] = None
        self._last_stopline_ns = 0
        self._last_stopline_pending_log_ns = 0
        self._last_traffic_light_stopline_pending_log_ns = 0

        # --- parking slot occupancy (v6) ---
        # _parking_slot_mode 은 /parking/mode_enter / mode_exit 로 토글된다.
        # OFF 일 때는 슬롯 매칭/마커/target_slot 발행 모두 skip.
        self._parking_slot_mode = False
        self._slot_state = [PARKING_SLOT_UNKNOWN] * PARKING_SLOT_COUNT
        self._slot_free_miss_count = [0] * PARKING_SLOT_COUNT
        self._slot_occupied_hit_count = [0] * PARKING_SLOT_COUNT
        self._prev_in_parking_zone = False
        self._parking_zone_inactive_since_ns: Optional[int] = None
        self._parking_zone_static_event_sent = [False] * PARKING_SLOT_COUNT
        self._target_slot_published = False
        self._target_slot_id: Optional[int] = None
        # parking_slot_boxes (40 floats) → 10 AABB tuples.
        self._slot_boxes: list[tuple[float, float, float, float]] = []
        if (
            getattr(self.cfg, "parking_slot_occupancy_enabled", False)
            and len(self.cfg.parking_slot_boxes) == 4 * PARKING_SLOT_COUNT
        ):
            boxes = self.cfg.parking_slot_boxes
            for i in range(PARKING_SLOT_COUNT):
                self._slot_boxes.append(
                    (
                        float(boxes[4 * i]),
                        float(boxes[4 * i + 1]),
                        float(boxes[4 * i + 2]),
                        float(boxes[4 * i + 3]),
                    )
                )

        self.state = StateTracker()

        # --- ROS I/O ---
        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        low_latency_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        reference_topic = str(self.blocking_reference_path_topic).strip()
        if reference_topic:
            self.create_subscription(
                Path, reference_topic, self._global_path_cb, path_qos
            )
            self.get_logger().info(
                f"Subscribing to blocking reference path: {reference_topic}"
            )
        elif self.cfg.use_path_roi:
            self.get_logger().warn(
                "use_path_roi is enabled but blocking_reference_path_topic is empty; "
                "path-dependent detections will be disabled until configured.",
                throttle_duration_sec=2.0,
            )
        self._logged_blocking_reference_path = False
        # Zone SSOT: /zone_states (seame_msgs/ZoneStates) 단일 구독.
        # zone Bool 토픽 통합. 빈 문자열이면 구독 skip → 모든 zone 게이트/event 비활성.
        zone_states_topic = str(self.cfg.zone_states_topic).strip()
        if zone_states_topic:
            self.create_subscription(
                ZoneStates,
                zone_states_topic,
                self._zone_states_cb,
                10,
            )
            self.get_logger().info(
                f"Zone SSOT enabled: subscribing to {zone_states_topic}"
            )
        if self.use_control_lookahead_reference:
            lookahead_topic = str(self.control_lookahead_state_topic).strip()
            if ControlLookaheadState is None:
                self.use_control_lookahead_reference = False
                self.get_logger().warn(
                    (
                        "ControlLookaheadState message is unavailable. "
                        "Disable use_control_lookahead_reference or rebuild seame_msgs."
                    ),
                    throttle_duration_sec=2.0,
                )
            elif lookahead_topic:
                self.create_subscription(
                    ControlLookaheadState,
                    lookahead_topic,
                    self._control_lookahead_state_cb,
                    10,
                )
            else:
                self.use_control_lookahead_reference = False
                self.get_logger().warn(
                    (
                        "control_lookahead_state_topic is empty; "
                        "use_control_lookahead_reference disabled."
                    ),
                    throttle_duration_sec=2.0,
                )
        self.create_subscription(
            PoseStamped, self.pf_pose_topic, self._pf_pose_cb, low_latency_qos
        )
        self.create_subscription(
            Int32, self.traffic_color_topic, self._traffic_color_cb, low_latency_qos
        )
        self.create_subscription(
            Detection3DArray, self.detections_topic, self._detections_cb, low_latency_qos
        )
        if self.cfg.stop_sign_use_stopline_stop or self.cfg.traffic_light_use_stopline_stop:
            stopline_topic = str(self.cfg.stopline_points_topic).strip()
            if stopline_topic:
                self.create_subscription(
                    PointCloud2,
                    stopline_topic,
                    self._stopline_points_cb,
                    low_latency_qos,
                )
                self.get_logger().info(
                    f"Stopline stop enabled: subscribing to {stopline_topic}"
                )
            else:
                self.get_logger().warn(
                    "stopline stop is enabled but stopline_points_topic is empty.",
                    throttle_duration_sec=2.0,
                )
        # Phase 1 tracking feature flag: subscribe to tracked_objects when enabled.
        # tracking_node (perception_2/tracking_node)가 발행. flag OFF면 구독 생성도 skip.
        if getattr(self.cfg, "use_tracked_objects", False):
            self.create_subscription(
                TrackedObjectArray,
                self.cfg.tracked_objects_topic,
                self._tracked_objects_cb,
                10,
            )
            self.get_logger().info(
                "Tracking feature flag ON. subscribing to "
                f"{self.cfg.tracked_objects_topic}"
            )

        self.longitudinal_cmd_pub = self.create_publisher(
            LongitudinalCommand, self.longitudinal_cmd_topic, low_latency_qos
        )
        self.debug_pub = (
            self.create_publisher(String, self.debug_topic, 10)
            if self.publish_debug_topic
            else None
        )
        self.detection_event_pub = (
            self.create_publisher(String, self.detection_event_topic, low_latency_qos)
            if self.publish_detection_event_topic
            else None
        )
        self.locked_obstacle_marker_pub = (
            self.create_publisher(
                MarkerArray, self.locked_obstacle_marker_topic, 10
            )
            if self.publish_locked_obstacle_markers
            else None
        )
        self.car_blocking_window_marker_pub = (
            self.create_publisher(
                MarkerArray,
                self.car_blocking_window_marker_topic,
                10,
            )
            if self.publish_car_blocking_window_markers
            else None
        )
        self.locked_obstacle_state_pub = self.create_publisher(
            ObstacleState, self.locked_obstacle_state_topic, 10
        )

        # /parking/sign oneshot. 미션 노드가 늦게 떠도 latched로 받을 수 있도록 TRANSIENT_LOCAL.
        parking_sign_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.parking_sign_topic = self.cfg.parking_sign_topic
        self.parking_sign_pub = self.create_publisher(
            Bool, self.parking_sign_topic, parking_sign_qos
        )
        self._parking_sign_published = False
        self._parking_confirm_count = 0
        self._parking_sign_last_raw = False

        # parking slot occupancy I/O. mode_enter/exit 는 orchestrator authoritative.
        self.parking_slot_occupancy_enabled = bool(
            getattr(self.cfg, "parking_slot_occupancy_enabled", False)
        )
        self.slot_occupancy_pub = None
        self.slot_marker_pub = None
        self.target_slot_pub = None
        if self.parking_slot_occupancy_enabled:
            self.create_subscription(
                Bool,
                self.cfg.parking_mode_enter_topic,
                self._parking_mode_enter_cb,
                parking_sign_qos,
            )
            self.create_subscription(
                Bool,
                self.cfg.parking_mode_exit_topic,
                self._parking_mode_exit_cb,
                parking_sign_qos,
            )
            self.slot_occupancy_pub = self.create_publisher(
                Int8MultiArray, self.cfg.parking_slot_occupancy_topic, 10
            )
            target_slot_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.target_slot_pub = self.create_publisher(
                Int8, self.cfg.parking_target_slot_topic, target_slot_qos
            )
            if self.cfg.publish_parking_slot_markers:
                self.slot_marker_pub = self.create_publisher(
                    MarkerArray, self.cfg.parking_slot_marker_topic, 10
                )

        timer_period = 1.0 / max(1.0, self.publish_rate_hz)
        self.publish_timer = self.create_timer(timer_period, self._publish_state)

        self.get_logger().info(
            "ObstacleRoiFilter started (modular). "
            f"blocking_reference_path_topic={self.blocking_reference_path_topic}, "
            f"pf_pose_topic={self.pf_pose_topic}, detections_topic={self.detections_topic}, "
            f"locked_obstacle_state_topic={self.locked_obstacle_state_topic}, "
            f"locked_obstacle_marker_topic={self.locked_obstacle_marker_topic}, "
            f"car_blocking_window_marker_topic={self.car_blocking_window_marker_topic}, "
            f"traffic_color_topic={self.traffic_color_topic}, "
            f"parking_sign_topic={self.parking_sign_topic}, "
            f"parking_sign_confirm_frames={self.cfg.parking_sign_confirm_frames}, "
            f"parking_sign_rearm_on_miss={bool(self.cfg.parking_sign_rearm_on_miss)}, "
            f"park_sign_roi_x_m={self.cfg.park_sign_roi_x_m:.2f}, "
            f"park_sign_roi_y_m={self.cfg.park_sign_roi_y_m:.2f}"
        )
        self.get_logger().info(
            "ObstacleRoiFilter params: "
            f"publish_rate_hz={self.publish_rate_hz:.1f}, "
            f"detections_timeout_sec={self.cfg.detections_timeout_sec:.2f}, "
            f"locked_obstacle_timeout_sec={self.cfg.locked_obstacle_timeout_sec:.2f}, "
            f"car_d_lpf_alpha={self.cfg.car_d_lpf_alpha:.2f}, "
            f"car_lane_hysteresis_m={self.cfg.car_lane_hysteresis_m:.3f}, "
            f"car_d_outlier_jump_m={self.cfg.car_d_outlier_jump_m:.3f}, "
            f"car_d_outlier_hold_sec={self.cfg.car_d_outlier_hold_sec:.2f}, "
            f"use_control_lookahead_reference={self.use_control_lookahead_reference}, "
            f"control_lookahead_state_topic={self.control_lookahead_state_topic}, "
            f"control_lookahead_state_timeout_sec={self.cfg.control_lookahead_state_timeout_sec:.2f}, "
            f"near_path_enabled={self.cfg.near_path_enabled}, "
            f"near_path_backtrack_m={self.cfg.near_path_backtrack_m:.2f}, "
            f"near_path_forward_m={self.cfg.near_path_forward_m:.2f}"
        )

    # ── Zone SSOT (/zone_states) ────────────────────────────────────
    # zone Bool 통합 메시지. 단일 콜백에서 zone gate/event 를 처리.

    def _zone_states_cb(self, msg: ZoneStates):
        now_ns = self.get_clock().now().nanoseconds
        self._latest_zone_states = msg
        self._last_zone_states_ns = now_ns
        # tunnel/fog/ramp rising edge 검출 — zone 이 한 메시지로 들어와
        # atomicity 보장. lane_change/highway 는 detection callback / timer 에서
        # _path_*_zone_status 가 self._latest_zone_states 를 읽는 패턴 유지.
        self._eval_zone_event_in_msg("TUNNEL", bool(msg.in_tunnel_zone), now_ns)
        self._eval_zone_event_in_msg("FOG",    bool(msg.in_fog_zone),    now_ns)
        self._eval_zone_event_in_msg("RAMP",   bool(msg.in_ramp_zone),   now_ns)
        self._eval_zone_event_in_msg(
            "CROSSWALK", bool(msg.in_crosswalk_zone), now_ns
        )

    def _zone_states_status(self, now_ns: int):
        """returns (msg_or_None, valid). 미수신/stale 이면 (None, False)."""
        timeout_sec = float(self.cfg.zone_states_timeout_sec)
        if self._last_zone_states_ns <= 0 or self._latest_zone_states is None:
            return None, False
        if timeout_sec > 0.0 and (now_ns - self._last_zone_states_ns) > int(timeout_sec * 1e9):
            return None, False
        return self._latest_zone_states, True

    def _path_lane_change_zone_status(self, now_ns: int) -> tuple[bool, bool]:
        msg, valid = self._zone_states_status(now_ns)
        if not valid:
            return False, False
        return bool(msg.in_lane_change_zone), True

    def _path_highway_zone_status(self, now_ns: int) -> tuple[bool, bool]:
        msg, valid = self._zone_states_status(now_ns)
        if not valid:
            return False, False
        return bool(msg.in_highway_zone), True

    def _path_highway_enter_gate_status(self, now_ns: int) -> tuple[bool, bool]:
        msg, valid = self._zone_states_status(now_ns)
        if not valid:
            return False, False
        return bool(getattr(msg, "in_highway_enter_gate_zone", True)), True

    def _path_crosswalk_zone_status(self, now_ns: int) -> tuple[bool, bool]:
        msg, valid = self._zone_states_status(now_ns)
        if not valid:
            return False, False
        return bool(msg.in_crosswalk_zone), True

    def _path_parking_zone_status(self, now_ns: int) -> tuple[bool, bool]:
        msg, valid = self._zone_states_status(now_ns)
        if not valid:
            return False, False
        return bool(getattr(msg, "in_parking_zone", False)), True

    def _parse_zone_boxes(self, value, param_name: str) -> list:
        text = str(value or "").strip()
        if not text:
            return []
        for ch in "[],;":
            text = text.replace(ch, " ")
        nums = []
        for token in text.split():
            try:
                nums.append(float(token))
            except ValueError:
                continue
        if len(nums) < 4:
            self.get_logger().warn(
                f"{param_name} is set but no valid box was parsed.",
                throttle_duration_sec=2.0,
            )
            return []
        if len(nums) % 4 != 0:
            self.get_logger().warn(
                f"{param_name} length is not a multiple of 4; "
                "trailing values will be ignored.",
                throttle_duration_sec=2.0,
            )
        boxes = []
        for i in range(0, len(nums) - 3, 4):
            x1, y1, x2, y2 = nums[i : i + 4]
            boxes.append(
                (
                    min(x1, x2),
                    min(y1, y2),
                    max(x1, x2),
                    max(y1, y2),
                )
            )
        return boxes

    def _point_in_parking_sign_zone_box(self, x: float, y: float) -> bool:
        for xmin, ymin, xmax, ymax in self._parking_sign_zone_boxes:
            if xmin <= x <= xmax and ymin <= y <= ymax:
                return True
        return False

    def _eval_zone_event_in_msg(self, zone_name: str, is_active: bool, now_ns: int):
        # rising edge 1회 발행. 머무는 동안 무발행. 재진입 정상 발행.
        # min_gap 안전망: 마지막 발행 후 N초 내 재 rising edge 는 chatter 로 무시.
        was = self._zone_event_was_active[zone_name]
        if is_active and not was:
            min_gap_ns = int(max(0.0, self.cfg.zone_event_min_gap_sec) * 1e9)
            last_pub = self._zone_event_last_pub_ns[zone_name]
            if last_pub == 0 or (now_ns - last_pub) >= min_gap_ns:
                self._zone_event_was_active[zone_name] = self._publish_zone_event(
                    zone_name, now_ns
                )
                return
        self._zone_event_was_active[zone_name] = is_active

    def _publish_zone_event(self, zone_name: str, now_ns: int):
        if self.detection_event_pub is None:
            return False
        if self.detection_event_pub.get_subscription_count() == 0:
            return False
        if self.pf_pose is None:
            self.get_logger().warn(
                f"Zone event '{zone_name}' rising edge but pf_pose missing.",
                throttle_duration_sec=2.0,
            )
            return False
        px = float(self.pf_pose.position.x)
        py = float(self.pf_pose.position.y)
        out = String()
        out.data = f"{zone_name},{px:.3f},{py:.3f}"
        self.detection_event_pub.publish(out)
        self._zone_event_last_pub_ns[zone_name] = now_ns
        self.get_logger().info(
            f"Zone event published: {zone_name} at ({px:.2f},{py:.2f})"
        )
        return True

    def _control_lookahead_state_cb(self, msg):
        self._lookahead_state = msg
        self._last_lookahead_state_ns = self.get_clock().now().nanoseconds

    def _seed_is_stale(self, now_ns: int) -> bool:
        """Return True if the cached ego projection seed has aged out."""
        stale_sec = float(self.cfg.projection_seed_stale_timeout_sec)
        if stale_sec <= 0.0 or self._last_car_seg_update_ns <= 0:
            return False
        age_ns = now_ns - self._last_car_seg_update_ns
        return age_ns > int(stale_sec * NS_PER_SEC)

    def _bounds_for_s_range(self, path_cache, s_lo: float, s_hi: float):
        """Map an s range to (min_seg_idx, max_seg_idx). Returns None if invalid."""
        if not isinstance(path_cache, dict):
            return None
        s_list = path_cache.get("s")
        if not isinstance(s_list, list) or len(s_list) < 2:
            return None
        n_seg = len(s_list) - 1
        s_min_path = float(s_list[0])
        s_max_path = float(s_list[-1])
        lo = max(s_min_path, float(s_lo))
        hi = min(s_max_path, float(s_hi))
        if hi < lo:
            return None
        min_idx = bisect.bisect_right(s_list, lo) - 1
        max_idx = bisect.bisect_left(s_list, hi)
        min_idx = max(0, min(min_idx, n_seg - 1))
        max_idx = max(0, min(max_idx, n_seg - 1))
        if max_idx < min_idx:
            return None
        return (min_idx, max_idx)

    def _resolve_projection_inputs(self, path_cache, now_ns: int):
        """Decide projection seed/bounds/mode for the current cycle.

        Returns dict {mode, seed, bounds}. See plan §5 for mode semantics.
        """
        allow_legacy = bool(self.cfg.projection_allow_unseeded_full_search)

        # initial: seed 없음 (first path 또는 reset 직후)
        if self._last_car_seg is None or self._last_car_s is None:
            if allow_legacy:
                return {"mode": "legacy_unseeded", "seed": None, "bounds": None}
            bounds = self._bounds_for_s_range(
                path_cache, 0.0, float(self.cfg.projection_initial_search_max_s)
            )
            if bounds is None:
                return {"mode": "disabled", "seed": None, "bounds": None}
            return {"mode": "initial", "seed": None, "bounds": bounds}

        # stale: seed 존재하지만 timestamp 오래됨
        if self._seed_is_stale(now_ns):
            if allow_legacy:
                return {"mode": "legacy_unseeded", "seed": None, "bounds": None}
            s0 = float(self._last_car_s)
            bounds = self._bounds_for_s_range(
                path_cache,
                s0 - float(self.cfg.projection_stale_recovery_back_m),
                s0 + float(self.cfg.projection_stale_recovery_forward_m),
            )
            if bounds is None:
                return {"mode": "disabled", "seed": None, "bounds": None}
            return {"mode": "stale_recovery", "seed": None, "bounds": bounds}

        # seeded: 정상 주행
        return {"mode": "seeded", "seed": int(self._last_car_seg), "bounds": None}

    def _update_car_seed(self, seg: int, s: Optional[float], now_ns: int) -> None:
        self._last_car_seg = int(seg)
        if s is not None:
            self._last_car_s = float(s)
        self._last_car_seg_update_ns = int(now_ns)

    def _build_pose_from_xy_yaw(self, x: float, y: float, yaw: float) -> Pose:
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = 0.0
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        half = 0.5 * float(yaw)
        pose.orientation.z = math.sin(half)
        pose.orientation.w = math.cos(half)
        return pose

    def _resolve_control_lookahead_reference(self, now_ns: int):
        if not bool(self.use_control_lookahead_reference):
            return None
        msg = self._lookahead_state
        if msg is None or self._last_lookahead_state_ns <= 0:
            return None
        timeout_ns = int(
            max(0.0, float(self.cfg.control_lookahead_state_timeout_sec)) * NS_PER_SEC
        )
        if timeout_ns > 0 and (now_ns - self._last_lookahead_state_ns) > timeout_ns:
            return None
        if not bool(msg.valid):
            return None
        if bool(self.cfg.control_lookahead_require_tracking_mode) and int(
            msg.track_mode
        ) != 0:
            return None
        if not bool(msg.progress_attached):
            return None

        tracked_s = float(msg.tracked_s)
        tracked_seg_idx = int(msg.tracked_seg_idx)
        if not math.isfinite(tracked_s) or tracked_seg_idx < 0:
            return None

        st_x = float(msg.stabilized_x)
        st_y = float(msg.stabilized_y)
        st_yaw = float(msg.stabilized_yaw)
        if not (math.isfinite(st_x) and math.isfinite(st_y) and math.isfinite(st_yaw)):
            return None

        target_s = float(msg.target_s)
        actual_ld = float(msg.actual_ld)
        if not math.isfinite(target_s):
            target_s = None
        if not math.isfinite(actual_ld):
            actual_ld = None

        return {
            "pose": self._build_pose_from_xy_yaw(st_x, st_y, st_yaw),
            "car_s": tracked_s,
            "ego_seg": tracked_seg_idx,
            "target_s": target_s,
            "actual_ld": actual_ld,
        }

    def _start_car_blocking_suppression(self, now_ns: int, reason: str) -> None:
        hold_sec = max(0.0, float(self.cfg.blocking_suppress_after_lane_change_sec))
        if hold_sec <= 0.0:
            return
        until_ns = int(now_ns + hold_sec * NS_PER_SEC)
        if until_ns > self._car_blocking_suppress_until_ns:
            self._car_blocking_suppress_until_ns = until_ns
        self.get_logger().info(
            (
                "car_blocking_window suppression enabled "
                f"({reason}) for {hold_sec:.1f}s"
            ),
            throttle_duration_sec=1.0,
        )

    def _is_car_blocking_suppressed(self, now_ns: int) -> bool:
        if self._car_blocking_suppress_until_ns <= 0:
            return False
        if now_ns >= self._car_blocking_suppress_until_ns:
            self._car_blocking_suppress_until_ns = 0
            return False
        return True

    def _clear_locked_obstacle_state(self, reason: str = ""):
        had_state = self.state.state.locked_obstacle_active or self._lock_requested
        self.state.clear_locked_obstacle()
        self._lock_requested = False
        self._lock_request_start_ns = 0
        if had_state:
            log_reason = f" ({reason})" if reason else ""
            self.get_logger().info(
                f"Cleared locked obstacle state{log_reason}",
                throttle_duration_sec=1.0,
            )

    def _request_locked_obstacle(self, now_ns: int, reason: str) -> None:
        if self.state.state.locked_obstacle_active or self._lock_requested:
            return
        self._lock_requested = True
        self._lock_request_start_ns = int(now_ns)
        self.get_logger().info(
            f"Obstacle lock requested ({reason})",
            throttle_duration_sec=1.0,
        )

    def _pf_pose_cb(self, msg: PoseStamped):
        self.pf_pose = msg.pose
        self._push_pose_sample(msg)

    # ── parking slot occupancy (v6) ──────────────────────────────
    # orchestrator authoritative. mode_enter 는 target_slot/free 후보만 새로 시작한다.
    # parking_zone 진입 후 이미 확인한 OCCUPIED/static event latch 는 유지한다.
    # mode_exit 시에는 최종 인식 결과 확인을 위해 슬롯 상태/마커를 유지한다.

    def _prepare_parking_mode_entry(self) -> None:
        for i in range(PARKING_SLOT_COUNT):
            if self._slot_state[i] != PARKING_SLOT_OCCUPIED:
                self._slot_state[i] = PARKING_SLOT_UNKNOWN
            self._slot_free_miss_count[i] = 0
            self._slot_occupied_hit_count[i] = 0
        self._target_slot_published = False
        self._target_slot_id = None

    def _parking_mode_enter_cb(self, msg: Bool) -> None:
        if not msg.data:
            return
        if self._parking_slot_mode:
            return
        if not self._slot_boxes:
            self.get_logger().warn(
                "parking_mode_enter received but no slot boxes configured; "
                "slot occupancy will remain disabled.",
                throttle_duration_sec=2.0,
            )
            return
        self._parking_slot_mode = True
        self._prepare_parking_mode_entry()
        self.get_logger().info(
            "parking slot occupancy enabled: occupied slots/static events preserved."
        )

    def _parking_mode_exit_cb(self, msg: Bool) -> None:
        if not msg.data:
            return
        if not self._parking_slot_mode:
            return
        self._parking_slot_mode = False
        self._target_slot_published = False
        self._target_slot_id = None
        self.get_logger().info("parking slot occupancy disabled: state preserved.")

    def _match_detections_to_slots(
        self, detections, bl_to_map, now_ns: int, out_idx_set: set
    ) -> set:
        """슬롯 AABB 안 CAR detection 색인을 out_idx_set 에 모으고, 명중 슬롯 set 반환."""
        hit_slots: set = set()
        if not self._slot_boxes:
            return hit_slots
        mx_m = float(self.cfg.parking_slot_box_margin_x_m)
        my_m = float(self.cfg.parking_slot_box_margin_y_m)
        max_range = float(self.cfg.parking_slot_max_range_m)
        min_score = float(self.cfg.parking_slot_min_score)
        car_class_id = int(self.cfg.car_class_id)
        confirm_frames = max(
            1,
            int(getattr(self.cfg, "detection_event_min_confirm_frames", 3)),
            int(self.cfg.parking_slot_occupied_confirm_frames),
        )
        for idx, det in enumerate(detections):
            parsed = extract_class_id_and_score(det)
            if parsed is None:
                continue
            class_id, score = parsed
            if int(class_id) != car_class_id:
                continue
            if score is not None and float(score) < min_score:
                continue
            x_bl = float(det.bbox.center.position.x)
            y_bl = float(det.bbox.center.position.y)
            if math.hypot(x_bl, y_bl) > max_range:
                continue
            mx, my = apply_bl_to_map_transform(x_bl, y_bl, bl_to_map)

            best_slot = -1
            best_d2 = float("inf")
            for slot_idx, (xmin, ymin, xmax, ymax) in enumerate(self._slot_boxes):
                if mx < xmin - mx_m or mx > xmax + mx_m:
                    continue
                if my < ymin - my_m or my > ymax + my_m:
                    continue
                cx = 0.5 * (xmin + xmax)
                cy = 0.5 * (ymin + ymax)
                d2 = (mx - cx) ** 2 + (my - cy) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_slot = slot_idx
            if best_slot < 0:
                continue

            out_idx_set.add(idx)
            hit_slots.add(best_slot)

        for slot_idx in range(PARKING_SLOT_COUNT):
            if slot_idx not in hit_slots:
                if self._slot_state[slot_idx] != PARKING_SLOT_OCCUPIED:
                    self._slot_occupied_hit_count[slot_idx] = 0
                continue

            self._slot_free_miss_count[slot_idx] = 0
            if self._slot_state[slot_idx] == PARKING_SLOT_OCCUPIED:
                self._slot_occupied_hit_count[slot_idx] = confirm_frames
                continue

            self._slot_occupied_hit_count[slot_idx] = min(
                confirm_frames, self._slot_occupied_hit_count[slot_idx] + 1
            )
            if self._slot_occupied_hit_count[slot_idx] < confirm_frames:
                continue

            self._slot_state[slot_idx] = PARKING_SLOT_OCCUPIED
            self._invalidate_target_slot_if_matches(slot_idx)
        return hit_slots

    def _update_parking_zone_event_latch(
        self, in_parking_zone: bool, now_ns: int
    ) -> None:
        exit_reset_ns = int(
            max(0.0, float(self.cfg.parking_zone_exit_reset_sec)) * 1e9
        )
        if in_parking_zone:
            if not self._prev_in_parking_zone:
                if (
                    self._parking_zone_inactive_since_ns is None
                    or now_ns - self._parking_zone_inactive_since_ns >= exit_reset_ns
                ):
                    self._parking_zone_static_event_sent = (
                        [False] * PARKING_SLOT_COUNT
                    )
            self._parking_zone_inactive_since_ns = None
            self._prev_in_parking_zone = True
            return

        if self._prev_in_parking_zone and self._parking_zone_inactive_since_ns is None:
            self._parking_zone_inactive_since_ns = now_ns
        if (
            self._parking_zone_inactive_since_ns is not None
            and now_ns - self._parking_zone_inactive_since_ns >= exit_reset_ns
        ):
            self._prev_in_parking_zone = False

    def _publish_parking_zone_static_car_events(
        self, in_parking_zone: bool, now_ns: int
    ) -> None:
        self._update_parking_zone_event_latch(in_parking_zone, now_ns)
        if not in_parking_zone or self.detection_event_pub is None:
            return
        if not self._slot_boxes:
            return
        for i, (xmin, ymin, xmax, ymax) in enumerate(self._slot_boxes):
            if self._slot_state[i] != PARKING_SLOT_OCCUPIED:
                continue
            if self._parking_zone_static_event_sent[i]:
                continue
            cx = 0.5 * (xmin + xmax)
            cy = 0.5 * (ymin + ymax)
            evt = String()
            evt.data = f"CAR,{cx:.3f},{cy:.3f}"
            self.detection_event_pub.publish(evt)
            self._parking_zone_static_event_sent[i] = True

    def _update_free_confirmation(self, pose, hit_slots: set) -> None:
        """close-range 안에서 N-frame 연속 CAR miss 시 FREE 확정.

        OCCUPIED 는 _match_detections_to_slots 에서 confirm counter 로 처리.
        여기서는 close-range 안인데 detection 이 N frame 연속 없으면 FREE latch.
        """
        if pose is None:
            return
        ego_x = float(pose.position.x)
        win = float(self.cfg.parking_slot_observation_window_m)
        confirm_frames = max(1, int(self.cfg.parking_slot_free_confirm_frames))
        for i, (xmin, ymin, xmax, ymax) in enumerate(self._slot_boxes):
            if self._slot_state[i] != PARKING_SLOT_UNKNOWN:
                continue
            cx = 0.5 * (xmin + xmax)
            if abs(ego_x - cx) > win:
                self._slot_free_miss_count[i] = 0
                continue
            if i in hit_slots:
                # 같은 frame 에 detection 이 있으면 FREE confirmation 은 보류.
                self._slot_free_miss_count[i] = 0
                continue
            self._slot_free_miss_count[i] = min(
                confirm_frames, self._slot_free_miss_count[i] + 1
            )
            if self._slot_free_miss_count[i] < confirm_frames:
                continue
            self._slot_state[i] = PARKING_SLOT_FREE

    def _publish_slot_occupancy_and_markers(self, now_ns: int) -> None:
        if self.slot_occupancy_pub is not None and self._slot_boxes:
            msg = Int8MultiArray()
            msg.data = [int(s) for s in self._slot_state]
            self.slot_occupancy_pub.publish(msg)
        if self.slot_marker_pub is not None and self._slot_boxes:
            self._publish_slot_markers(now_ns)

    def _publish_slot_markers(self, now_ns: int) -> None:
        if self.slot_marker_pub is None or not self._slot_boxes:
            return
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, (xmin, ymin, xmax, ymax) in enumerate(self._slot_boxes):
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = "map"
            m.ns = "parking_slot"
            m.id = i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = 0.5 * (xmin + xmax)
            m.pose.position.y = 0.5 * (ymin + ymax)
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = max(0.05, xmax - xmin)
            m.scale.y = max(0.05, ymax - ymin)
            m.scale.z = 0.1
            state = self._slot_state[i]
            if state == PARKING_SLOT_OCCUPIED:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 0.0, 0.65
            elif state == PARKING_SLOT_FREE:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.9, 0.0, 0.35
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.6, 0.6, 0.6, 0.25
            ma.markers.append(m)
        self.slot_marker_pub.publish(ma)

    def _invalidate_target_slot_if_matches(self, slot_idx: int) -> None:
        slot_id = int(slot_idx + 1)
        if self._target_slot_id != slot_id or self.target_slot_pub is None:
            return
        msg = Int8()
        msg.data = 0
        self.target_slot_pub.publish(msg)
        self._target_slot_published = False
        self._target_slot_id = None
        self.get_logger().warn(
            f"target_slot invalidated: slot {slot_id} became OCCUPIED"
        )

    def _publish_slot_markers_delete(self) -> None:
        if self.slot_marker_pub is None:
            return
        ma = MarkerArray()
        for i in range(PARKING_SLOT_COUNT):
            m = Marker()
            m.header.frame_id = "map"
            m.ns = "parking_slot"
            m.id = i
            m.action = Marker.DELETE
            ma.markers.append(m)
        self.slot_marker_pub.publish(ma)

    def _maybe_publish_target_slot(self) -> None:
        if (
            self.target_slot_pub is None
            or self._target_slot_published
            or not self._parking_slot_mode
            or self.pf_pose is None
            or not self._slot_boxes
        ):
            return
        ego_x = float(self.pf_pose.position.x)
        margin = float(self.cfg.parking_target_slot_min_ahead_m)
        for slot_idx in range(PARKING_SLOT_COUNT):
            if self._slot_state[slot_idx] != PARKING_SLOT_FREE:
                continue
            # slot 의 far edge (x_max) 가 ego_x + margin 보다 앞이면 commit 가능.
            # margin 음수 허용: ego_x (base_link) 가 slot 을 약간 지나쳐도 camera 가
            # base_link 뒤에 있어 아직 관측/주차 가능한 케이스를 표현.
            slot_x_max = self._slot_boxes[slot_idx][2]
            if slot_x_max <= ego_x + margin:
                continue
            msg = Int8()
            msg.data = int(slot_idx + 1)
            self.target_slot_pub.publish(msg)
            self._target_slot_published = True
            self._target_slot_id = int(slot_idx + 1)
            self.get_logger().info(
                f"target_slot decided: slot {slot_idx + 1} "
                f"(row {slot_idx // 2}, "
                f"side {'L' if slot_idx % 2 == 0 else 'R'}) "
                f"at ego_x={ego_x:.3f}"
            )
            return

    def _tracked_objects_cb(self, msg: TrackedObjectArray):
        """Phase 1 tracking feature flag: receive tracking_node's output."""
        self._latest_tracked_objects = msg
        self._last_tracked_objects_ns = self.get_clock().now().nanoseconds

    def _tracked_obj_fresh(self, now_ns: int) -> bool:
        if self._last_tracked_objects_ns <= 0:
            return False
        stale_ns = int(
            max(0.1, float(self.cfg.tracked_obj_stale_timeout_sec)) * 1e9
        )
        return (now_ns - self._last_tracked_objects_ns) <= stale_ns

    def _tracked_blocking_vehicle(self, path_cache, pose_for_path, now_ns: int):
        """
        tracked_objects에서 blocking vehicle을 골라 legacy VehicleObstacle
        호환 형태로 반환한다.
        Returns: (obstacle_or_None, used_tracker_result_bool)
            - used_tracker_result_bool=True: tracker가 실제 blocking 후보를 줬음.
              호출 측은 legacy 호출을 skip한다.
            - used_tracker_result_bool=False: tracker가 쓸만한 결과를 주지 않음
              (stale / 후보 없음 / 모두 reject). 호출 측은 legacy로 fallback한다.
              이 설계로 tracker는 "augment"로 동작: 확실할 때만 legacy를 대체.
        """
        if self._latest_tracked_objects is None:
            return None, False
        if not self._tracked_obj_fresh(now_ns):
            return None, False  # tracker stale → legacy fallback
        if path_cache is None or pose_for_path is None:
            return None, False

        # Vehicle 자체를 path frame에 projection.
        now_ns = self.get_clock().now().nanoseconds
        inputs = self._resolve_projection_inputs(path_cache, now_ns)
        if inputs["mode"] == "disabled":
            self.get_logger().warn(
                "tracked_obj projection: bounds unresolved; skipping cycle",
                throttle_duration_sec=2.0,
            )
            return None, False
        bounds = inputs["bounds"]
        if bounds is not None:
            car_proj = project_vehicle_to_path(
                path_cache, pose_for_path, self.cfg, inputs["seed"],
                min_seg_idx=bounds[0], max_seg_idx=bounds[1],
            )
        else:
            car_proj = project_vehicle_to_path(
                path_cache, pose_for_path, self.cfg, inputs["seed"]
            )
        if car_proj is None:
            return None, False
        s_car, car_seg = car_proj
        self._update_car_seed(car_seg, s_car, now_ns)

        s_start = float(s_car) + float(self.cfg.car_min_s_ahead_m)
        s_end = float(s_car) + float(self.cfg.car_blocking_s_max_m)
        lane_half = float(self.cfg.car_current_lane_half_width_m)
        car_class_id = int(self.cfg.tracked_car_class_id)
        max_range = float(self.cfg.car_max_range_m)

        best = None
        best_s_ahead = float("inf")
        # 진단용 카운터. reject 이유를 throttled log로 노출한다.
        n_total = 0
        n_wrong_class = 0
        n_unconfirmed = 0
        n_lane_out = 0
        n_window_out = 0
        n_range_out = 0

        # tracking_node가 현재 world frame(map)으로 publish하도록 수정됨.
        # obj.position은 map frame이므로 path_cache.frame_id=="map"이면 바로 project.
        # 다른 frame이면 transform_to_path_frame fallback.
        tracker_frame = (
            str(getattr(self._latest_tracked_objects.header, "frame_id", "") or "")
            .strip()
            or "map"
        )
        path_frame = str(path_cache.get("frame_id") or "map")

        # Ego position을 path_frame에서 구해 range 계산 기준으로 사용한다.
        ego_xy_path = transform_to_path_frame(0.0, 0.0, path_frame, pose_for_path)

        for obj in self._latest_tracked_objects.objects:
            n_total += 1
            if int(obj.class_id) != car_class_id:
                n_wrong_class += 1
                continue
            if not bool(obj.is_confirmed):
                n_unconfirmed += 1
                continue
            if tracker_frame == path_frame:
                xy = (float(obj.position.x), float(obj.position.y))
            else:
                # tracker_frame != path_frame인 경우는 TF가 필요하지만 pose 기반
                # 간이 변환(base_link↔map)만 지원. 이외 frame은 drop.
                if tracker_frame in ("", "base_link"):
                    xy = transform_to_path_frame(
                        float(obj.position.x),
                        float(obj.position.y),
                        path_frame,
                        pose_for_path,
                    )
                    if xy is None:
                        continue
                else:
                    # 예상 밖 frame: 드랍하고 로그.
                    self.get_logger().warn(
                        (
                            f"tracked_objects frame={tracker_frame} unsupported "
                            f"(expected {path_frame} or base_link); dropping."
                        ),
                        throttle_duration_sec=2.0,
                    )
                    continue
            proj = project_point_to_sd(
                path_cache["points"],
                path_cache["s"],
                xy[0],
                xy[1],
                int(self.cfg.search_window),
                self._last_car_seg,
                path_cache.get("segments"),
            )
            if proj is None:
                continue
            s_obs, d_obs, _seg = proj

            # Window + lane band check.
            if abs(float(d_obs)) > lane_half:
                n_lane_out += 1
                continue
            if not (s_start <= float(s_obs) <= s_end):
                n_window_out += 1
                continue

            # Range filter: path_frame 기준 ego→obstacle 거리.
            # world-frame tracker에서는 obj.position이 더 이상 자차 상대좌표가 아니라
            # 그대로 hypot하면 절대 거리(자차 위치 무시)라 틀림.
            if ego_xy_path is not None:
                range_m = math.hypot(
                    float(xy[0]) - float(ego_xy_path[0]),
                    float(xy[1]) - float(ego_xy_path[1]),
                )
            else:
                range_m = math.hypot(float(xy[0]), float(xy[1]))
            if max_range > 0.0 and range_m > max_range:
                n_range_out += 1
                continue

            s_ahead = float(s_obs) - float(s_car)
            if s_ahead < best_s_ahead:
                best_s_ahead = s_ahead
                best = (obj, float(s_obs), float(d_obs), xy, range_m)

        if best is None:
            # Tracker가 쓸만한 후보를 못 줬으면 legacy로 fallback.
            # 어떤 이유로 모두 떨어졌는지 throttled log로 남김.
            if n_total > 0:
                self.get_logger().info(
                    (
                        f"tracker no blocking: total={n_total} "
                        f"wrong_cls={n_wrong_class} unconf={n_unconfirmed} "
                        f"lane_out={n_lane_out} win_out={n_window_out} "
                        f"range_out={n_range_out} "
                        f"window=[{s_start:.2f},{s_end:.2f}] "
                        f"lane_half={lane_half:.2f}"
                    ),
                    throttle_duration_sec=1.0,
                )
            return None, False  # tracker fresh but no blocking → legacy fallback

        obj, s_obs, d_obs, xy, range_m = best

        # Build legacy VehicleObstacle-compatible adapter. 이 값이 그대로
        # _latest_blocking_vehicle로 들어가 _apply_obstacle_trigger가 소비한다.
        length_m = float(obj.size.x) if obj.size.x > 0.0 else float(self.cfg.car_box_length_m)
        width_m = float(obj.size.y) if obj.size.y > 0.0 else float(self.cfg.car_box_width_m)
        # legacy 경로와 일관되게 stop은 근접(s_obs - ego_s <= car_stop_s_max_m)일 때만 True.
        stop_candidate = bool(
            (float(s_obs) - float(s_car)) <= float(self.cfg.car_stop_s_max_m)
        )
        adapter = VehicleObstacle(
            track_id=int(obj.id),
            class_id=int(obj.class_id),
            class_name=str(obj.class_name) if obj.class_name else "car",
            confidence=float(obj.last_confidence),
            x_local=float(xy[0]),
            y_local=float(xy[1]),
            z_local=float(obj.position.z),
            depth=float(range_m),
            s_obs=float(s_obs),
            d_obs=float(d_obs),
            width_est=width_m,
            length_est=length_m,
            blocking_candidate=True,
            stop_candidate=bool(stop_candidate),
            ignore_for_lateral=False,
            in_current_lane_band=True,
            in_left_lane_band=False,
            in_right_lane_band=False,
            confirmed=True,
            seen_count=int(obj.hits),
            yaw=0.0,
            range_m=float(range_m),
            s_anchor=float(s_obs),
            d_anchor=float(d_obs),
            s_rear=float(s_obs) - 0.5 * length_m,
            s_front=float(s_obs) + 0.5 * length_m,
            d_right=float(d_obs) - 0.5 * width_m,
            d_left=float(d_obs) + 0.5 * width_m,
        )
        return adapter, True

    def _push_pose_sample(self, msg: PoseStamped):
        now_ns = self.get_clock().now().nanoseconds
        pose_ns = stamp_to_ns(msg.header.stamp)
        if pose_ns <= 0:
            pose_ns = now_ns
        self._pose_buffer.append((pose_ns, msg.pose))
        max_age_ns = int(max(0.5, self.cfg.pose_buffer_sec) * NS_PER_SEC)
        cutoff_ns = pose_ns - max_age_ns
        while self._pose_buffer and self._pose_buffer[0][0] < cutoff_ns:
            self._pose_buffer.popleft()

    def _resolve_pose_for_stamp(self, stamp):
        target_ns = stamp_to_ns(stamp)
        if target_ns <= 0:
            return self.pf_pose
        if not self._pose_buffer:
            return self.pf_pose

        tolerance_ns = int(max(0.0, self.cfg.pose_sync_tolerance_sec) * NS_PER_SEC)
        best_pose = None
        best_dt = None
        for pose_ns, pose in self._pose_buffer:
            dt = abs(pose_ns - target_ns)
            if best_dt is None or dt < best_dt:
                best_dt = dt
                best_pose = pose
        if best_pose is None:
            return None
        if best_dt is not None and best_dt > tolerance_ns:
            return None
        return best_pose

    def _traffic_color_cb(self, msg: Int32):
        now_ns = self.get_clock().now().nanoseconds
        color = int(msg.data)

        if color in (0, 1, 2):
            self.state.set_traffic_light_color(color)
            self._traffic_color_last_valid_ns = now_ns
            return

        if color == -1:
            # Hold the previous valid color for up to 1s to ride out short HSV
            # flicker. After the hold window, treat it as a real Unknown reset.
            if (
                self._traffic_color_last_valid_ns is not None
                and (now_ns - self._traffic_color_last_valid_ns)
                <= self._traffic_color_unknown_hold_ns
            ):
                return
            self.state.set_traffic_light_color(-1)
            return

        self.get_logger().warn(
            f"Ignoring invalid traffic color '{color}' from {self.traffic_color_topic}. Expected -1/0/1/2.",
            throttle_duration_sec=2.0,
        )

    def _stopline_points_cb(self, msg: PointCloud2):
        now_ns = self.get_clock().now().nanoseconds
        self._last_stopline_ns = now_ns
        self._stopline_min_x = self._nearest_stopline_x(msg)
        if not self._stopline_stop_ready(now_ns):
            return

        prev_stop_until_ns = self.state.state._stop_active_until_ns
        self.state.apply_traffic_light_stopline_stop(
            now_ns, self.cfg, stopline_stop_ready=True
        )
        self.state.apply_stopline_stop(now_ns, self.cfg, stopline_stop_ready=True)
        st = self.state.state
        if st._stop_active_until_ns > prev_stop_until_ns:
            reason = (
                "traffic light"
                if st._stop_hold_reason == LONGITUDINAL_REASON_TRAFFIC_LIGHT
                else "stop sign"
            )
            self.get_logger().info(
                f"{reason} STOP latched by stopline "
                f"(x={float(self._stopline_min_x):.3f}m, "
                f"hold={float(self.cfg.stop_hold_sec):.1f}s)"
            )
        elif (
            st.stop_sign_pending
            and (now_ns - self._last_stopline_pending_log_ns) > int(0.5 * NS_PER_SEC)
        ):
            self._last_stopline_pending_log_ns = now_ns
            self.get_logger().info(
                "Stopline ready while stop sign pending "
                f"(x={float(self._stopline_min_x):.3f}m, "
                f"confirm={st._stopline_stop_confirm_count}/"
                f"{int(self.cfg.stopline_confirm_frames)})"
            )
        elif (
            st.traffic_light_pending
            and (now_ns - self._last_traffic_light_stopline_pending_log_ns)
            > int(0.5 * NS_PER_SEC)
        ):
            self._last_traffic_light_stopline_pending_log_ns = now_ns
            self.get_logger().info(
                "Stopline ready while traffic light pending "
                f"(x={float(self._stopline_min_x):.3f}m, "
                f"confirm={st._traffic_light_stopline_confirm_count}/"
                f"{int(self.cfg.traffic_light_stopline_confirm_frames)})"
            )

    def _nearest_stopline_x(self, msg: PointCloud2) -> Optional[float]:
        x_field = next((f for f in msg.fields if f.name == "x"), None)
        y_field = next((f for f in msg.fields if f.name == "y"), None)
        if x_field is None or y_field is None:
            return None
        if x_field.datatype not in (PointField.FLOAT32, PointField.FLOAT64):
            return None
        if y_field.datatype not in (PointField.FLOAT32, PointField.FLOAT64):
            return None

        endian = ">" if msg.is_bigendian else "<"
        fmt_by_type = {PointField.FLOAT32: "f", PointField.FLOAT64: "d"}
        x_fmt = endian + fmt_by_type[x_field.datatype]
        y_fmt = endian + fmt_by_type[y_field.datatype]
        x_size = struct.calcsize(x_fmt)
        y_size = struct.calcsize(y_fmt)
        data = msg.data
        data_len = len(data)
        min_x = None

        x_min = float(self.cfg.stopline_min_x_m)
        x_max = float(self.cfg.stopline_max_x_m)
        y_half = float(self.cfg.stopline_y_half_m)
        width = int(msg.width)
        height = int(msg.height)
        point_step = int(msg.point_step)
        row_step = int(msg.row_step)
        if width <= 0 or height <= 0 or point_step <= 0 or row_step <= 0:
            return None

        for row in range(height):
            row_base = row * row_step
            for col in range(width):
                base = row_base + col * point_step
                x_off = base + int(x_field.offset)
                y_off = base + int(y_field.offset)
                if x_off + x_size > data_len or y_off + y_size > data_len:
                    continue
                x = struct.unpack_from(x_fmt, data, x_off)[0]
                y = struct.unpack_from(y_fmt, data, y_off)[0]
                if not (math.isfinite(x) and math.isfinite(y)):
                    continue
                if x_min <= x <= x_max and abs(y) <= y_half:
                    if x <= float(self.cfg.stopline_stop_x_m):
                        return float(x)
                    min_x = x if min_x is None else min(min_x, x)
        return None if min_x is None else float(min_x)

    def _stopline_stop_ready(self, now_ns: int) -> bool:
        if not (
            self.cfg.stop_sign_use_stopline_stop
            or self.cfg.traffic_light_use_stopline_stop
        ):
            return False
        if self._stopline_min_x is None or self._last_stopline_ns <= 0:
            return False
        timeout_ns = int(max(0.0, self.cfg.stopline_stale_timeout_sec) * NS_PER_SEC)
        if timeout_ns > 0 and (now_ns - self._last_stopline_ns) > timeout_ns:
            return False
        return float(self._stopline_min_x) <= float(self.cfg.stopline_stop_x_m)

    def _global_path_cb(self, msg: Path):
        new_cache = build_path_cache(msg, self.cfg.resample_ds)
        if new_cache is None:
            self.get_logger().warn(
                f"Ignoring invalid blocking reference path from "
                f"{self.blocking_reference_path_topic}: raw_poses={len(msg.poses or [])}",
                throttle_duration_sec=2.0,
            )
            return

        if not self._logged_blocking_reference_path:
            raw_count = len(msg.poses or [])
            resampled_count = len(new_cache.get("points", []) or [])
            s_list = new_cache.get("s") or []
            length_m = float(s_list[-1]) if len(s_list) >= 2 else 0.0
            self.get_logger().info(
                f"Received blocking reference path from {self.blocking_reference_path_topic}: "
                f"frame={new_cache.get('frame_id')} raw_poses={raw_count} "
                f"resampled_points={resampled_count} length={length_m:.2f}m"
            )
            self._logged_blocking_reference_path = True

        # v3 pattern: path 구조적 교체 여부를 raw /control_path pose 개수로 판정한다.
        # Resampled point 수는 patch ramp로 경로 길이가 조금만 바뀌어도 달라질 수 있다.
        # 그 값을 기준으로 seed를 reset하면 lane-change patch 직후 ego window가 path
        # 시작 2m 안 initial search로 떨어져 car_blocking_window가 사라진다.
        new_size = len(msg.poses or [])
        first_path = (self._prev_path_size < 0)
        size_changed = (not first_path) and (new_size != self._prev_path_size)

        if first_path or size_changed:
            self._last_car_seg = None
            self._last_car_s = None
            self._last_car_seg_update_ns = 0
            self._last_progress_car_seg = None
            self._last_progress_car_s = None
            self._last_progress_path_sig = None
            if size_changed:
                self.get_logger().info(
                    f"global_path structurally changed "
                    f"(prev_size={self._prev_path_size}, new_size={new_size}); "
                    "resetting projection seeds.",
                    throttle_duration_sec=1.0,
                )
        elif self._last_car_seg is not None:
            max_seg = max(0, len(new_cache.get("points", []) or []) - 2)
            if self._last_car_seg > max_seg:
                self._last_car_seg = max_seg

        self._prev_path_size = new_size
        self._global_path = new_cache
        self._last_global_ns = self.get_clock().now().nanoseconds

    def _get_blocking_reference_path(self):
        if self._global_path is not None:
            return self._global_path
        return None

    def _get_progress_path(self, reference_path):
        # Keep progress axis aligned with blocking/lock reference path.
        return reference_path

    def _path_signature(self, path_cache):
        if not isinstance(path_cache, dict):
            return None
        pts = path_cache.get("points")
        s_list = path_cache.get("s")
        frame_id = str(path_cache.get("frame_id") or "map")
        if not isinstance(pts, list) or not isinstance(s_list, list):
            return None
        n = len(pts)
        if n < 2 or len(s_list) != n:
            return None
        try:
            span_cm = int(round(float(s_list[-1]) * 100.0))
        except (TypeError, ValueError):
            return None
        sample_idx = sorted({0, n // 4, n // 2, (3 * n) // 4, n - 1})
        sig = [frame_id, n, span_cm]
        for idx in sample_idx:
            try:
                px, py = pts[idx]
                sig.append(int(round(float(px) * 100.0)))
                sig.append(int(round(float(py) * 100.0)))
            except (TypeError, ValueError, IndexError):
                return None
        return tuple(sig)

    def _reset_progress_tracking(self) -> None:
        self._last_progress_car_seg = None
        self._last_progress_car_s = None
        self._last_progress_path_sig = None

    def _build_projection_path(self, base_path, ego_s):
        if not bool(self.cfg.near_path_enabled):
            return base_path
        if base_path is None or ego_s is None:
            return base_path
        try:
            ego_s_f = float(ego_s)
        except (TypeError, ValueError):
            return base_path
        if not math.isfinite(ego_s_f):
            return base_path

        backtrack = max(
            0.0,
            float(self.cfg.near_path_backtrack_m),
            float(self.cfg.car_projection_backtrack_m),
        )
        forward = max(
            0.0,
            float(self.cfg.near_path_forward_m),
            float(self.cfg.car_projection_forward_m),
            float(self.cfg.car_blocking_s_max_m) + float(self.cfg.car_box_length_m) + 0.5,
        )
        sample_ds = max(0.01, float(self.cfg.near_path_resample_ds))
        near_path = build_near_path_cache(
            base_path,
            ego_s_f,
            backtrack,
            forward,
            sample_ds,
        )
        if near_path is None:
            return base_path

        s_list = near_path.get("s")
        if not isinstance(s_list, list) or len(s_list) < 2:
            return base_path
        if (float(s_list[-1]) - float(s_list[0])) < float(self.cfg.near_path_min_span_m):
            return base_path
        return near_path

    def _clear_vehicle_obstacles(self) -> None:
        self._latest_car_obstacles = []
        self._latest_blocking_vehicle = None
        self._last_car_obstacles_ns = 0
        self._car_blocking_window_debug = None
        self._car_blocking_window_debug_ns = 0
        self.state.state.return_path_stop_active = False

    def _extract_vehicle_obstacles(
        self,
        detections,
        path_cache,
        pose,
        det_frame: str,
        ego_s: float,
        ego_seg: int,
        stamp_ns: int,
        now_ns: int,
        suppress_blocking: bool = False,
        corridor_end_s=None,
    ):
        if path_cache is None or pose is None:
            self._clear_vehicle_obstacles()
            return None

        pts = path_cache["points"]
        s_list = path_cache["s"]
        segments = path_cache["segments"]
        frame_id = str(path_cache.get("frame_id") or "map")

        ego_xy = transform_to_path_frame(0.0, 0.0, frame_id, pose)
        if ego_xy is None:
            self._clear_vehicle_obstacles()
            return None

        # Heading consistency 가드: closed-loop 트랙에서 detection projection 이
        # 잘못된 segment 로 빨리는 것을 차단. 60° tolerance 는 PF yaw 노이즈 흡수.
        ref_yaw = quat_to_yaw(pose.orientation)
        heading_tol = math.radians(60.0)

        used_track_ids: set[int] = set()
        center_z = 0.5 * self.cfg.car_box_height_m
        lane_half = self.cfg.car_current_lane_half_width_m
        overlap_margin = self.cfg.car_width_overlap_margin_m
        vehicle_obstacles = []
        best_blocking = None
        best_key = None
        return_path_stop_active = False
        proj_min_seg = None
        proj_max_seg = None
        proj_min_s = None
        proj_max_s = None
        blocking_window_start_s = float(ego_s + self.cfg.car_min_s_ahead_m)
        blocking_window_end_s = float(ego_s + self.cfg.car_blocking_s_max_m)
        if corridor_end_s is not None:
            try:
                corridor_end_val = float(corridor_end_s)
            except (TypeError, ValueError):
                corridor_end_val = None
            if corridor_end_val is not None and math.isfinite(corridor_end_val):
                blocking_window_end_s = min(blocking_window_end_s, corridor_end_val)
        if blocking_window_end_s < blocking_window_start_s:
            blocking_window_end_s = blocking_window_start_s

        max_proj_dist = max(0.0, float(self.cfg.car_max_projection_distance_m))
        if bool(self.cfg.car_projection_use_path_order) and len(s_list) >= 2:
            min_s = float(s_list[0])
            max_s = float(s_list[-1])
            backtrack_m = max(0.0, float(self.cfg.car_projection_backtrack_m))
            forward_m = max(
                0.0,
                max(
                    float(self.cfg.car_projection_forward_m),
                    float(self.cfg.car_blocking_s_max_m) + float(self.cfg.car_box_length_m),
                ),
            )
            proj_min_s = max(min_s, float(ego_s) - backtrack_m)
            proj_max_s = min(max_s, float(ego_s) + forward_m)
            if corridor_end_s is not None:
                try:
                    corridor_end_val = float(corridor_end_s)
                except (TypeError, ValueError):
                    corridor_end_val = None
                if corridor_end_val is not None and math.isfinite(corridor_end_val):
                    proj_max_s = min(proj_max_s, corridor_end_val)
            start_idx = bisect.bisect_left(s_list, proj_min_s)
            end_idx = bisect.bisect_right(s_list, proj_max_s) - 1
            start_seg = max(0, min(len(s_list) - 2, start_idx - 1))
            end_seg = max(0, min(len(s_list) - 2, end_idx))
            if start_seg <= end_seg:
                proj_min_seg = int(start_seg)
                proj_max_seg = int(end_seg)

        def _project_anchor_with_fallback(px: float, py: float, seed_idx):
            primary = project_point_to_sd(
                pts,
                s_list,
                px,
                py,
                self.cfg.search_window,
                seed_idx,
                segments,
                proj_min_seg,
                proj_max_seg,
                ref_yaw=ref_yaw,
                heading_tol_rad=heading_tol,
            )
            need_fallback = primary is None
            if primary is not None:
                rel_s_primary = float(primary[0]) - float(ego_s)
                if rel_s_primary < self.cfg.car_min_s_ahead_m:
                    need_fallback = True
                elif max_proj_dist > 0.0 and abs(float(primary[1])) > max_proj_dist:
                    need_fallback = True
            if not need_fallback:
                return primary

            fallback = project_point_to_sd(
                pts,
                s_list,
                px,
                py,
                self.cfg.search_window,
                None,
                segments,
                None,
                None,
                ref_yaw=ref_yaw,
                heading_tol_rad=heading_tol,
            )
            if fallback is None:
                return primary
            if primary is None:
                return fallback

            rel_s_primary = float(primary[0]) - float(ego_s)
            rel_s_fallback = float(fallback[0]) - float(ego_s)
            primary_ok = rel_s_primary >= self.cfg.car_min_s_ahead_m and (
                max_proj_dist <= 0.0 or abs(float(primary[1])) <= max_proj_dist
            )
            fallback_ok = rel_s_fallback >= self.cfg.car_min_s_ahead_m and (
                max_proj_dist <= 0.0 or abs(float(fallback[1])) <= max_proj_dist
            )
            if fallback_ok and not primary_ok:
                return fallback
            fallback_d = abs(float(fallback[1]))
            primary_d = abs(float(primary[1]))
            lane_half = float(self.cfg.car_current_lane_half_width_m)
            # 코너에서 잘못된 세그먼트(곡선 이전 직선부)가 더 작은 d를 반환하는 경우를 방지한다.
            # 기존 로직(1e-6 epsilon)은 fallback d가 조금이라도 작으면 무조건 채택했는데,
            # 이로 인해 코너에서 옆 차선 차량이 d ≈ 0으로 잘못 계산되어 blocking 오탐 발생.
            # 개선 폭이 lane_half * 0.5 (=5cm) 이상일 때만 fallback을 채택한다.
            if (
                primary_d - fallback_d > lane_half * 0.5
                and (fallback_ok or not primary_ok)
            ):
                return fallback
            return primary

        def _project_center_with_fallback(px: float, py: float, seed_idx):
            primary = project_point_to_sd(
                pts,
                s_list,
                px,
                py,
                self.cfg.search_window,
                seed_idx,
                segments,
                proj_min_seg,
                proj_max_seg,
                ref_yaw=ref_yaw,
                heading_tol_rad=heading_tol,
            )
            need_fallback = primary is None or (
                max_proj_dist > 0.0 and abs(float(primary[1])) > max_proj_dist
            )
            if not need_fallback:
                return primary
            fallback = project_point_to_sd(
                pts,
                s_list,
                px,
                py,
                self.cfg.search_window,
                None,
                segments,
                None,
                None,
                ref_yaw=ref_yaw,
                heading_tol_rad=heading_tol,
            )
            if fallback is None:
                return primary
            if primary is None:
                return fallback
            if abs(float(fallback[1])) + 1e-6 < abs(float(primary[1])):
                return fallback
            return primary

        for det in detections:
            parsed = extract_class_id_and_score(det)
            if parsed is None:
                continue

            class_id, score = parsed
            if class_id != self.cfg.car_class_id:
                continue
            if score is not None and float(score) < self.cfg.car_min_score:
                continue

            x_in = float(det.bbox.center.position.x)
            y_in = float(det.bbox.center.position.y)
            if (
                self.cfg.car_require_forward_detection
                and det_frame == "base_link"
                and x_in < self.cfg.car_min_forward_x_m
            ):
                continue

            if det_frame in ("", "base_link"):
                anchor_xy = transform_to_path_frame(x_in, y_in, frame_id, pose)
            elif det_frame == frame_id:
                anchor_xy = (x_in, y_in)
            else:
                continue
            if anchor_xy is None:
                continue

            anchor_proj = _project_anchor_with_fallback(
                anchor_xy[0],
                anchor_xy[1],
                ego_seg,
            )
            if anchor_proj is None:
                continue

            s_anchor, d_anchor, seg_idx = anchor_proj
            if (s_anchor - ego_s) < self.cfg.car_min_s_ahead_m:
                continue
            if (
                max_proj_dist > 0.0
                and abs(d_anchor) > max_proj_dist
            ):
                continue

            yaw = tangent_yaw_from_segment(path_cache, seg_idx)
            if yaw is None:
                continue

            # Use the projected detection point directly for lane/window gating.
            center_x = float(anchor_xy[0])
            center_y = float(anchor_xy[1])
            s_center = float(s_anchor)
            d_center = float(d_anchor)
            center_seg = int(seg_idx)

            range_m = math.hypot(center_x - ego_xy[0], center_y - ego_xy[1])
            if self.cfg.car_max_range_m > 0.0 and range_m > self.cfg.car_max_range_m:
                continue

            # Point-ROI Trigger: ID 매칭/프레임 카운트 없이 즉시 confirmed.
            # d 안정화 LPF도 제거 — 횡방향 노이즈는 ROI 판정보다 작으므로 문제 없음.
            track_id = 0
            seen_count = 1
            confirmed = True
            d_for_lane = d_center
            prev_in_current_lane = False
            lane_hyst = 0.0

            half_length = 0.5 * self.cfg.car_box_length_m
            half_width = 0.5 * self.cfg.car_box_width_m
            s_rear = s_center - half_length
            s_front = s_center + half_length
            d_right = d_for_lane - half_width
            d_left = d_for_lane + half_width
            if s_center > blocking_window_end_s:
                continue
            in_current_lane = point_in_lane_band(
                d_for_lane,
                0.0,
                lane_half + (lane_hyst if prev_in_current_lane else 0.0),
                overlap_margin,
            )
            in_left_lane = point_in_lane_band(
                d_for_lane,
                self.cfg.lane_width_m,
                lane_half,
                overlap_margin,
            )
            in_right_lane = point_in_lane_band(
                d_for_lane,
                -self.cfg.lane_width_m,
                lane_half,
                overlap_margin,
            )
            raw_current_path_blocking = bool(
                in_current_lane
                and s_center >= blocking_window_start_s
                and s_center <= blocking_window_end_s
            )
            return_path_stop_candidate = bool(
                getattr(self.cfg, "return_path_stop_during_suppress_enabled", True)
                and suppress_blocking
                and raw_current_path_blocking
                and (s_center - ego_s) <= self.cfg.car_stop_s_max_m
            )
            return_path_stop_active = (
                return_path_stop_active or return_path_stop_candidate
            )
            blocking_candidate = raw_current_path_blocking
            if suppress_blocking:
                blocking_candidate = False
            # stop은 blocking의 부분집합. ROI 재판정이 아니라 "근접 여부" 1회 비교.
            stop_candidate = bool(
                blocking_candidate
                and (s_center - ego_s) <= self.cfg.car_stop_s_max_m
            )
            confidence = float(score) if score is not None else 0.0
            class_name = (
                CUSTOM_CLASS_NAMES[class_id]
                if 0 <= class_id < len(CUSTOM_CLASS_NAMES)
                else str(class_id)
            )
            obstacle = VehicleObstacle(
                track_id=int(track_id),
                class_id=int(class_id),
                class_name=str(class_name),
                confidence=confidence,
                x_local=float(center_x),
                y_local=float(center_y),
                z_local=float(center_z),
                depth=float(range_m),
                s_obs=float(s_center),
                d_obs=float(d_for_lane),
                width_est=float(self.cfg.car_box_width_m),
                length_est=float(self.cfg.car_box_length_m),
                blocking_candidate=bool(blocking_candidate),
                stop_candidate=bool(stop_candidate),
                ignore_for_lateral=bool(not confirmed),
                in_current_lane_band=bool(in_current_lane),
                in_left_lane_band=bool(in_left_lane),
                in_right_lane_band=bool(in_right_lane),
                confirmed=bool(confirmed),
                seen_count=int(seen_count),
                yaw=float(yaw),
                range_m=float(range_m),
                s_anchor=float(s_anchor),
                d_anchor=float(d_anchor),
                s_rear=float(s_rear),
                s_front=float(s_front),
                d_right=float(d_right),
                d_left=float(d_left),
            )
            vehicle_obstacles.append(obstacle)

            if not obstacle.blocking_candidate:
                continue
            rel_s = max(0.0, obstacle.s_obs - float(ego_s))
            key = (rel_s, abs(float(obstacle.d_obs)), -float(obstacle.confidence))
            if best_key is None or key < best_key:
                best_key = key
                best_blocking = obstacle

        self._latest_car_obstacles = vehicle_obstacles
        self._latest_blocking_vehicle = best_blocking  # Point-ROI Trigger용
        self._last_car_obstacles_ns = int(now_ns)
        self.state.state.return_path_stop_active = bool(return_path_stop_active)
        self._car_blocking_window_debug = {
            "path_cache": path_cache,
            "ego_s": float(ego_s),
            "window_start_s": float(blocking_window_start_s),
            "window_end_s": float(blocking_window_end_s),
            "lane_half_width": float(
                self.cfg.car_current_lane_half_width_m
                + self.cfg.car_width_overlap_margin_m
            ),
            "vehicle_obstacles": list(vehicle_obstacles),
            "best_track_id": (
                int(best_blocking.track_id) if best_blocking is not None else -1
            ),
            "projection_min_seg": (
                int(proj_min_seg) if proj_min_seg is not None else -1
            ),
            "projection_max_seg": (
                int(proj_max_seg) if proj_max_seg is not None else -1
            ),
            "projection_min_s": (
                float(proj_min_s) if proj_min_s is not None else float("nan")
            ),
            "projection_max_s": (
                float(proj_max_s) if proj_max_s is not None else float("nan")
            ),
            "corridor_end_s": (
                float(corridor_end_s)
                if corridor_end_s is not None
                else float("nan")
            ),
        }
        self._car_blocking_window_debug_ns = int(now_ns)
        return best_blocking

    def _car_obstacles_fresh(self, now_ns: int) -> bool:
        if self._last_car_obstacles_ns <= 0:
            return False
        freshness_sec = max(
            0.1,
            self.cfg.detections_timeout_sec,
            self.cfg.locked_obstacle_timeout_sec,
        )
        return (now_ns - self._last_car_obstacles_ns) <= int(freshness_sec * 1e9)

    def _lock_request_alive(self, now_ns: int) -> bool:
        if not self._lock_requested:
            return False
        if self.cfg.lock_on_start_timeout_sec <= 0.0:
            return True
        if self._lock_request_start_ns <= 0:
            return True
        return (now_ns - self._lock_request_start_ns) <= int(
            self.cfg.lock_on_start_timeout_sec * 1e9
        )

    def _select_lock_candidate(self, ego_s: float, now_ns: int):
        if not self._car_obstacles_fresh(now_ns):
            return None

        min_rel_s = max(0.0, self.cfg.original_lane_forward_check_s_min)
        max_rel_s = max(min_rel_s, self.cfg.locked_obstacle_candidate_s_max)

        strict_best = None
        strict_key = None
        relaxed_best = None
        relaxed_key = None
        window_start = float(ego_s) + min_rel_s
        window_end = float(ego_s) + max_rel_s

        for obs in self._latest_car_obstacles:
            if not bool(obs.confirmed) or bool(obs.ignore_for_lateral):
                continue

            if not (window_start <= float(obs.s_obs) <= window_end):
                continue

            rel_s = max(0.0, float(obs.s_obs) - float(ego_s))
            abs_d = abs(float(obs.d_obs))
            candidate_key = (rel_s, abs_d, -float(obs.confidence))

            if bool(obs.blocking_candidate) and bool(obs.in_current_lane_band):
                if strict_key is None or candidate_key < strict_key:
                    strict_best = obs
                    strict_key = candidate_key
                continue

            if bool(obs.in_current_lane_band) and (
                relaxed_key is None or candidate_key < relaxed_key
            ):
                relaxed_best = obs
                relaxed_key = candidate_key

        return strict_best if strict_best is not None else relaxed_best

    def _find_locked_obstacle(self, track_id: int, now_ns: int):
        if track_id < 0 or not self._car_obstacles_fresh(now_ns):
            return None
        for obs in self._latest_car_obstacles:
            if int(obs.track_id) == int(track_id):
                return obs
        return None

    def _update_original_lane_clear(self, now_ns: int) -> None:
        st = self.state.state
        if not st._has_car_s or not self._car_obstacles_fresh(now_ns):
            st.original_lane_clear_count = 0
            st.original_lane_front_clear = False
            return

        ego_s = float(st.car_s)
        blocked = False
        window_start = ego_s + self.cfg.original_lane_forward_check_s_min
        window_end = ego_s + self.cfg.original_lane_forward_check_s_max

        for obs in self._latest_car_obstacles:
            if not bool(obs.confirmed) or bool(obs.ignore_for_lateral):
                continue
            if not bool(obs.in_current_lane_band):
                continue
            if not (window_start <= float(obs.s_obs) <= window_end):
                continue
            blocked = True
            break

        if blocked:
            st.original_lane_clear_count = 0
        else:
            st.original_lane_clear_count += 1
        st.original_lane_front_clear = (
            st.original_lane_clear_count
            >= max(1, self.cfg.original_lane_clear_confirm_frames)
        )

    def _apply_obstacle_trigger(self, now_ns: int) -> None:
        """
        Point-ROI Trigger: Hold-Timer 기반 locked obstacle 상태 관리.
        ID 매칭 / stale-clear 없음. 감지 miss 시 obstacle_hold_sec 동안 상태 유지.
        """
        st = self.state.state
        hold_ns = int(max(0.0, self.cfg.obstacle_hold_sec) * NS_PER_SEC)
        suppress_blocking = self._is_car_blocking_suppressed(now_ns)

        # 현재 프레임에서 best blocking vehicle 가져오기 (freshness 포함)
        best = (
            self._latest_blocking_vehicle
            if (self._car_obstacles_fresh(now_ns) and not suppress_blocking)
            else None
        )

        if best is not None:
            # ROI 안에 Detection → 즉시 locked 상태 업데이트
            st.locked_obstacle_active = True
            st.locked_track_id = 0  # ID tracking 없음: 항상 0
            st.locked_s_obs = float(best.s_obs)
            st.locked_d_obs = float(best.d_obs)
            st.locked_x = float(best.x_local)
            st.locked_y = float(best.y_local)
            st.locked_z = float(best.z_local)
            st.locked_width_est = float(self.cfg.car_box_width_m)
            st.locked_length_est = float(self.cfg.car_box_length_m)
            st.locked_yaw = float(best.yaw)
            st.locked_seen_count = 1
            st.locked_confirmed = True
            st.locked_range_m = float(best.range_m)
            st.locked_confidence = float(best.confidence)
            st.locked_class_name = str(best.class_name)
            st.locked_last_seen_ns = now_ns
            st.locked_obstacle_stale = False
            st.locked_passed = False
            st.locked_stop_candidate = bool(best.stop_candidate)
            if not st.locked_start_ns:
                st.locked_start_ns = now_ns
            self.get_logger().info(
                f"Obstacle trigger: s={st.locked_s_obs:.2f} d={st.locked_d_obs:.2f}",
                throttle_duration_sec=1.0,
            )
        elif st.locked_obstacle_active:
            # suppress_blocking이 True여도 즉시 clear하지 않는다. 이유:
            # suppress는 lane_change_command 발행 "직후"부터 8초간 True라서
            # obstacle_path_patcher(20Hz 타이머)가 locked=True를 관측하기 전에
            # 28ms 만에 False로 뒤집히는 race condition이 있었음.
            # 대신 obstacle_hold_sec(기본 4초) 자연 timeout으로 해제. 이 시간이면
            # patcher가 patch를 활성화하고 maneuver 시작하기에 충분.
            elapsed_ns = now_ns - st.locked_last_seen_ns
            if hold_ns <= 0 or elapsed_ns > hold_ns:
                self._clear_locked_obstacle_state("hold expired")

    def _status_frame_id(self):
        if self._global_path is not None:
            return self._global_path["frame_id"]
        return "map"

    def _record_locked_obstacle_history(self, obstacle, now_ns: int) -> None:
        if not self.persist_locked_obstacle_history:
            return
        if self.locked_obstacle_history_max_markers <= 0:
            return

        entry = {
            "track_id": int(obstacle.track_id),
            "x": float(obstacle.x_local),
            "y": float(obstacle.y_local),
            "z": float(obstacle.z_local),
            "yaw": float(obstacle.yaw),
            "s_obs": float(obstacle.s_obs),
            "d_obs": float(obstacle.d_obs),
            "stamp_ns": int(now_ns),
        }
        self._locked_obstacle_history.append(entry)
        if len(self._locked_obstacle_history) > self.locked_obstacle_history_max_markers:
            self._locked_obstacle_history = self._locked_obstacle_history[
                -self.locked_obstacle_history_max_markers :
            ]

    def _publish_locked_obstacle_markers(self, stamp) -> None:
        if self.locked_obstacle_marker_pub is None:
            return
        if self.locked_obstacle_marker_pub.get_subscription_count() == 0:
            return

        st = self.state.state
        frame_id = self._status_frame_id()
        markers = MarkerArray()
        use_fixed_box = bool(self.cfg.locked_marker_use_fixed_box)
        default_len = float(self.cfg.car_box_length_m)
        default_wid = float(self.cfg.car_box_width_m)
        default_hgt = float(self.cfg.car_box_height_m)

        for idx, hist in enumerate(self._locked_obstacle_history):
            base_id = 100 + idx * 10

            if use_fixed_box:
                hist_len = float(self.cfg.locked_marker_box_length_m)
                hist_wid = float(self.cfg.locked_marker_box_width_m)
                hist_hgt = float(self.cfg.locked_marker_box_height_m)
            else:
                hist_len = default_len
                hist_wid = default_wid
                hist_hgt = default_hgt

            hist_marker = Marker()
            hist_marker.header.frame_id = frame_id
            hist_marker.header.stamp = stamp
            hist_marker.ns = "locked_obstacle_history"
            hist_marker.id = base_id
            hist_marker.type = Marker.CUBE
            hist_marker.action = Marker.ADD
            hist_marker.pose.position.x = float(hist["x"])
            hist_marker.pose.position.y = float(hist["y"])
            hist_marker.pose.position.z = max(0.5 * hist_hgt, float(hist["z"]))
            hist_half_yaw = 0.5 * float(hist["yaw"])
            hist_marker.pose.orientation.z = math.sin(hist_half_yaw)
            hist_marker.pose.orientation.w = math.cos(hist_half_yaw)
            hist_marker.scale.x = hist_len
            hist_marker.scale.y = hist_wid
            hist_marker.scale.z = hist_hgt
            hist_marker.color.a = 0.9
            hist_marker.color.r = 0.1
            hist_marker.color.g = 0.8
            hist_marker.color.b = 1.0
            markers.markers.append(hist_marker)

            hist_text = Marker()
            hist_text.header.frame_id = frame_id
            hist_text.header.stamp = stamp
            hist_text.ns = "locked_obstacle_history"
            hist_text.id = base_id + 1
            hist_text.type = Marker.TEXT_VIEW_FACING
            hist_text.action = Marker.ADD
            hist_text.pose.position.x = float(hist["x"])
            hist_text.pose.position.y = float(hist["y"])
            hist_text.pose.position.z = max(0.03, float(hist["z"])) + 0.12
            hist_text.pose.orientation.w = 1.0
            hist_text.scale.z = 0.09
            hist_text.color.a = 0.98
            hist_text.color.r = 0.9
            hist_text.color.g = 1.0
            hist_text.color.b = 1.0
            hist_text.text = (
                f"LOCK-HIST id={int(hist['track_id'])} "
                f"s={float(hist['s_obs']):.2f} d={float(hist['d_obs']):.2f}"
            )
            markers.markers.append(hist_text)

        if not st.locked_obstacle_active:
            for marker_id in (0, 1, 2):
                delete_marker = Marker()
                delete_marker.header.frame_id = frame_id
                delete_marker.header.stamp = stamp
                delete_marker.ns = "locked_obstacle"
                delete_marker.id = marker_id
                delete_marker.action = Marker.DELETE
                markers.markers.append(delete_marker)
            self.locked_obstacle_marker_pub.publish(markers)
            return

        if st.locked_obstacle_stale:
            base_r, base_g, base_b = 1.0, 0.55, 0.1
        elif st.locked_passed:
            base_r, base_g, base_b = 0.2, 0.9, 0.2
        else:
            base_r, base_g, base_b = 1.0, 0.15, 0.15

        lifetime_sec = 0.3
        if use_fixed_box:
            box_length_m = float(self.cfg.locked_marker_box_length_m)
            box_width_m = float(self.cfg.locked_marker_box_width_m)
            box_height_m = float(self.cfg.locked_marker_box_height_m)
        else:
            box_length_m = max(0.01, float(st.locked_length_est))
            box_width_m = max(0.01, float(st.locked_width_est))
            box_height_m = default_hgt

        locked_box = Marker()
        locked_box.header.frame_id = frame_id
        locked_box.header.stamp = stamp
        locked_box.ns = "locked_obstacle"
        locked_box.id = 0
        locked_box.type = Marker.CUBE
        locked_box.action = Marker.ADD
        locked_box.pose.position.x = float(st.locked_x)
        locked_box.pose.position.y = float(st.locked_y)
        locked_box.pose.position.z = max(0.5 * box_height_m, float(st.locked_z))
        half_yaw = 0.5 * float(st.locked_yaw)
        locked_box.pose.orientation.z = math.sin(half_yaw)
        locked_box.pose.orientation.w = math.cos(half_yaw)
        locked_box.scale.x = box_length_m
        locked_box.scale.y = box_width_m
        locked_box.scale.z = box_height_m
        locked_box.color.a = 0.95
        locked_box.color.r = base_r
        locked_box.color.g = base_g
        locked_box.color.b = base_b
        locked_box.lifetime.sec = int(lifetime_sec)
        locked_box.lifetime.nanosec = int((lifetime_sec - int(lifetime_sec)) * 1e9)
        markers.markers.append(locked_box)

        arrow = Marker()
        arrow.header.frame_id = frame_id
        arrow.header.stamp = stamp
        arrow.ns = "locked_obstacle"
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.position.x = float(st.locked_x)
        arrow.pose.position.y = float(st.locked_y)
        arrow.pose.position.z = max(0.5 * box_height_m, float(st.locked_z)) + 0.04
        arrow.pose.orientation.z = math.sin(half_yaw)
        arrow.pose.orientation.w = math.cos(half_yaw)
        arrow.scale.x = 0.22
        arrow.scale.y = 0.04
        arrow.scale.z = 0.05
        arrow.color.a = 0.95
        arrow.color.r = 1.0
        arrow.color.g = 0.95
        arrow.color.b = 0.15
        arrow.lifetime.sec = int(lifetime_sec)
        arrow.lifetime.nanosec = int((lifetime_sec - int(lifetime_sec)) * 1e9)
        markers.markers.append(arrow)

        text = Marker()
        text.header.frame_id = frame_id
        text.header.stamp = stamp
        text.ns = "locked_obstacle"
        text.id = 2
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = float(st.locked_x)
        text.pose.position.y = float(st.locked_y)
        text.pose.position.z = max(0.5 * box_height_m, float(st.locked_z)) + 0.18
        text.pose.orientation.w = 1.0
        text.scale.z = 0.09
        text.color.a = 0.98
        text.color.r = 1.0
        text.color.g = 1.0
        text.color.b = 1.0
        status = []
        if st.locked_passed:
            status.append("PASSED")
        else:
            status.append("LOCKED")
        if st.locked_obstacle_stale:
            status.append("STALE")
        text.text = (
            f"{'/'.join(status)} id={st.locked_track_id} "
            f"s={st.locked_s_obs:.2f} d={st.locked_d_obs:.2f} "
            f"L={box_length_m:.2f} W={box_width_m:.2f}"
        )
        text.lifetime.sec = int(lifetime_sec)
        text.lifetime.nanosec = int((lifetime_sec - int(lifetime_sec)) * 1e9)
        markers.markers.append(text)

        self.locked_obstacle_marker_pub.publish(markers)

    def _marker_point(self, x: float, y: float, z: float = 0.03) -> Point:
        pt = Point()
        pt.x = float(x)
        pt.y = float(y)
        pt.z = float(z)
        return pt

    def _apply_marker_lifetime(self, marker: Marker, lifetime_sec: float) -> None:
        if lifetime_sec <= 0.0:
            return
        marker.lifetime.sec = int(lifetime_sec)
        marker.lifetime.nanosec = int((lifetime_sec - int(lifetime_sec)) * 1e9)

    def _sd_to_xy(self, path_cache, s_query: float, d_query: float):
        pts = path_cache.get("points")
        s_list = path_cache.get("s")
        if not isinstance(pts, list) or not isinstance(s_list, list):
            return None
        sampled = sample_point_tangent_at_s(pts, s_list, float(s_query))
        if sampled is None:
            return None
        cx, cy, tx, ty, seg_idx = sampled
        ox, oy = offset_point_with_normal(cx, cy, tx, ty, float(d_query))
        return ox, oy, seg_idx

    def _car_blocking_reason(
        self,
        obs,
        window_start_s: float,
        window_end_s: float,
    ) -> str:
        if not bool(obs.in_current_lane_band):
            return "lane_miss"
        if float(obs.s_obs) < float(window_start_s):
            return "behind_start"
        if float(obs.s_obs) > float(window_end_s):
            return "past_end"
        if not bool(obs.confirmed):
            return "unconfirmed"
        return "pass"

    def _publish_car_blocking_window_markers(self, stamp, now_ns: int) -> None:
        if self.car_blocking_window_marker_pub is None:
            return
        if self.car_blocking_window_marker_pub.get_subscription_count() == 0:
            return

        frame_id = self._status_frame_id()

        # ── 방안 A (pull 모델): 창 기하학은 최신 /control_path + 현재 pf_pose에서
        #    즉석 계산. Detection callback의 스냅샷(_car_blocking_window_debug)에
        #    의존하지 않음. Detection이 잠깐 skip되더라도 창은 항상 차량 따라감.
        #    lookahead 구조와 동일한 원리. 상세:
        #    0422_research/lookahead_vs_car_blocking_window_architecture.md
        path_cache = self._global_path
        if not isinstance(path_cache, dict):
            return

        pts = path_cache.get("points")
        s_list = path_cache.get("s")
        frame_id = str(path_cache.get("frame_id") or frame_id)
        if (
            not isinstance(pts, list)
            or not isinstance(s_list, list)
            or len(pts) < 2
            or len(s_list) < 2
        ):
            return

        # 현재 pf_pose로 ego_s fresh projection. 감지 state 의존 없음.
        pose_for_window = self.pf_pose
        if pose_for_window is None:
            return
        inputs = self._resolve_projection_inputs(path_cache, now_ns)
        if inputs["mode"] == "disabled":
            return
        bounds = inputs["bounds"]
        if bounds is not None:
            ego_proj = project_vehicle_to_path(
                path_cache, pose_for_window, self.cfg, inputs["seed"],
                min_seg_idx=bounds[0], max_seg_idx=bounds[1],
            )
        else:
            ego_proj = project_vehicle_to_path(
                path_cache, pose_for_window, self.cfg, inputs["seed"]
            )
        if ego_proj is None:
            return
        ego_s = float(ego_proj[0])
        self._update_car_seed(int(ego_proj[1]), ego_s, now_ns)

        lifetime_sec = max(0.0, float(self.cfg.car_blocking_window_lifetime_sec))
        # Keep markers alive for at least two publish cycles to avoid visual flicker
        # when callback/timer jitter temporarily lowers effective rate.
        min_lifetime_sec = 2.0 / max(1.0, float(self.publish_rate_hz))
        lifetime_sec = max(lifetime_sec, min_lifetime_sec)
        sample_ds = max(0.01, float(self.cfg.car_blocking_window_ds))
        lane_half = max(
            0.0,
            float(self.cfg.car_current_lane_half_width_m)
            + float(self.cfg.car_width_overlap_margin_m),
        )

        # 창 경계: 차량 앞 car_min_s_ahead_m ~ car_blocking_s_max_m 범위.
        # Detection 로직과 동일 공식이므로 _extract_vehicle_obstacles가 보는 범위와
        # 일치 (단 ego_s가 약간 다를 수 있음 — render-time vs detection-time).
        window_start_s = max(
            float(s_list[0]),
            ego_s + float(self.cfg.car_min_s_ahead_m),
        )
        window_end_s = min(
            float(s_list[-1]),
            ego_s + float(self.cfg.car_blocking_s_max_m),
        )
        if window_end_s <= window_start_s + 1e-6:
            return

        s_samples = [window_start_s]
        s_curr = window_start_s
        while s_curr + sample_ds < window_end_s:
            s_curr += sample_ds
            s_samples.append(s_curr)
        if s_samples[-1] < window_end_s:
            s_samples.append(window_end_s)

        left_pts = []
        right_pts = []
        idx_start = None
        idx_end = None
        for s_query in s_samples:
            sampled = sample_point_tangent_at_s(pts, s_list, s_query)
            if sampled is None:
                continue
            cx, cy, tx, ty, seg_idx = sampled
            lx, ly = offset_point_with_normal(cx, cy, tx, ty, lane_half)
            rx, ry = offset_point_with_normal(cx, cy, tx, ty, -lane_half)
            left_pts.append(self._marker_point(lx, ly))
            right_pts.append(self._marker_point(rx, ry))
            if idx_start is None:
                idx_start = int(seg_idx)
            idx_end = int(seg_idx)

        if len(left_pts) < 2 or len(right_pts) < 2:
            return

        markers = MarkerArray()
        delete_all = Marker()
        delete_all.header.frame_id = frame_id
        delete_all.header.stamp = stamp
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        left_line = Marker()
        left_line.header.frame_id = frame_id
        left_line.header.stamp = stamp
        left_line.ns = "car_blocking_window"
        left_line.id = 0
        left_line.type = Marker.LINE_STRIP
        left_line.action = Marker.ADD
        left_line.scale.x = 0.015
        left_line.color.a = 0.95
        left_line.color.r = 0.1
        left_line.color.g = 0.6
        left_line.color.b = 1.0
        left_line.points = left_pts
        self._apply_marker_lifetime(left_line, lifetime_sec)
        markers.markers.append(left_line)

        right_line = Marker()
        right_line.header.frame_id = frame_id
        right_line.header.stamp = stamp
        right_line.ns = "car_blocking_window"
        right_line.id = 1
        right_line.type = Marker.LINE_STRIP
        right_line.action = Marker.ADD
        right_line.scale.x = 0.015
        right_line.color.a = 0.95
        right_line.color.r = 0.1
        right_line.color.g = 0.6
        right_line.color.b = 1.0
        right_line.points = right_pts
        self._apply_marker_lifetime(right_line, lifetime_sec)
        markers.markers.append(right_line)

        fill = Marker()
        fill.header.frame_id = frame_id
        fill.header.stamp = stamp
        fill.ns = "car_blocking_window"
        fill.id = 2
        fill.type = Marker.TRIANGLE_LIST
        fill.action = Marker.ADD
        fill.color.a = 0.18
        fill.color.r = 0.1
        fill.color.g = 0.5
        fill.color.b = 1.0
        for i in range(len(left_pts) - 1):
            a = left_pts[i]
            b = right_pts[i]
            c = left_pts[i + 1]
            d = right_pts[i + 1]
            fill.points.extend([a, b, c, c, b, d])
        self._apply_marker_lifetime(fill, lifetime_sec)
        markers.markers.append(fill)

        start_gate = Marker()
        start_gate.header.frame_id = frame_id
        start_gate.header.stamp = stamp
        start_gate.ns = "car_blocking_window"
        start_gate.id = 3
        start_gate.type = Marker.LINE_LIST
        start_gate.action = Marker.ADD
        start_gate.scale.x = 0.02
        start_gate.color.a = 1.0
        start_gate.color.r = 0.1
        start_gate.color.g = 1.0
        start_gate.color.b = 0.95
        start_gate.points = [right_pts[0], left_pts[0]]
        self._apply_marker_lifetime(start_gate, lifetime_sec)
        markers.markers.append(start_gate)

        end_gate = Marker()
        end_gate.header.frame_id = frame_id
        end_gate.header.stamp = stamp
        end_gate.ns = "car_blocking_window"
        end_gate.id = 4
        end_gate.type = Marker.LINE_LIST
        end_gate.action = Marker.ADD
        end_gate.scale.x = 0.02
        end_gate.color.a = 1.0
        end_gate.color.r = 0.1
        end_gate.color.g = 1.0
        end_gate.color.b = 0.95
        end_gate.points = [right_pts[-1], left_pts[-1]]
        self._apply_marker_lifetime(end_gate, lifetime_sec)
        markers.markers.append(end_gate)

        info = Marker()
        info.header.frame_id = frame_id
        info.header.stamp = stamp
        info.ns = "car_blocking_window"
        info.id = 5
        info.type = Marker.TEXT_VIEW_FACING
        info.action = Marker.ADD
        info.pose.position.x = 0.5 * (left_pts[0].x + right_pts[0].x)
        info.pose.position.y = 0.5 * (left_pts[0].y + right_pts[0].y)
        info.pose.position.z = 0.18
        info.pose.orientation.w = 1.0
        info.scale.z = 0.08
        info.color.a = 0.98
        info.color.r = 0.95
        info.color.g = 1.0
        info.color.b = 1.0
        info.text = (
            "blocking_window "
            f"s=[{window_start_s:.2f},{window_end_s:.2f}] "
            f"idx=[{idx_start if idx_start is not None else -1},"
            f"{idx_end if idx_end is not None else -1}]"
        )
        self._apply_marker_lifetime(info, lifetime_sec)
        markers.markers.append(info)

        # Obstacle footprint: detection 스냅샷이 있고 fresh할 때만 렌더.
        # 창 자체는 위에서 pull 방식으로 항상 그리므로, detection이 잠깐
        # skip되면 footprint만 일시 사라졌다가 다음 detection에 복귀.
        dbg = self._car_blocking_window_debug
        dbg_fresh = (
            dbg is not None
            and self._car_blocking_window_debug_ns > 0
            and (now_ns - self._car_blocking_window_debug_ns)
            <= int(max(0.2, float(self.cfg.detections_timeout_sec)) * 1e9)
        )
        obstacles = (dbg.get("vehicle_obstacles") or []) if dbg_fresh else []
        best_track_id = int(dbg.get("best_track_id", -1)) if dbg_fresh else -1
        show_rejected = bool(self.cfg.car_blocking_window_show_rejected)
        out_idx = 0
        for obs in obstacles:
            is_best = (
                int(obs.track_id) == best_track_id
                and bool(obs.blocking_candidate)
                and bool(obs.confirmed)
            )
            if not show_rejected and not (bool(obs.blocking_candidate) or is_best):
                continue

            rr = self._sd_to_xy(path_cache, float(obs.s_rear), float(obs.d_right))
            rl = self._sd_to_xy(path_cache, float(obs.s_rear), float(obs.d_left))
            fl = self._sd_to_xy(path_cache, float(obs.s_front), float(obs.d_left))
            fr = self._sd_to_xy(path_cache, float(obs.s_front), float(obs.d_right))
            if rr is None or rl is None or fl is None or fr is None:
                continue

            rr_pt = self._marker_point(rr[0], rr[1], 0.04)
            rl_pt = self._marker_point(rl[0], rl[1], 0.04)
            fl_pt = self._marker_point(fl[0], fl[1], 0.04)
            fr_pt = self._marker_point(fr[0], fr[1], 0.04)

            if is_best:
                color = (0.1, 1.0, 0.2, 0.98)
            elif bool(obs.blocking_candidate) and bool(obs.confirmed):
                color = (1.0, 0.15, 0.15, 0.95)
            elif bool(obs.blocking_candidate):
                color = (1.0, 0.55, 0.1, 0.9)
            elif bool(obs.in_current_lane_band):
                color = (1.0, 0.9, 0.1, 0.85)
            else:
                color = (0.62, 0.62, 0.62, 0.75)

            base_id = 1000 + out_idx * 10
            outline = Marker()
            outline.header.frame_id = frame_id
            outline.header.stamp = stamp
            outline.ns = "car_blocking_footprint"
            outline.id = base_id
            outline.type = Marker.LINE_STRIP
            outline.action = Marker.ADD
            outline.scale.x = 0.012
            outline.color.r = color[0]
            outline.color.g = color[1]
            outline.color.b = color[2]
            outline.color.a = color[3]
            outline.points = [rr_pt, rl_pt, fl_pt, fr_pt, rr_pt]
            self._apply_marker_lifetime(outline, lifetime_sec)
            markers.markers.append(outline)

            text = Marker()
            text.header.frame_id = frame_id
            text.header.stamp = stamp
            text.ns = "car_blocking_footprint"
            text.id = base_id + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = float(obs.x_local)
            text.pose.position.y = float(obs.y_local)
            text.pose.position.z = max(0.08, float(obs.z_local) + 0.10)
            text.pose.orientation.w = 1.0
            text.scale.z = 0.065
            text.color.a = 0.98
            text.color.r = color[0]
            text.color.g = color[1]
            text.color.b = color[2]
            reason = self._car_blocking_reason(obs, window_start_s, window_end_s)
            text.text = (
                f"id={int(obs.track_id)} "
                f"s=[{float(obs.s_rear):.2f},{float(obs.s_front):.2f}] "
                f"d={float(obs.d_obs):.2f} "
                f"blk={int(bool(obs.blocking_candidate))} "
                f"conf={int(bool(obs.confirmed))} "
                f"reason={reason}"
            )
            self._apply_marker_lifetime(text, lifetime_sec)
            markers.markers.append(text)
            out_idx += 1

        self.car_blocking_window_marker_pub.publish(markers)

    def _publish_locked_obstacle_state(self, stamp) -> None:
        if self.locked_obstacle_state_pub is None:
            return

        st = self.state.state
        msg = ObstacleState()
        msg.header.stamp = stamp
        msg.header.frame_id = self._status_frame_id()

        if not st.locked_obstacle_active:
            msg.track_id = -1
            msg.class_id = -1
            msg.class_name = ""
            msg.confidence = 0.0
            msg.width_est = 0.0
            msg.length_est = 0.0
            msg.confirmed = False
            msg.seen_count = 0
            msg.yaw = 0.0
            msg.range_m = 0.0
            self.locked_obstacle_state_pub.publish(msg)
            return

        in_current_lane = overlaps_lane_band(
            st.locked_d_obs,
            st.locked_width_est,
            0.0,
            self.cfg.car_current_lane_half_width_m,
            self.cfg.car_width_overlap_margin_m,
            self.cfg.car_min_lane_overlap_m,
        )
        in_left_lane = overlaps_lane_band(
            st.locked_d_obs,
            st.locked_width_est,
            self.cfg.lane_width_m,
            self.cfg.car_current_lane_half_width_m,
            self.cfg.car_width_overlap_margin_m,
            self.cfg.car_min_lane_overlap_m,
        )
        in_right_lane = overlaps_lane_band(
            st.locked_d_obs,
            st.locked_width_est,
            -self.cfg.lane_width_m,
            self.cfg.car_current_lane_half_width_m,
            self.cfg.car_width_overlap_margin_m,
            self.cfg.car_min_lane_overlap_m,
        )

        msg.track_id = int(st.locked_track_id)
        msg.class_id = int(self.cfg.car_class_id)
        msg.class_name = str(st.locked_class_name)
        msg.confidence = float(st.locked_confidence)
        msg.x_local = float(st.locked_x)
        msg.y_local = float(st.locked_y)
        msg.z_local = float(st.locked_z)
        msg.depth = float(st.locked_range_m)
        msg.s_obs = float(st.locked_s_obs)
        msg.d_obs = float(st.locked_d_obs)
        msg.width_est = float(st.locked_width_est)
        msg.length_est = float(st.locked_length_est)
        msg.blocking_candidate = bool(not st.locked_passed)
        msg.stop_candidate = bool(st.locked_stop_candidate and not st.locked_passed)
        msg.ignore_for_lateral = False
        msg.in_current_lane_band = bool(in_current_lane)
        msg.in_left_lane_band = bool(in_left_lane)
        msg.in_right_lane_band = bool(in_right_lane)
        msg.confirmed = bool(st.locked_confirmed)
        msg.seen_count = int(st.locked_seen_count)
        msg.yaw = float(st.locked_yaw)
        msg.range_m = float(st.locked_range_m)
        self.locked_obstacle_state_pub.publish(msg)

    def _filter_park_result_for_zone(self, result, pose):
        # parking_sign_zone_boxes 미설정 시 기존 동작 유지 (필터 비활성).
        if not self._parking_sign_zone_boxes:
            return result
        if not result.park_hit:
            return result
        if pose is None:
            return replace(result, park_hit=False, park_points=[])
        map_tf = make_bl_to_map_transform(pose)
        if map_tf is None:
            return replace(result, park_hit=False, park_points=[])

        filtered_points = []
        for x_bl, y_bl in result.park_points:
            map_x, map_y = apply_bl_to_map_transform(x_bl, y_bl, map_tf)
            if self._point_in_parking_sign_zone_box(map_x, map_y):
                filtered_points.append((x_bl, y_bl))

        if not filtered_points:
            return replace(result, park_hit=False, park_points=[])
        return replace(result, park_hit=True, park_points=filtered_points)

    def _quantize_position(self, value: float) -> int:
        step = float(self.cfg.detection_event_pos_quant_m)
        if step <= 1e-6:
            return int(round(value * 1000.0))
        return int(round(value / step))

    def _event_confirm_needed_for_class(self, class_id: int) -> int:
        base = max(1, int(getattr(self.cfg, "detection_event_min_confirm_frames", 3)))
        cid = int(class_id)
        if cid in set(self.cfg.lane_change_class_ids):
            return 1
        if cid in set(self.cfg.path_stop_class_ids):
            return max(base, int(self.cfg.pedestrian_confirm_frames))
        if cid in set(self.cfg.stop_class_ids):
            return max(base, int(self.cfg.stop_confirm_frames))
        if cid in set(self.cfg.crosswalk_class_ids):
            return max(base, int(self.cfg.crosswalk_confirm_frames))
        if cid in set(self.cfg.park_class_ids):
            return max(base, int(self.cfg.parking_sign_confirm_frames))
        return base

    def _nearest_event_confirm_key(self, class_id: int, qx: int, qy: int):
        neighbor_cells = max(0, int(self.cfg.detection_event_neighbor_cells))
        best_key = None
        best_count = -1
        for dx in range(-neighbor_cells, neighbor_cells + 1):
            for dy in range(-neighbor_cells, neighbor_cells + 1):
                key = (int(class_id), qx + dx, qy + dy)
                count = self._event_confirm_counts.get(key)
                if count is not None and count > best_count:
                    best_key = key
                    best_count = count
        return best_key

    def _event_confirmed(
        self,
        *,
        class_id: int,
        qx: int,
        qy: int,
        now_ns: int,
        touched_keys: set,
    ) -> tuple[bool, tuple]:
        confirm_needed = self._event_confirm_needed_for_class(class_id)
        key = (int(class_id), int(qx), int(qy))
        match_key = self._nearest_event_confirm_key(class_id, qx, qy)
        if match_key is not None and match_key in touched_keys:
            key = match_key
        elif match_key is not None and match_key != key:
            prev_count = self._event_confirm_counts.pop(match_key, 0)
            self._event_confirm_counts[key] = max(
                self._event_confirm_counts.get(key, 0), prev_count
            )

        if key not in touched_keys:
            prev_count = int(self._event_confirm_counts.get(key, 0))
            self._event_confirm_counts[key] = min(confirm_needed, prev_count + 1)
            touched_keys.add(key)

        return self._event_confirm_counts.get(key, 0) >= confirm_needed, key

    def _drop_unseen_event_confirm_counts(self, touched_keys: set) -> None:
        if not self._event_confirm_counts:
            return
        touched = set(touched_keys)
        self._event_confirm_counts = {
            key: value
            for key, value in self._event_confirm_counts.items()
            if key in touched
        }

    def _publish_roi_events(self, result, now_ns: int, pose):
        if self.detection_event_pub is None:
            return
        if self.detection_event_pub.get_subscription_count() == 0:
            return
        if not result.event_candidates:
            self._drop_unseen_event_confirm_counts(set())
            return
        if pose is None:
            self._drop_unseen_event_confirm_counts(set())
            self.get_logger().warn(
                "ROI event publish skipped: pose missing for map conversion.",
                throttle_duration_sec=2.0,
            )
            return

        map_tf = make_bl_to_map_transform(pose)
        if map_tf is None:
            self._drop_unseen_event_confirm_counts(set())
            return

        cooldown_ns = int(max(0.0, self.cfg.detection_event_cooldown_sec) * 1e9)
        neighbor_cells = max(0, int(self.cfg.detection_event_neighbor_cells))
        park_ids = set(self.cfg.park_class_ids)
        highway_enter_ids = set(self.cfg.highway_enter_class_ids)
        in_hw_enter_gate, hw_enter_gate_valid = self._path_highway_enter_gate_status(now_ns)
        highway_enter_event_allowed = bool(hw_enter_gate_valid and in_hw_enter_gate)
        touched_confirm_keys = set()
        published = 0
        for cand in result.event_candidates:
            map_x, map_y = apply_bl_to_map_transform(cand.x, cand.y, map_tf)
            class_id = int(cand.class_id)
            if class_id in highway_enter_ids and not highway_enter_event_allowed:
                continue
            if (
                class_id in park_ids
                and self._parking_sign_zone_boxes
                and not self._point_in_parking_sign_zone_box(map_x, map_y)
            ):
                continue
            qx = self._quantize_position(map_x)
            qy = self._quantize_position(map_y)

            confirmed, _ = self._event_confirmed(
                class_id=class_id,
                qx=qx,
                qy=qy,
                now_ns=now_ns,
                touched_keys=touched_confirm_keys,
            )
            if not confirmed:
                continue

            skip_publish = False
            for dx in range(-neighbor_cells, neighbor_cells + 1):
                if skip_publish:
                    break
                for dy in range(-neighbor_cells, neighbor_cells + 1):
                    near_key = (class_id, qx + dx, qy + dy)
                    last_pub_ns = self._event_last_pub_ns.get(near_key)
                    if last_pub_ns is not None and (now_ns - last_pub_ns) < cooldown_ns:
                        skip_publish = True
                        break
            if skip_publish:
                continue

            self._event_last_pub_ns[(class_id, qx, qy)] = now_ns
            class_name = (
                CUSTOM_CLASS_NAMES[cand.class_id]
                if 0 <= cand.class_id < len(CUSTOM_CLASS_NAMES)
                else str(cand.class_id)
            )
            # 신 YOLO 모델: PEDESTRIAN=9 (옛 11), RED/YELLOW/GREEN=11/12/13.
            # 옛 코드는 class_id==11 을 PEDESTRIAN 으로 가정했으나 신모델에선 RED_LIGHT 이므로 버그.
            if cand.class_id == 9:
                if self.state.state.crosswalk_active:
                    class_name = "PEDESTRIAN_ON_CROSSWALK"
                else:
                    class_name = "PEDESTRIAN_ON_ROAD"
            elif cand.class_id in (11, 12, 13):
                # RED/YELLOW/GREEN 모두 동일하게 "LIGHTS" 로 publish (사용자 요구).
                class_name = "LIGHTS"
            x_out = round(float(map_x), 3)
            y_out = round(float(map_y), 3)
            out = String()
            out.data = f"{class_name},{x_out:.3f},{y_out:.3f}"
            self.detection_event_pub.publish(out)
            published += 1

        self._drop_unseen_event_confirm_counts(touched_confirm_keys)

        if published > 0 and len(self._event_last_pub_ns) > 2048:
            keep_after_ns = now_ns - max(cooldown_ns, int(2e9))
            self._event_last_pub_ns = {
                k: v for k, v in self._event_last_pub_ns.items() if v >= keep_after_ns
            }

    def _detections_cb(self, msg: Detection3DArray):
        now_ns = self.get_clock().now().nanoseconds
        self._last_det_ns = now_ns
        # zone 상태를 detection callback에서도 최신화한다.
        # apply_hits() 내 lane_change_trigger_ready()가 이전 timer 주기의 stale한
        # zone 값을 읽어 lane_change_needed가 False로 잘못 계산되는 것을 방지.
        in_zone, zone_valid = self._path_lane_change_zone_status(now_ns)
        self.state.set_path_lane_change_zone(in_lane_change_zone=in_zone, valid=zone_valid)
        in_hw_zone, hw_zone_valid = self._path_highway_zone_status(now_ns)
        self.state.set_path_highway_zone(
            in_highway_zone=in_hw_zone, valid=hw_zone_valid
        )
        in_hw_enter_gate, hw_enter_gate_valid = self._path_highway_enter_gate_status(now_ns)
        self.state.set_path_highway_enter_gate_zone(
            in_highway_enter_gate_zone=in_hw_enter_gate,
            valid=hw_enter_gate_valid,
        )
        in_cw_zone, cw_zone_valid = self._path_crosswalk_zone_status(now_ns)
        self.state.set_path_crosswalk_zone(
            in_crosswalk_zone=in_cw_zone, valid=cw_zone_valid
        )
        in_parking_zone, parking_zone_valid = self._path_parking_zone_status(now_ns)
        parking_zone_active = bool(in_parking_zone and parking_zone_valid)
        detections = msg.detections or []
        pose_for_sync = self._resolve_pose_for_stamp(msg.header.stamp)
        # detection stamp와 동기화된 pose를 우선 사용 — 기존 코드는 항상 최신 pf_pose를
        # 사용해 detection 캡처 시각과 불일치가 발생했음. sync 실패 시 pf_pose로 fallback.
        pose_for_path = pose_for_sync if pose_for_sync is not None else self.pf_pose

        # --- parking slot occupancy (v6) ---
        # path ROI 검증보다 먼저 슬롯 매칭. 슬롯 안 CAR 는 기존 blocking/follow/lane_change
        # 평가 입력에서 제외해, 주차된 차량 때문에 ego 가 row 앞에서 멈추는 사고를 차단.
        slot_detection_idx: set = set()
        if self.parking_slot_occupancy_enabled and parking_zone_active:
            # 매칭(OCCUPIED) 은 parking_zone 안에서 parking_slot_mode 와 무관하게 실행.
            # FREE latch 는 parking_slot_mode 안에서만 → 사전 debug 주행에서 잘못된
            # FREE 가 latched 되어 실제 미션 commit 을 망치지 않도록 보호.
            pose_for_slot_match = (
                pose_for_sync if pose_for_sync is not None else self.pf_pose
            )
            if pose_for_slot_match is not None and self._slot_boxes:
                bl_to_map = make_bl_to_map_transform(pose_for_slot_match)
                hit_slots: set = set()
                if bl_to_map is not None:
                    hit_slots = self._match_detections_to_slots(
                        detections, bl_to_map, now_ns, slot_detection_idx
                    )
                if self._parking_slot_mode:
                    self._update_free_confirmation(
                        pose_for_slot_match, hit_slots
                    )
        self._publish_parking_zone_static_car_events(parking_zone_active, now_ns)
        # 슬롯 안 CAR 는 모든 후속 평가에서 제외.
        if slot_detection_idx:
            detections = [
                d for i, d in enumerate(detections) if i not in slot_detection_idx
            ]
        lookahead_ref = self._resolve_control_lookahead_reference(now_ns)
        if lookahead_ref is not None:
            pose_for_path = lookahead_ref["pose"]

        path = None
        path_unavailable_reason: Optional[str] = None
        if self.cfg.use_path_roi:
            path = self._get_blocking_reference_path()
            if path is None:
                if str(self.blocking_reference_path_topic).strip():
                    path_unavailable_reason = "no blocking reference path received yet"
                else:
                    path_unavailable_reason = "blocking_reference_path_topic is empty"
            elif pose_for_path is None:
                path = None
                path_unavailable_reason = "missing pose for path projection"

        # path-의존 상태는 항상 정리 — path-independent 모드에서 stale 한
        # blocking/lane_change 가 유지되지 않도록. sign/light/parking state 는 보존.
        if path is None:
            self._clear_vehicle_obstacles()
            self._reset_progress_tracking()
            self.state.clear_path_dependent_state()
            if path_unavailable_reason is not None:
                self.get_logger().warn(
                    f"Path unavailable ({path_unavailable_reason}); "
                    "running path-independent detection only "
                    "(vehicle blocking/lane-change disabled).",
                    throttle_duration_sec=2.0,
                )

        if (
            path is not None
            and lookahead_ref is None
            and pose_for_sync is None
            and self.pf_pose is not None
        ):
            self.get_logger().info(
                "Pose sync miss for detection stamp; using latest global_pose for ROI projection.",
                throttle_duration_sec=2.0,
            )

        collect_debug = (
            self.debug_pub is not None and self.debug_pub.get_subscription_count() > 0
        )

        # proj_inputs 는 path 가 있을 때만 의미 있음. 없으면 no_path mode 로 통일.
        if path is not None:
            proj_inputs = self._resolve_projection_inputs(path, now_ns)
            if proj_inputs["mode"] == "disabled":
                self.get_logger().warn(
                    "Ego projection unresolved; running path-independent detection only for this cycle.",
                    throttle_duration_sec=2.0,
                )
                path = None
                self._clear_vehicle_obstacles()
                self._reset_progress_tracking()
                self.state.clear_path_dependent_state()
                proj_inputs = {"mode": "no_path", "seed": None, "bounds": None}
        else:
            proj_inputs = {"mode": "no_path", "seed": None, "bounds": None}

        self.get_logger().debug(
            f"roi_projection mode={proj_inputs['mode']} "
            f"seed={proj_inputs['seed']} bounds={proj_inputs['bounds']}"
        )
        result = evaluate_detections(
            detections,
            path,
            pose_for_path,
            self.cfg,
            proj_inputs["seed"],
            CUSTOM_CLASS_NAMES,
            collect_debug=collect_debug,
            projection_bounds=proj_inputs["bounds"],
        )
        result = self._filter_park_result_for_zone(
            result,
            pose_for_path,
        )

        if result.last_car_seg is not None:
            self._update_car_seed(
                int(result.last_car_seg),
                None if result.car_s is None else float(result.car_s),
                now_ns,
            )
        else:
            self._last_car_seg = result.last_car_seg
            self._last_car_s = None
        progress_car_s = result.car_s
        progress_crosswalk_release_s = result.crosswalk_release_s
        progress_path = path
        progress_ego_seg = result.last_car_seg
        control_progress_override = False
        if self.cfg.use_path_roi and path is not None and pose_for_path is not None:
            progress_path = self._get_progress_path(path)
            progress_path_sig = self._path_signature(progress_path)
            if progress_path_sig != self._last_progress_path_sig:
                self._last_progress_path_sig = progress_path_sig
                self._last_progress_car_seg = None
                self._last_progress_car_s = None
            if lookahead_ref is not None:
                progress_car_s = float(lookahead_ref["car_s"])
                progress_ego_seg = int(lookahead_ref["ego_seg"])
                self._last_progress_car_seg = int(progress_ego_seg)
                self._last_progress_car_s = float(progress_car_s)
                progress_crosswalk_release_s = estimate_crosswalk_release_s_from_points(
                    result.crosswalk_points,
                    progress_path,
                    pose_for_path,
                    self.cfg,
                    progress_car_s,
                    self._last_progress_car_seg,
                )
                control_progress_override = True
            else:
                if progress_path is path:
                    self._last_progress_car_seg = result.last_car_seg
                    progress_ego_seg = result.last_car_seg
                else:
                    progress_proj = project_vehicle_to_path(
                        progress_path,
                        pose_for_path,
                        self.cfg,
                        self._last_progress_car_seg,
                    )
                    if progress_proj is not None:
                        progress_car_s, self._last_progress_car_seg = progress_proj
                        progress_crosswalk_release_s = estimate_crosswalk_release_s_from_points(
                            result.crosswalk_points,
                            progress_path,
                            pose_for_path,
                            self.cfg,
                            progress_car_s,
                            self._last_progress_car_seg,
                        )
                        progress_ego_seg = self._last_progress_car_seg
                    else:
                        progress_path = path
                        progress_ego_seg = result.last_car_seg

                regression_threshold = max(
                    0.0, float(self.cfg.progress_regression_reset_m)
                )
                if progress_car_s is not None and progress_ego_seg is not None:
                    candidate_s = float(progress_car_s)
                    candidate_seg = int(progress_ego_seg)
                    prev_s = self._last_progress_car_s
                    wraparound = False
                    s_list = (
                        progress_path.get("s")
                        if isinstance(progress_path, dict)
                        else None
                    )
                    if (
                        prev_s is not None
                        and isinstance(s_list, list)
                        and len(s_list) >= 2
                    ):
                        s_min = float(s_list[0])
                        s_max = float(s_list[-1])
                        path_span = max(0.0, s_max - s_min)
                        if path_span > 1e-3:
                            prev_norm = float(prev_s) - s_min
                            curr_norm = candidate_s - s_min
                            wraparound = (prev_norm > 0.8 * path_span) and (
                                curr_norm < 0.2 * path_span
                            )

                    if (
                        prev_s is not None
                        and regression_threshold > 0.0
                        and not wraparound
                        and candidate_s < (float(prev_s) - regression_threshold)
                    ):
                        # full-search 금지: prev_s 주변 bounded window 에서만 reproj.
                        recovery_bounds = self._bounds_for_s_range(
                            progress_path,
                            float(prev_s) - float(self.cfg.projection_stale_recovery_back_m),
                            float(prev_s) + float(self.cfg.projection_stale_recovery_forward_m),
                        )
                        reproj = None
                        if recovery_bounds is not None:
                            reproj = project_vehicle_to_path(
                                progress_path,
                                pose_for_path,
                                self.cfg,
                                None,
                                min_seg_idx=recovery_bounds[0],
                                max_seg_idx=recovery_bounds[1],
                            )
                        if reproj is not None:
                            reproj_s, reproj_seg = reproj
                            if float(reproj_s) > candidate_s:
                                self.get_logger().warn(
                                    (
                                        "Progress s regressed "
                                        f"({candidate_s:.2f} -> {float(reproj_s):.2f}); "
                                        "using bounded reprojection."
                                    ),
                                    throttle_duration_sec=1.0,
                                )
                                candidate_s = float(reproj_s)
                                candidate_seg = int(reproj_seg)
                                self._last_progress_car_seg = candidate_seg
                    progress_car_s = candidate_s
                    progress_ego_seg = candidate_seg
                    self._last_progress_car_s = candidate_s
                else:
                    self._last_progress_car_s = None

        projection_path = progress_path
        projection_ego_seg = progress_ego_seg
        if (
            self.cfg.use_path_roi
            and progress_path is not None
            and progress_car_s is not None
            and (not control_progress_override)
        ):
            near_path = self._build_projection_path(progress_path, progress_car_s)
            if near_path is not progress_path:
                projection_path = near_path
                # near_path 는 progress_car_s 주변으로 잘린 local cache.
                # global _last_car_seg 를 seed 로 쓰면 의미 깨짐 → seed=None +
                # local index 전 범위 (또는 s-range bounded) 로 projection.
                near_s_list = (
                    projection_path.get("s")
                    if isinstance(projection_path, dict)
                    else None
                )
                near_proj = None
                if isinstance(near_s_list, list) and len(near_s_list) >= 2:
                    near_proj = project_vehicle_to_path(
                        projection_path,
                        pose_for_path,
                        self.cfg,
                        None,
                        min_seg_idx=0,
                        max_seg_idx=len(near_s_list) - 2,
                    )
                if near_proj is not None:
                    progress_car_s = float(near_proj[0])
                    projection_ego_seg = int(near_proj[1])
                else:
                    projection_ego_seg = None

        blocking_vehicle = None
        suppress_blocking = self._is_car_blocking_suppressed(now_ns)
        if (
            self.cfg.use_path_roi
            and projection_path is not None
            and progress_car_s is not None
            and projection_ego_seg is not None
        ):
            det_frame = msg.header.frame_id or "base_link"
            stamp_ns = stamp_to_ns(msg.header.stamp)
            if stamp_ns <= 0:
                stamp_ns = now_ns

            used_tracked = False
            if getattr(self.cfg, "use_tracked_objects", False) and not suppress_blocking:
                # Pure tracker 모드: tracker 결과만 사용. legacy fallback 없음.
                # tracker stale / 후보 없음 / 전부 reject → blocking_vehicle=None 유지.
                # _latest_blocking_vehicle은 이전 값 유지되지만 _last_car_obstacles_ns 갱신 안 되어
                # detections_timeout_sec(0.8s) 후 natural stale → _apply_obstacle_trigger가
                # best=None으로 간주해 locked state 자연 clear.
                # 디버깅 편의: tracker 경로만 모니터링하면 됨.
                tracked_result, tracker_ok = self._tracked_blocking_vehicle(
                    projection_path, pose_for_path, now_ns
                )
                if tracker_ok and tracked_result is not None:
                    used_tracked = True
                    blocking_vehicle = tracked_result
                    self._latest_car_obstacles = []
                    self.state.state.return_path_stop_active = False
                    self._latest_blocking_vehicle = blocking_vehicle
                    self._last_car_obstacles_ns = int(now_ns)
                    self.get_logger().info(
                        (
                            f"tracker blocking: id={int(blocking_vehicle.track_id)} "
                            f"s={float(blocking_vehicle.s_obs):.2f} "
                            f"d={float(blocking_vehicle.d_obs):.2f} "
                            f"range={float(blocking_vehicle.range_m):.2f}"
                        ),
                        throttle_duration_sec=1.0,
                    )

            # Legacy path: use_tracked_objects=False일 때만 실행.
            # tracker 모드에서는 tracker 실패해도 legacy fallback 안 함 (pure tracker).
            if not used_tracked and not getattr(self.cfg, "use_tracked_objects", False):
                blocking_vehicle = self._extract_vehicle_obstacles(
                    detections,
                    projection_path,
                    pose_for_path,
                    det_frame,
                    float(progress_car_s),
                    int(projection_ego_seg),
                    stamp_ns,
                    now_ns,
                    suppress_blocking=suppress_blocking,
                    corridor_end_s=(
                        (
                            float(lookahead_ref["target_s"])
                            + max(
                                0.0,
                                float(self.cfg.control_target_corridor_margin_m),
                            )
                        )
                        if (
                            control_progress_override
                            and bool(self.cfg.control_target_corridor_enable)
                            and lookahead_ref is not None
                            and lookahead_ref.get("target_s") is not None
                        )
                        else None
                    ),
                )
        else:
            self._clear_vehicle_obstacles()
            self._last_progress_car_s = None

        self.state.apply_hits(
            result,
            now_ns,
            self.cfg,
            car_s=progress_car_s,
            crosswalk_release_s=progress_crosswalk_release_s,
            vehicle_blocking_active=bool(
                (blocking_vehicle is not None) and (not suppress_blocking)
            ),
            stopline_stop_ready=self._stopline_stop_ready(now_ns),
        )
        # zone rising-edge 기반 crosswalk 트리거. detection 무관하게 동작.
        self.state.apply_crosswalk_zone_edge(now_ns, self.cfg)

        # Detection 처리 직후 즉시 lock state 반영 + 상태 변화 시 토픽 발행.
        # path projection/blocking 판정은 위의 _extract_vehicle_obstacles에서
        # 이미 완료되어 _latest_blocking_vehicle에 저장되어 있으므로,
        # _apply_obstacle_trigger는 단순 필드 복사만 수행한다.
        # _publish_state 20Hz 타이머 대기(0~50ms) 제거가 목적.
        # 타이머의 _apply_obstacle_trigger / _publish_locked_obstacle_state는
        # detection 미수신 구간의 hold_sec 만료 감지와 heartbeat 용으로 유지한다.
        prev_locked_active = bool(self.state.state.locked_obstacle_active)
        self._apply_obstacle_trigger(now_ns)
        if bool(self.state.state.locked_obstacle_active) != prev_locked_active:
            self._publish_locked_obstacle_state(self.get_clock().now().to_msg())

        self._publish_roi_events(result, now_ns, pose_for_path)

        if collect_debug:
            dbg = String()
            dbg.data = json.dumps(result.debug_out, ensure_ascii=True)
            self.debug_pub.publish(dbg)

    def _publish_state(self):
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        self.state.apply_detection_timeout(now_ns, self._last_det_ns, self.cfg)
        self.state.apply_lane_change_hold(now_ns, self.cfg)
        self.state.apply_crosswalk_progress(now_ns)
        stopline_stop_ready = self._stopline_stop_ready(now_ns)
        self.state.apply_traffic_light_stopline_stop(
            now_ns, self.cfg, stopline_stop_ready=stopline_stop_ready
        )
        self.state.apply_stopline_stop(
            now_ns, self.cfg, stopline_stop_ready=stopline_stop_ready
        )
        self._apply_obstacle_trigger(now_ns)
        in_lane_change_zone, zone_valid = self._path_lane_change_zone_status(
            now_ns
        )
        self.state.set_path_lane_change_zone(
            in_lane_change_zone=in_lane_change_zone,
            valid=zone_valid,
        )
        in_hw_zone, hw_zone_valid = self._path_highway_zone_status(now_ns)
        self.state.set_path_highway_zone(
            in_highway_zone=in_hw_zone, valid=hw_zone_valid
        )
        in_hw_enter_gate, hw_enter_gate_valid = self._path_highway_enter_gate_status(now_ns)
        self.state.set_path_highway_enter_gate_zone(
            in_highway_enter_gate_zone=in_hw_enter_gate,
            valid=hw_enter_gate_valid,
        )
        in_cw_zone, cw_zone_valid = self._path_crosswalk_zone_status(now_ns)
        self.state.set_path_crosswalk_zone(
            in_crosswalk_zone=in_cw_zone, valid=cw_zone_valid
        )
        in_parking_zone, parking_zone_valid = self._path_parking_zone_status(now_ns)
        parking_zone_active = bool(in_parking_zone and parking_zone_valid)
        self.state.apply_crosswalk_zone_edge(now_ns, self.cfg)
        self._publish_locked_obstacle_markers(now.to_msg())
        self._publish_car_blocking_window_markers(now.to_msg(), now_ns)
        self._publish_locked_obstacle_state(now.to_msg())

        long_decision = self.state.build_longitudinal_decision(now_ns, self.cfg)
        lat_decision = self.state.build_lateral_decision(self.cfg)
        lane_change_cmd = lat_decision.command == LATERAL_COMMAND_LANE_CHANGE
        if lane_change_cmd and not self._prev_lane_change_cmd:
            # Fallback trigger: keep suppression effective even if planner lane-change
            # topics are not wired in current launch composition.
            self._start_car_blocking_suppression(now_ns, "lane_change_command")
        self._prev_lane_change_cmd = bool(lane_change_cmd)

        header_stamp = now.to_msg()
        header_frame_id = self._status_frame_id()
        msg_long = LongitudinalCommand()
        msg_long.header.stamp = header_stamp
        msg_long.header.frame_id = header_frame_id
        msg_long.command = int(long_decision.command)
        msg_long.reason = int(long_decision.reason)
        msg_long.highway_mode = bool(long_decision.highway_mode)
        msg_long.target_speed = float(long_decision.target_speed)
        # if (
        #     parking_zone_active
        #     and msg_long.command != LongitudinalCommand.COMMAND_STOP
        # ):
        #     msg_long.command = LongitudinalCommand.COMMAND_CHANGE
        #     msg_long.reason = LongitudinalCommand.REASON_PARKING
        #     msg_long.target_speed = float(self.cfg.parking_zone_target_speed)
        self.longitudinal_cmd_pub.publish(msg_long)

        self._publish_parking_sign_oneshot(now_ns)

        self._publish_parking_zone_static_car_events(parking_zone_active, now_ns)

        # 슬롯 occupancy/markers 는 parking_zone 안에서만 발행.
        # target_slot 발행은 parking_slot_mode 안에서만.
        if self.parking_slot_occupancy_enabled and parking_zone_active:
            self._publish_slot_occupancy_and_markers(now_ns)
            if self._parking_slot_mode:
                self._maybe_publish_target_slot()

    def _publish_parking_sign_oneshot(self, now_ns: int) -> None:
        # park sign이 confirm_frames 만큼 연속 감지되면 /parking/sign에 true 1회만 발행.
        # rearm_on_miss=True면 감지 사라진 뒤 재감지 시 다시 발행 허용.
        raw = bool(self.state.state.parking_detected)

        if raw:
            self._parking_confirm_count += 1
        else:
            self._parking_confirm_count = 0

        confirm_needed = max(1, int(self.cfg.parking_sign_confirm_frames))
        confirmed = self._parking_confirm_count >= confirm_needed

        if self.cfg.parking_sign_rearm_on_miss:
            if (not raw) and self._parking_sign_last_raw:
                self._parking_sign_published = False
        self._parking_sign_last_raw = raw

        if confirmed and not self._parking_sign_published:
            msg = Bool()
            msg.data = True
            self.parking_sign_pub.publish(msg)
            self._parking_sign_published = True
            self.get_logger().info(
                f"[parking_sign] oneshot published: true "
                f"(confirm_frames={confirm_needed}, rearm_on_miss="
                f"{bool(self.cfg.parking_sign_rearm_on_miss)})"
            )

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleRoiFilter()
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
