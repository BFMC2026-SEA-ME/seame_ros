#!/usr/bin/env python3
# coding: utf-8
"""Config + parameter utilities for obstacle_roi_filter."""

from dataclasses import dataclass, field
from typing import Any, Dict, List


@dataclass(frozen=True)
class ObstacleRoiFilterConfig:
    # ---- topics ----
    detections_topic: str = "/yolo/detections"
    longitudinal_cmd_topic: str = "/longitudinal_cmd"
    debug_topic: str = "/obstacle_roi_debug"
    publish_debug_topic: bool = True
    detection_event_topic: str = "/obstacle_roi/event_xy"
    publish_detection_event_topic: bool = True
    publish_locked_obstacle_markers: bool = True
    locked_obstacle_marker_topic: str = "/locked_obstacle_markers"
    locked_marker_use_fixed_box: bool = False
    locked_marker_box_length_m: float = 0.37
    locked_marker_box_width_m: float = 0.20
    locked_marker_box_height_m: float = 0.18
    locked_obstacle_state_topic: str = "/planning/locked_obstacle_state"
    persist_locked_obstacle_history: bool = True
    locked_obstacle_history_max_markers: int = 20
    publish_car_blocking_window_markers: bool = True
    car_blocking_window_marker_topic: str = "/car_blocking_window_markers"
    car_blocking_window_lifetime_sec: float = 0.40
    car_blocking_window_ds: float = 0.05
    car_blocking_window_show_rejected: bool = True
    blocking_reference_path_topic: str = "/control_path"
    # Zone SSOT: global_planning 이 발행하는 /zone_states (seame_msgs/ZoneStates).
    # zone Bool topic 통합 — 한 메시지로 받아 atomicity 보장 + 코드/멤버 간소화.
    # 빈 문자열이면 구독 skip = 모든 zone
    # 게이트/event 비활성 (테스트/dry-run 용도).
    zone_states_topic: str = "/zone_states"
    zone_states_timeout_sec: float = 0.5
    # rising edge chattering 안전망 (TUNNEL/FOG/RAMP). 마지막 발행 후 N초 내의
    # rising edge 는 chatter 로 간주하고 무시. 0.0 이면 안전망 OFF.
    zone_event_min_gap_sec: float = 2.0
    control_lookahead_state_topic: str = "/control/lookahead_state"
    pf_pose_topic: str = "/global_pose"
    traffic_color_topic: str = "/traffic_color_nearest"

    # ---- behavior / timing ----
    use_path_roi: bool = False
    near_path_enabled: bool = True
    near_path_backtrack_m: float = 0.5
    near_path_forward_m: float = 6.0
    near_path_resample_ds: float = 0.05
    near_path_min_span_m: float = 0.8
    use_control_lookahead_reference: bool = True
    control_lookahead_state_timeout_sec: float = 0.15
    control_lookahead_require_tracking_mode: bool = True
    control_target_corridor_enable: bool = False
    control_target_corridor_margin_m: float = 0.25
    progress_regression_reset_m: float = 0.3
    detections_timeout_sec: float = 0.8
    publish_rate_hz: float = 20.0

    # ---- geometry / ROI ----
    lane_width_m: float = 0.35
    roi_margin_m: float = 0.05
    path_stop_roi_margin_m: float = 0.08
    s_min: float = 0.01
    s_max: float = 2.0
    path_stop_s_max: float = 0.8
    search_window: int = 200
    resample_ds: float = 0.05
    # ego projection 의 path-order 가드 (control 의 strict_path_order_ 와 동등).
    # closed-loop / path 가 자신과 겹친 구간에서 ego_s 가 wrong segment 로
    # 점프하는 것을 막는다. detection projection 에는 적용하지 않음.
    projection_strict_path_order: bool = True
    projection_max_index_advance_per_cycle: int = 12
    projection_max_index_backtrack_per_cycle: int = 4
    # _last_car_seg 가 이 시간 이상 갱신 안 되면 stale 로 간주, 다음 호출은 1회
    # unrestricted full-search 허용 (start-up / 긴 detection drop 후 회복용).
    projection_seed_stale_timeout_sec: float = 1.0
    # seed 없는 초기 projection 은 path 시작 구간으로만 제한한다.
    # 차량이 항상 route 시작 근처에서 출발한다는 운용 전제를 사용.
    projection_initial_search_max_s: float = 2.0
    # stale seed 를 full-search 로 풀지 않고 마지막 progress 주변에서 복구한다.
    # forward = stale_timeout × max_speed × margin 으로 산출 (1.0s × 0.6 m/s × 2.0).
    projection_stale_recovery_back_m: float = 0.3
    projection_stale_recovery_forward_m: float = 1.2
    # rollback 용: True 면 seed 없음/stale 시 기존 full-search 허용.
    projection_allow_unseeded_full_search: bool = False
    # ROI ego projection 기준점 (base_link). control 의 control_point_x_offset_ 와
    # 맞추려면 0.2 로 실험 가능 (1차에선 0.0 유지).
    projection_ego_x_bl: float = 0.0
    projection_ego_y_bl: float = 0.0
    # ROI heading guard. control 의 heading_consistency 와 맞추려면 35.0 으로 실험
    # 가능 (1차에선 60.0 유지).
    projection_heading_tol_deg: float = 60.0
    sign_roi_x_m: float = 1.2
    # x ≤ stop_sign_slowdown_stop_x_m 도달 시 STOP latch. sign_roi_x_m 와 사이에서는
    # COMMAND_CHANGE 로 선형 감속만 수행 (state_tracker.build_longitudinal_decision).
    # Legacy 호환 변수. 새 코드는 stop_sign_stop_x_m 를 우선 사용.
    stop_sign_slowdown_stop_x_m: float = 0.5
    lights_roi_x_m: float = 0.7
    sign_roi_y_m: float = 1.6
    # park sign 전용 ROI. 공용 sign_roi(0.45m)로는 주차 트리거 거리가 짧아 분리.
    park_sign_roi_x_m: float = 1.2
    park_sign_roi_y_m: float = 1.4
    # crosswalk 전용 sign ROI. stop/highway 표지판과 공유된 sign_roi 로는
    # 보행자 분류 timing 확보가 어려워 분리. crosswalk_active 가 더 일찍 켜짐.
    crosswalk_sign_roi_x_m: float = 1.0
    crosswalk_sign_roi_y_m: float = 1.4
    # ---- XY mode per-class sign ROI (split from sign_roi_x_m) ----
    # stop / highway_enter / highway_exit / generic event sign 이 단일
    # sign_roi_x_m 을 공유하던 구조를 분리. 기본값은 sign_roi_x_m default 와
    # 동일 (1.2) 이지만 yaml 에서 class별로 명시해 기존 동작 호환.
    stop_sign_roi_x_m: float = 1.2
    highway_enter_roi_x_m: float = 1.2
    highway_exit_roi_x_m: float = 1.2
    generic_sign_roi_x_m: float = 1.2
    # ---- XY mode stop action gate (separated from detection gate) ----
    # stop_sign_roi_x_m 안쪽이면 "봤다", stop_sign_slowdown_start_x_m 안쪽이면
    # 감속 시작, stop_sign_stop_x_m 안쪽이면 STOP latch 후보.
    stop_sign_slowdown_start_x_m: float = 1.2
    stop_sign_stop_x_m: float = 0.5
    # ---- Path-based sign detection (Frenet s) ----
    # use_path_sign_roi=True 일 때만 사용. False 면 기존 XY 경로.
    use_path_sign_roi: bool = False
    stop_sign_detection_s_max_m: float = 1.2
    traffic_light_detection_s_max_m: float = 1.0
    parking_sign_detection_s_max_m: float = 0.95
    crosswalk_sign_detection_s_max_m: float = 0.7
    highway_enter_sign_detection_s_max_m: float = 1.2
    highway_exit_sign_detection_s_max_m: float = 1.2
    generic_sign_detection_s_max_m: float = 1.2
    sign_detection_d_half_m: float = 0.8
    sign_event_s_max_m: float = 0.0
    # Path mode stop action gate (separated from detection).
    stop_sign_slowdown_start_s_m: float = 0.85
    stop_sign_stop_s_m: float = 0.55
    # Stopline-based stop action. When enabled, stop sign detection only latches
    # a pending slowdown; the actual STOP is triggered by /stopline_points_base.
    stop_sign_use_stopline_stop: bool = False
    stopline_points_topic: str = "/stopline_points_base"
    stopline_stop_x_m: float = 0.50
    stopline_min_x_m: float = 0.05
    stopline_max_x_m: float = 1.50
    stopline_y_half_m: float = 0.28
    stopline_stale_timeout_sec: float = 0.20
    stopline_confirm_frames: int = 2
    stop_sign_pending_timeout_sec: float = 5.0
    # ---- Traffic light path action gate (v3) ----
    # detection 자체는 traffic_light_detection_s_max_m 까지. stop/slowdown 구간 분리:
    #   - ds ≤ traffic_light_stop_s_m: stop_class_ids 면 STOP (target=0)
    #   - traffic_light_stop_s_m < ds ≤ traffic_light_slowdown_start_s_m:
    #       slowdown_class_ids 면 flat slowdown (target=traffic_light_slowdown_target_speed)
    # YELLOW 는 slowdown_class_ids 에만 포함 → 전 거리 slowdown, 정지 없음.
    traffic_light_stop_s_m: float = 0.65
    traffic_light_slowdown_start_s_m: float = 1.0
    # Mini-latch (RED detection 깜빡임 흡수). 0.0 이면 binary.
    traffic_light_stop_hold_sec: float = 0.3
    # Stopline-based traffic light action. RED latches pending slowdown; the
    # actual STOP uses the shared stopline point distance gate.
    traffic_light_use_stopline_stop: bool = False
    traffic_light_pending_timeout_sec: float = 5.0
    traffic_light_stopline_confirm_frames: int = 1
    crosswalk_release_margin_m: float = 1.0
    crosswalk_fallback_distance_m: float = 1.5
    parking_zone_target_speed: float = 20.0
    parking_zone_exit_reset_sec: float = 2.0
    crosswalk_zone_boxes: str = ""
    # parking_sign 전용 map-frame 게이팅 박스. 빈 값이면 필터 비활성(기존 동작 유지).
    # 형식: "[x1, y1, x2, y2], [x1, y1, x2, y2], ..." (crosswalk_zone_boxes 와 동일).
    parking_sign_zone_boxes: str = ""
    # ---- class ids (신 YOLO 모델: PEDESTRIAN=9, CAR=10, RED=11, YELLOW=12, GREEN=13) ----
    lane_change_class_ids: List[int] = field(default_factory=lambda: [10])
    lights_class_ids: List[int] = field(default_factory=lambda: [11, 12, 13])
    stop_class_ids: List[int] = field(default_factory=lambda: [2])
    highway_enter_class_ids: List[int] = field(default_factory=lambda: [1])
    highway_exit_class_ids: List[int] = field(default_factory=lambda: [7])
    crosswalk_class_ids: List[int] = field(default_factory=lambda: [5])
    path_stop_class_ids: List[int] = field(default_factory=lambda: [9])
    park_class_ids: List[int] = field(default_factory=lambda: [4])

    # ---- vehicle-on-path reasoning ----
    car_class_id: int = 10
    car_min_score: float = 0.70
    car_box_length_m: float = 0.40
    car_box_width_m: float = 0.20
    car_box_height_m: float = 0.18
    rear_anchor_shift_ratio: float = 0.5
    car_max_projection_distance_m: float = 0.50
    car_max_range_m: float = 1.50
    car_min_s_ahead_m: float = 0.05
    car_blocking_s_max_m: float = 2.00
    # stop은 이 거리 이내일 때만 트리거. blocking(lane_change) 창의 부분집합.
    car_stop_s_max_m: float = 0.80
    car_require_forward_detection: bool = True
    car_min_forward_x_m: float = 0.05
    car_track_timeout_sec: float = 0.40
    car_track_match_distance_m: float = 0.45
    car_current_lane_half_width_m: float = 0.18
    car_width_overlap_margin_m: float = 0.02
    car_min_lane_overlap_m: float = 0.10
    car_blocking_confirm_frames: int = 3
    car_projection_use_path_order: bool = True
    car_projection_backtrack_m: float = 0.20
    car_projection_forward_m: float = 6.00
    # lateral(d) stabilization for vehicle ROI
    car_d_lpf_alpha: float = 0.35
    car_lane_hysteresis_m: float = 0.03
    car_d_outlier_jump_m: float = 0.18
    car_d_outlier_hold_sec: float = 0.20

    # ---- confirmation / holding ----
    stop_confirm_frames: int = 1
    pedestrian_confirm_frames: int = 3
    crosswalk_confirm_frames: int = 1
    lane_change_max_hold_sec: float = 2.0
    mission_event_hold_sec: float = 0.5
    stop_hold_sec: float = 4.0
    stop_cooldown_sec: float = 4.0
    crosswalk_max_hold_sec: float = 5.0
    # 경로상 보행자 감지 시 STOP을 최소 이 시간만큼 유지 (detection 깜빡임 흡수)
    pedestrian_hold_sec: float = 2.0
    # detection miss 후 front_blocking_count를 보존할 시간(초). 0.0이면 즉시 리셋.
    blocking_count_hold_sec: float = 0.0
    # Point-ROI Trigger: 장애물 미감지 프레임에서 locked 상태를 유지할 시간(초).
    # Tracking ID 없이 Hold Timer만으로 노이즈를 흡수한다.
    obstacle_hold_sec: float = 0.4

    # Phase 1 tracking feature flag. true면 /perception/tracked_objects 기반 경로
    # 사용, false면 기존 _extract_vehicle_obstacles 경로 유지.
    use_tracked_objects: bool = False
    tracked_objects_topic: str = "/perception/tracked_objects"
    tracked_car_class_id: int = 10
    # tracking_node 메시지가 이 시간 이상 미수신이면 legacy 경로로 fallback.
    tracked_obj_stale_timeout_sec: float = 1.0

    # ---- parking slot occupancy (v6) ----
    # YOLO CAR detection + map AABB 매칭으로 10개 슬롯 점유를 추적하고
    # /parking/target_slot (Int8, 1..10 target, 0 invalidation) 를 발행.
    # orchestrator 는 이 명령만 받아 실행. flag 기본 false → 미설정 yaml 에서 안전 비활성.
    parking_slot_occupancy_enabled: bool = False
    parking_slot_min_score: float = 0.6
    parking_slot_max_range_m: float = 2.5
    parking_slot_occupied_confirm_frames: int = 2
    parking_slot_free_confirm_frames: int = 2
    parking_slot_observation_window_m: float = 1.0
    parking_slot_box_margin_x_m: float = 0.0
    parking_slot_box_margin_y_m: float = 0.05
    parking_mode_enter_topic: str = "/parking/mode_enter"
    parking_mode_exit_topic: str = "/parking/mode_exit"
    parking_slot_occupancy_topic: str = "/parking/slot_occupancy"
    parking_target_slot_topic: str = "/parking/target_slot"
    # ego_x (base_link) 기준. slot_x_max > ego_x + 이 마진 인 슬롯만 후보.
    # 음수 허용 (camera 가 base_link 뒤에 있어 ego_x 가 slot 을 약간 넘어가도
    # 관측/주차 feasible 한 경우 반영).
    parking_target_slot_min_ahead_m: float = 0.0
    publish_parking_slot_markers: bool = True
    parking_slot_marker_topic: str = "/parking/slot_markers"
    # Default placeholder ([0.0]) — ROS 2 Humble rclpy 는 빈 list 의 type 추론을
    # 못 하므로 1-element default 가 필요. parking_slot_occupancy_enabled=True 면
    # validate_config 가 40 원소 (10 박스 × 4 float) 강제.
    parking_slot_boxes: List[float] = field(default_factory=lambda: [0.0])
    blocking_vehicle_stop_outside_zone_enabled: bool = False
    blocking_suppress_after_lane_change_sec: float = 8.0
    return_path_stop_during_suppress_enabled: bool = True
    locked_obstacle_timeout_sec: float = 1.0
    lock_on_start_timeout_sec: float = 1.0
    locked_obstacle_candidate_s_max: float = 1.3
    locked_pass_margin_m: float = 0.2
    original_lane_clear_confirm_frames: int = 3
    original_lane_forward_check_s_min: float = 0.05
    original_lane_forward_check_s_max: float = 0.9
    lights_stop_enabled: bool = False
    # Deprecated: 외부 /traffic_color_nearest enum (0=red, 1=yellow, 2=green) 기반 stop 결정 용도.
    # 현 stop 결정은 traffic_light_stop_class_ids 를 사용. 호환을 위해 필드 유지.
    traffic_light_stop_colors: List[int] = field(default_factory=lambda: [0, 1])
    # 신 YOLO 모델 (RED=11, YELLOW=12, GREEN=13) class_id 중 stop 을 트리거할 class.
    # v3: RED 만 STOP. YELLOW 는 slowdown_class_ids 로 분리.
    traffic_light_stop_class_ids: List[int] = field(default_factory=lambda: [11])
    # v3 신규: slowdown 을 트리거할 class. RED + YELLOW 가 traffic_light_slowdown_target_speed 로 감속.
    traffic_light_slowdown_class_ids: List[int] = field(default_factory=lambda: [11, 12])
    # v3 신규: GREEN detection 시 stop mini-latch 즉시 release. RED→GREEN 출발 지연 방지.
    traffic_light_green_class_ids: List[int] = field(default_factory=lambda: [13])
    # v3 신규: 신호등 flat slowdown 속도 (RED 진입 구간 + YELLOW 전 구간 공용).
    traffic_light_slowdown_target_speed: float = 20.0
    # v3 신규: stop_sign slowdown 도 flat. 기존 cruise→0 ramp 대체.
    stop_sign_slowdown_target_speed: float = 20.0
    cruise_target_speed: float = 25.0
    crosswalk_target_speed: float = 15.0
    highway_target_speed: float = 40.0
    follow_target_speed: float = 15.0
    car_follow_enabled: bool = True
    # /parking/sign (std_msgs/Bool) oneshot publish 제어.
    parking_sign_topic: str = "/parking/sign"
    parking_sign_confirm_frames: int = 1
    parking_sign_rearm_on_miss: bool = False
    detection_event_min_confirm_frames: int = 3
    detection_event_cooldown_sec: float = 6.0
    detection_event_pos_quant_m: float = 0.12
    detection_event_neighbor_cells: int = 1
    pose_sync_tolerance_sec: float = 0.12
    pose_buffer_sec: float = 2.0


def _normalize_int_list(value: Any) -> List[int]:
    """Match original behavior: accept str/list/single."""
    if value is None:
        return []
    if isinstance(value, str):
        tokens = [t for t in value.replace(",", " ").split() if t]
        return [int(t) for t in tokens]
    if isinstance(value, (list, tuple)):
        out: List[int] = []
        for v in value:
            try:
                out.append(int(v))
            except (TypeError, ValueError):
                continue
        return out
    try:
        return [int(value)]
    except (TypeError, ValueError):
        return []


def _normalize_float_list(value: Any) -> List[float]:
    if value is None:
        return []
    if isinstance(value, str):
        tokens = [t for t in value.replace(",", " ").split() if t]
        return [float(t) for t in tokens]
    if isinstance(value, (list, tuple)):
        out: List[float] = []
        for v in value:
            try:
                out.append(float(v))
            except (TypeError, ValueError):
                continue
        return out
    try:
        return [float(value)]
    except (TypeError, ValueError):
        return []


def defaults_dict() -> Dict[str, Any]:
    cfg = ObstacleRoiFilterConfig()
    return {**cfg.__dict__}


def declare_params(node) -> None:
    for k, v in defaults_dict().items():
        node.declare_parameter(k, v)


def load_config(node) -> ObstacleRoiFilterConfig:
    gp = lambda name: node.get_parameter(name).value

    cfg = ObstacleRoiFilterConfig(
        # topics
        detections_topic=str(gp("detections_topic")),
        longitudinal_cmd_topic=str(gp("longitudinal_cmd_topic")),
        debug_topic=str(gp("debug_topic")),
        publish_debug_topic=bool(gp("publish_debug_topic")),
        detection_event_topic=str(gp("detection_event_topic")),
        publish_detection_event_topic=bool(gp("publish_detection_event_topic")),
        publish_locked_obstacle_markers=bool(gp("publish_locked_obstacle_markers")),
        locked_obstacle_marker_topic=str(gp("locked_obstacle_marker_topic")),
        locked_marker_use_fixed_box=bool(gp("locked_marker_use_fixed_box")),
        locked_marker_box_length_m=float(gp("locked_marker_box_length_m")),
        locked_marker_box_width_m=float(gp("locked_marker_box_width_m")),
        locked_marker_box_height_m=float(gp("locked_marker_box_height_m")),
        locked_obstacle_state_topic=str(gp("locked_obstacle_state_topic")),
        persist_locked_obstacle_history=bool(gp("persist_locked_obstacle_history")),
        locked_obstacle_history_max_markers=int(
            gp("locked_obstacle_history_max_markers")
        ),
        publish_car_blocking_window_markers=bool(
            gp("publish_car_blocking_window_markers")
        ),
        car_blocking_window_marker_topic=str(gp("car_blocking_window_marker_topic")),
        car_blocking_window_lifetime_sec=float(gp("car_blocking_window_lifetime_sec")),
        car_blocking_window_ds=float(gp("car_blocking_window_ds")),
        car_blocking_window_show_rejected=bool(
            gp("car_blocking_window_show_rejected")
        ),
        blocking_reference_path_topic=str(gp("blocking_reference_path_topic")).strip(),
        zone_states_topic=str(gp("zone_states_topic")),
        zone_states_timeout_sec=float(gp("zone_states_timeout_sec")),
        zone_event_min_gap_sec=float(gp("zone_event_min_gap_sec")),
        control_lookahead_state_topic=str(gp("control_lookahead_state_topic")),
        pf_pose_topic=str(gp("pf_pose_topic")),
        traffic_color_topic=str(gp("traffic_color_topic")),

        # behavior/timing
        use_path_roi=bool(gp("use_path_roi")),
        near_path_enabled=bool(gp("near_path_enabled")),
        near_path_backtrack_m=float(gp("near_path_backtrack_m")),
        near_path_forward_m=float(gp("near_path_forward_m")),
        near_path_resample_ds=float(gp("near_path_resample_ds")),
        near_path_min_span_m=float(gp("near_path_min_span_m")),
        use_control_lookahead_reference=bool(gp("use_control_lookahead_reference")),
        control_lookahead_state_timeout_sec=float(
            gp("control_lookahead_state_timeout_sec")
        ),
        control_lookahead_require_tracking_mode=bool(
            gp("control_lookahead_require_tracking_mode")
        ),
        control_target_corridor_enable=bool(gp("control_target_corridor_enable")),
        control_target_corridor_margin_m=float(
            gp("control_target_corridor_margin_m")
        ),
        progress_regression_reset_m=float(gp("progress_regression_reset_m")),
        detections_timeout_sec=float(gp("detections_timeout_sec")),
        publish_rate_hz=float(gp("publish_rate_hz")),

        # geometry/ROI
        lane_width_m=float(gp("lane_width_m")),
        roi_margin_m=float(gp("roi_margin_m")),
        path_stop_roi_margin_m=float(gp("path_stop_roi_margin_m")),
        s_min=float(gp("s_min")),
        s_max=float(gp("s_max")),
        path_stop_s_max=float(gp("path_stop_s_max")),
        search_window=int(gp("search_window")),
        resample_ds=float(gp("resample_ds")),
        projection_strict_path_order=bool(gp("projection_strict_path_order")),
        projection_max_index_advance_per_cycle=int(
            gp("projection_max_index_advance_per_cycle")
        ),
        projection_max_index_backtrack_per_cycle=int(
            gp("projection_max_index_backtrack_per_cycle")
        ),
        projection_seed_stale_timeout_sec=float(
            gp("projection_seed_stale_timeout_sec")
        ),
        projection_initial_search_max_s=float(
            gp("projection_initial_search_max_s")
        ),
        projection_stale_recovery_back_m=float(
            gp("projection_stale_recovery_back_m")
        ),
        projection_stale_recovery_forward_m=float(
            gp("projection_stale_recovery_forward_m")
        ),
        projection_allow_unseeded_full_search=bool(
            gp("projection_allow_unseeded_full_search")
        ),
        projection_ego_x_bl=float(gp("projection_ego_x_bl")),
        projection_ego_y_bl=float(gp("projection_ego_y_bl")),
        projection_heading_tol_deg=float(gp("projection_heading_tol_deg")),
        sign_roi_x_m=float(gp("sign_roi_x_m")),
        stop_sign_slowdown_stop_x_m=float(gp("stop_sign_slowdown_stop_x_m")),
        lights_roi_x_m=float(gp("lights_roi_x_m")),
        sign_roi_y_m=float(gp("sign_roi_y_m")),
        park_sign_roi_x_m=float(gp("park_sign_roi_x_m")),
        park_sign_roi_y_m=float(gp("park_sign_roi_y_m")),
        crosswalk_sign_roi_x_m=float(gp("crosswalk_sign_roi_x_m")),
        crosswalk_sign_roi_y_m=float(gp("crosswalk_sign_roi_y_m")),
        stop_sign_roi_x_m=float(gp("stop_sign_roi_x_m")),
        highway_enter_roi_x_m=float(gp("highway_enter_roi_x_m")),
        highway_exit_roi_x_m=float(gp("highway_exit_roi_x_m")),
        generic_sign_roi_x_m=float(gp("generic_sign_roi_x_m")),
        stop_sign_slowdown_start_x_m=float(gp("stop_sign_slowdown_start_x_m")),
        stop_sign_stop_x_m=float(gp("stop_sign_stop_x_m")),
        use_path_sign_roi=bool(gp("use_path_sign_roi")),
        stop_sign_detection_s_max_m=float(gp("stop_sign_detection_s_max_m")),
        traffic_light_detection_s_max_m=float(gp("traffic_light_detection_s_max_m")),
        parking_sign_detection_s_max_m=float(gp("parking_sign_detection_s_max_m")),
        crosswalk_sign_detection_s_max_m=float(gp("crosswalk_sign_detection_s_max_m")),
        highway_enter_sign_detection_s_max_m=float(gp("highway_enter_sign_detection_s_max_m")),
        highway_exit_sign_detection_s_max_m=float(gp("highway_exit_sign_detection_s_max_m")),
        generic_sign_detection_s_max_m=float(gp("generic_sign_detection_s_max_m")),
        sign_detection_d_half_m=float(gp("sign_detection_d_half_m")),
        sign_event_s_max_m=float(gp("sign_event_s_max_m")),
        stop_sign_slowdown_start_s_m=float(gp("stop_sign_slowdown_start_s_m")),
        stop_sign_stop_s_m=float(gp("stop_sign_stop_s_m")),
        stop_sign_use_stopline_stop=bool(gp("stop_sign_use_stopline_stop")),
        stopline_points_topic=str(gp("stopline_points_topic")),
        stopline_stop_x_m=float(gp("stopline_stop_x_m")),
        stopline_min_x_m=float(gp("stopline_min_x_m")),
        stopline_max_x_m=float(gp("stopline_max_x_m")),
        stopline_y_half_m=float(gp("stopline_y_half_m")),
        stopline_stale_timeout_sec=float(gp("stopline_stale_timeout_sec")),
        stopline_confirm_frames=int(gp("stopline_confirm_frames")),
        stop_sign_pending_timeout_sec=float(gp("stop_sign_pending_timeout_sec")),
        crosswalk_release_margin_m=float(gp("crosswalk_release_margin_m")),
        crosswalk_fallback_distance_m=float(gp("crosswalk_fallback_distance_m")),
        parking_zone_target_speed=float(gp("parking_zone_target_speed")),
        parking_zone_exit_reset_sec=float(gp("parking_zone_exit_reset_sec")),
        crosswalk_zone_boxes=str(gp("crosswalk_zone_boxes")),
        parking_sign_zone_boxes=str(gp("parking_sign_zone_boxes")),
        # class ids (normalized)
        lane_change_class_ids=_normalize_int_list(gp("lane_change_class_ids")),
        lights_class_ids=_normalize_int_list(gp("lights_class_ids")),
        stop_class_ids=_normalize_int_list(gp("stop_class_ids")),
        highway_enter_class_ids=_normalize_int_list(gp("highway_enter_class_ids")),
        highway_exit_class_ids=_normalize_int_list(gp("highway_exit_class_ids")),
        crosswalk_class_ids=_normalize_int_list(gp("crosswalk_class_ids")),
        path_stop_class_ids=_normalize_int_list(gp("path_stop_class_ids")),
        park_class_ids=_normalize_int_list(gp("park_class_ids")),

        # vehicle-on-path reasoning
        car_class_id=int(gp("car_class_id")),
        car_min_score=float(gp("car_min_score")),
        car_box_length_m=float(gp("car_box_length_m")),
        car_box_width_m=float(gp("car_box_width_m")),
        car_box_height_m=float(gp("car_box_height_m")),
        rear_anchor_shift_ratio=float(gp("rear_anchor_shift_ratio")),
        car_max_projection_distance_m=float(gp("car_max_projection_distance_m")),
        car_max_range_m=float(gp("car_max_range_m")),
        car_min_s_ahead_m=float(gp("car_min_s_ahead_m")),
        car_blocking_s_max_m=float(gp("car_blocking_s_max_m")),
        car_stop_s_max_m=float(gp("car_stop_s_max_m")),
        car_require_forward_detection=bool(gp("car_require_forward_detection")),
        car_min_forward_x_m=float(gp("car_min_forward_x_m")),
        car_track_timeout_sec=float(gp("car_track_timeout_sec")),
        car_track_match_distance_m=float(gp("car_track_match_distance_m")),
        car_current_lane_half_width_m=float(gp("car_current_lane_half_width_m")),
        car_width_overlap_margin_m=float(gp("car_width_overlap_margin_m")),
        car_min_lane_overlap_m=float(gp("car_min_lane_overlap_m")),
        car_blocking_confirm_frames=int(gp("car_blocking_confirm_frames")),
        car_projection_use_path_order=bool(gp("car_projection_use_path_order")),
        car_projection_backtrack_m=float(gp("car_projection_backtrack_m")),
        car_projection_forward_m=float(gp("car_projection_forward_m")),
        car_d_lpf_alpha=float(gp("car_d_lpf_alpha")),
        car_lane_hysteresis_m=float(gp("car_lane_hysteresis_m")),
        car_d_outlier_jump_m=float(gp("car_d_outlier_jump_m")),
        car_d_outlier_hold_sec=float(gp("car_d_outlier_hold_sec")),

        # confirmation/holding
        stop_confirm_frames=int(gp("stop_confirm_frames")),
        pedestrian_confirm_frames=int(gp("pedestrian_confirm_frames")),
        crosswalk_confirm_frames=int(gp("crosswalk_confirm_frames")),
        lane_change_max_hold_sec=float(gp("lane_change_max_hold_sec")),
        mission_event_hold_sec=float(gp("mission_event_hold_sec")),
        stop_hold_sec=float(gp("stop_hold_sec")),
        stop_cooldown_sec=float(gp("stop_cooldown_sec")),
        crosswalk_max_hold_sec=float(gp("crosswalk_max_hold_sec")),
        pedestrian_hold_sec=float(gp("pedestrian_hold_sec")),
        blocking_count_hold_sec=float(gp("blocking_count_hold_sec")),
        obstacle_hold_sec=float(gp("obstacle_hold_sec")),
        use_tracked_objects=bool(gp("use_tracked_objects")),
        tracked_objects_topic=str(gp("tracked_objects_topic")),
        tracked_car_class_id=int(gp("tracked_car_class_id")),
        tracked_obj_stale_timeout_sec=float(gp("tracked_obj_stale_timeout_sec")),
        parking_slot_occupancy_enabled=bool(gp("parking_slot_occupancy_enabled")),
        parking_slot_min_score=float(gp("parking_slot_min_score")),
        parking_slot_max_range_m=float(gp("parking_slot_max_range_m")),
        parking_slot_occupied_confirm_frames=int(
            gp("parking_slot_occupied_confirm_frames")
        ),
        parking_slot_free_confirm_frames=int(gp("parking_slot_free_confirm_frames")),
        parking_slot_observation_window_m=float(
            gp("parking_slot_observation_window_m")
        ),
        parking_slot_box_margin_x_m=float(gp("parking_slot_box_margin_x_m")),
        parking_slot_box_margin_y_m=float(gp("parking_slot_box_margin_y_m")),
        parking_mode_enter_topic=str(gp("parking_mode_enter_topic")),
        parking_mode_exit_topic=str(gp("parking_mode_exit_topic")),
        parking_slot_occupancy_topic=str(gp("parking_slot_occupancy_topic")),
        parking_target_slot_topic=str(gp("parking_target_slot_topic")),
        parking_target_slot_min_ahead_m=float(
            gp("parking_target_slot_min_ahead_m")
        ),
        publish_parking_slot_markers=bool(gp("publish_parking_slot_markers")),
        parking_slot_marker_topic=str(gp("parking_slot_marker_topic")),
        parking_slot_boxes=_normalize_float_list(gp("parking_slot_boxes")),
        blocking_vehicle_stop_outside_zone_enabled=bool(
            gp("blocking_vehicle_stop_outside_zone_enabled")
        ),
        blocking_suppress_after_lane_change_sec=float(
            gp("blocking_suppress_after_lane_change_sec")
        ),
        return_path_stop_during_suppress_enabled=bool(
            gp("return_path_stop_during_suppress_enabled")
        ),
        locked_obstacle_timeout_sec=float(gp("locked_obstacle_timeout_sec")),
        lock_on_start_timeout_sec=float(gp("lock_on_start_timeout_sec")),
        locked_obstacle_candidate_s_max=float(gp("locked_obstacle_candidate_s_max")),
        locked_pass_margin_m=float(gp("locked_pass_margin_m")),
        original_lane_clear_confirm_frames=int(
            gp("original_lane_clear_confirm_frames")
        ),
        original_lane_forward_check_s_min=float(
            gp("original_lane_forward_check_s_min")
        ),
        original_lane_forward_check_s_max=float(
            gp("original_lane_forward_check_s_max")
        ),
        lights_stop_enabled=bool(gp("lights_stop_enabled")),
        traffic_light_stop_colors=_normalize_int_list(gp("traffic_light_stop_colors")),
        traffic_light_stop_class_ids=_normalize_int_list(
            gp("traffic_light_stop_class_ids")
        ),
        traffic_light_slowdown_class_ids=_normalize_int_list(
            gp("traffic_light_slowdown_class_ids")
        ),
        traffic_light_green_class_ids=_normalize_int_list(
            gp("traffic_light_green_class_ids")
        ),
        traffic_light_slowdown_target_speed=float(
            gp("traffic_light_slowdown_target_speed")
        ),
        stop_sign_slowdown_target_speed=float(gp("stop_sign_slowdown_target_speed")),
        traffic_light_stop_s_m=float(gp("traffic_light_stop_s_m")),
        traffic_light_slowdown_start_s_m=float(gp("traffic_light_slowdown_start_s_m")),
        traffic_light_stop_hold_sec=float(gp("traffic_light_stop_hold_sec")),
        traffic_light_use_stopline_stop=bool(gp("traffic_light_use_stopline_stop")),
        traffic_light_pending_timeout_sec=float(gp("traffic_light_pending_timeout_sec")),
        traffic_light_stopline_confirm_frames=int(
            gp("traffic_light_stopline_confirm_frames")
        ),
        cruise_target_speed=float(gp("cruise_target_speed")),
        crosswalk_target_speed=float(gp("crosswalk_target_speed")),
        highway_target_speed=float(gp("highway_target_speed")),
        follow_target_speed=float(gp("follow_target_speed")),
        car_follow_enabled=bool(gp("car_follow_enabled")),
        parking_sign_topic=str(gp("parking_sign_topic")),
        parking_sign_confirm_frames=int(gp("parking_sign_confirm_frames")),
        parking_sign_rearm_on_miss=bool(gp("parking_sign_rearm_on_miss")),
        detection_event_min_confirm_frames=int(
            gp("detection_event_min_confirm_frames")
        ),
        detection_event_cooldown_sec=float(gp("detection_event_cooldown_sec")),
        detection_event_pos_quant_m=float(gp("detection_event_pos_quant_m")),
        detection_event_neighbor_cells=int(gp("detection_event_neighbor_cells")),
        pose_sync_tolerance_sec=float(gp("pose_sync_tolerance_sec")),
        pose_buffer_sec=float(gp("pose_buffer_sec")),
    )
    validate_config(cfg)
    return cfg


def validate_config(cfg: ObstacleRoiFilterConfig) -> None:
    if cfg.lane_width_m <= 0.0:
        raise ValueError("lane_width_m must be > 0")
    if cfg.s_min >= cfg.s_max:
        raise ValueError("s_min must be < s_max")
    if cfg.sign_roi_x_m < 0.0:
        raise ValueError("sign_roi_x_m must be >= 0")
    if cfg.stop_sign_slowdown_stop_x_m < 0.0:
        raise ValueError("stop_sign_slowdown_stop_x_m must be >= 0")
    if cfg.stop_sign_slowdown_stop_x_m > cfg.sign_roi_x_m:
        raise ValueError(
            "stop_sign_slowdown_stop_x_m must be <= sign_roi_x_m"
        )
    if cfg.lights_roi_x_m < 0.0:
        raise ValueError("lights_roi_x_m must be >= 0")
    if cfg.sign_roi_y_m < 0.0:
        raise ValueError("sign_roi_y_m must be >= 0")
    if cfg.park_sign_roi_x_m < 0.0:
        raise ValueError("park_sign_roi_x_m must be >= 0")
    if cfg.park_sign_roi_y_m < 0.0:
        raise ValueError("park_sign_roi_y_m must be >= 0")
    if cfg.crosswalk_sign_roi_x_m < 0.0:
        raise ValueError("crosswalk_sign_roi_x_m must be >= 0")
    if cfg.crosswalk_sign_roi_y_m < 0.0:
        raise ValueError("crosswalk_sign_roi_y_m must be >= 0")
    if cfg.crosswalk_release_margin_m < 0.0:
        raise ValueError("crosswalk_release_margin_m must be >= 0")
    if cfg.crosswalk_fallback_distance_m < 0.0:
        raise ValueError("crosswalk_fallback_distance_m must be >= 0")
    # XY mode per-class sign ROI + stop action gate.
    if cfg.stop_sign_roi_x_m < 0.0:
        raise ValueError("stop_sign_roi_x_m must be >= 0")
    if cfg.highway_enter_roi_x_m < 0.0:
        raise ValueError("highway_enter_roi_x_m must be >= 0")
    if cfg.highway_exit_roi_x_m < 0.0:
        raise ValueError("highway_exit_roi_x_m must be >= 0")
    if cfg.generic_sign_roi_x_m < 0.0:
        raise ValueError("generic_sign_roi_x_m must be >= 0")
    if cfg.stop_sign_stop_x_m < 0.0:
        raise ValueError("stop_sign_stop_x_m must be >= 0")
    if cfg.stop_sign_slowdown_start_x_m < cfg.stop_sign_stop_x_m:
        raise ValueError(
            "stop_sign_slowdown_start_x_m must be >= stop_sign_stop_x_m"
        )
    if cfg.stop_sign_roi_x_m < cfg.stop_sign_slowdown_start_x_m:
        raise ValueError(
            "stop_sign_roi_x_m must be >= stop_sign_slowdown_start_x_m"
        )
    # Path mode sign detection + stop action gate.
    if cfg.stop_sign_detection_s_max_m < 0.0:
        raise ValueError("stop_sign_detection_s_max_m must be >= 0")
    if cfg.traffic_light_detection_s_max_m < 0.0:
        raise ValueError("traffic_light_detection_s_max_m must be >= 0")
    if cfg.parking_sign_detection_s_max_m < 0.0:
        raise ValueError("parking_sign_detection_s_max_m must be >= 0")
    if cfg.crosswalk_sign_detection_s_max_m < 0.0:
        raise ValueError("crosswalk_sign_detection_s_max_m must be >= 0")
    if cfg.highway_enter_sign_detection_s_max_m < 0.0:
        raise ValueError("highway_enter_sign_detection_s_max_m must be >= 0")
    if cfg.highway_exit_sign_detection_s_max_m < 0.0:
        raise ValueError("highway_exit_sign_detection_s_max_m must be >= 0")
    if cfg.generic_sign_detection_s_max_m < 0.0:
        raise ValueError("generic_sign_detection_s_max_m must be >= 0")
    if cfg.sign_detection_d_half_m < 0.0:
        raise ValueError("sign_detection_d_half_m must be >= 0")
    if cfg.sign_event_s_max_m < 0.0:
        raise ValueError("sign_event_s_max_m must be >= 0")
    if cfg.stop_sign_stop_s_m < 0.0:
        raise ValueError("stop_sign_stop_s_m must be >= 0")
    if cfg.stop_sign_slowdown_start_s_m < cfg.stop_sign_stop_s_m:
        raise ValueError(
            "stop_sign_slowdown_start_s_m must be >= stop_sign_stop_s_m"
        )
    if cfg.stop_sign_detection_s_max_m < cfg.stop_sign_slowdown_start_s_m:
        raise ValueError(
            "stop_sign_detection_s_max_m must be >= stop_sign_slowdown_start_s_m"
        )
    if cfg.stopline_stop_x_m < 0.0:
        raise ValueError("stopline_stop_x_m must be >= 0")
    if cfg.stopline_min_x_m < 0.0:
        raise ValueError("stopline_min_x_m must be >= 0")
    if cfg.stopline_max_x_m < cfg.stopline_min_x_m:
        raise ValueError("stopline_max_x_m must be >= stopline_min_x_m")
    if cfg.stopline_y_half_m < 0.0:
        raise ValueError("stopline_y_half_m must be >= 0")
    if cfg.stopline_stale_timeout_sec < 0.0:
        raise ValueError("stopline_stale_timeout_sec must be >= 0")
    if cfg.stopline_confirm_frames < 1:
        raise ValueError("stopline_confirm_frames must be >= 1")
    if cfg.stop_sign_pending_timeout_sec < 0.0:
        raise ValueError("stop_sign_pending_timeout_sec must be >= 0")
    # Traffic light path action gate (v3).
    if cfg.traffic_light_stop_s_m < 0.0:
        raise ValueError("traffic_light_stop_s_m must be >= 0")
    if cfg.traffic_light_slowdown_start_s_m < cfg.traffic_light_stop_s_m:
        raise ValueError(
            "traffic_light_slowdown_start_s_m must be >= traffic_light_stop_s_m"
        )
    if cfg.traffic_light_detection_s_max_m < cfg.traffic_light_slowdown_start_s_m:
        raise ValueError(
            "traffic_light_detection_s_max_m must be >= traffic_light_slowdown_start_s_m"
        )
    if cfg.traffic_light_stop_hold_sec < 0.0:
        raise ValueError("traffic_light_stop_hold_sec must be >= 0")
    if cfg.traffic_light_pending_timeout_sec < 0.0:
        raise ValueError("traffic_light_pending_timeout_sec must be >= 0")
    if cfg.traffic_light_stopline_confirm_frames < 1:
        raise ValueError("traffic_light_stopline_confirm_frames must be >= 1")
    if cfg.traffic_light_slowdown_target_speed < 0.0:
        raise ValueError("traffic_light_slowdown_target_speed must be >= 0")
    if cfg.stop_sign_slowdown_target_speed < 0.0:
        raise ValueError("stop_sign_slowdown_target_speed must be >= 0")
    lights_set = set(int(c) for c in cfg.lights_class_ids)
    for cid in cfg.traffic_light_slowdown_class_ids:
        if int(cid) < 0:
            raise ValueError("traffic_light_slowdown_class_ids values must be >= 0")
        if lights_set and int(cid) not in lights_set:
            raise ValueError(
                "traffic_light_slowdown_class_ids must be subset of lights_class_ids"
            )
    for cid in cfg.traffic_light_stop_class_ids:
        if lights_set and int(cid) not in lights_set:
            raise ValueError(
                "traffic_light_stop_class_ids must be subset of lights_class_ids"
            )
    for cid in cfg.traffic_light_green_class_ids:
        if int(cid) < 0:
            raise ValueError("traffic_light_green_class_ids values must be >= 0")
        if lights_set and int(cid) not in lights_set:
            raise ValueError(
                "traffic_light_green_class_ids must be subset of lights_class_ids"
            )
    if set(int(c) for c in cfg.traffic_light_green_class_ids) & set(
        int(c) for c in cfg.traffic_light_stop_class_ids
    ):
        raise ValueError(
            "traffic_light_green_class_ids must not intersect "
            "traffic_light_stop_class_ids"
        )
    if cfg.projection_strict_path_order:
        if cfg.projection_max_index_advance_per_cycle < 1:
            raise ValueError("projection_max_index_advance_per_cycle must be >= 1")
        if cfg.projection_max_index_backtrack_per_cycle < 0:
            raise ValueError("projection_max_index_backtrack_per_cycle must be >= 0")
    if cfg.projection_seed_stale_timeout_sec < 0.0:
        raise ValueError("projection_seed_stale_timeout_sec must be >= 0")
    if cfg.projection_initial_search_max_s <= 0.0:
        raise ValueError("projection_initial_search_max_s must be > 0")
    if cfg.projection_stale_recovery_back_m < 0.0:
        raise ValueError("projection_stale_recovery_back_m must be >= 0")
    if cfg.projection_stale_recovery_forward_m <= 0.0:
        raise ValueError("projection_stale_recovery_forward_m must be > 0")
    if cfg.projection_heading_tol_deg <= 0.0 or cfg.projection_heading_tol_deg > 180.0:
        raise ValueError("projection_heading_tol_deg must be in (0, 180]")
    if cfg.car_min_score < 0.0:
        raise ValueError("car_min_score must be >= 0")
    if cfg.car_box_length_m <= 0.0:
        raise ValueError("car_box_length_m must be > 0")
    if cfg.car_box_width_m <= 0.0:
        raise ValueError("car_box_width_m must be > 0")
    if cfg.car_box_height_m <= 0.0:
        raise ValueError("car_box_height_m must be > 0")
    if cfg.rear_anchor_shift_ratio < 0.0:
        raise ValueError("rear_anchor_shift_ratio must be >= 0")
    if cfg.car_max_projection_distance_m < 0.0:
        raise ValueError("car_max_projection_distance_m must be >= 0")
    if cfg.car_max_range_m < 0.0:
        raise ValueError("car_max_range_m must be >= 0")
    if cfg.car_min_s_ahead_m < 0.0:
        raise ValueError("car_min_s_ahead_m must be >= 0")
    if cfg.car_blocking_s_max_m < cfg.car_min_s_ahead_m:
        raise ValueError("car_blocking_s_max_m must be >= car_min_s_ahead_m")
    if cfg.car_stop_s_max_m < cfg.car_min_s_ahead_m:
        raise ValueError("car_stop_s_max_m must be >= car_min_s_ahead_m")
    if cfg.car_stop_s_max_m > cfg.car_blocking_s_max_m:
        raise ValueError(
            "car_stop_s_max_m must be <= car_blocking_s_max_m "
            "(stop window must be subset of blocking window)"
        )
    if cfg.car_min_forward_x_m < 0.0:
        raise ValueError("car_min_forward_x_m must be >= 0")
    if cfg.car_track_timeout_sec < 0.0:
        raise ValueError("car_track_timeout_sec must be >= 0")
    if cfg.car_track_match_distance_m < 0.0:
        raise ValueError("car_track_match_distance_m must be >= 0")
    if cfg.car_current_lane_half_width_m < 0.0:
        raise ValueError("car_current_lane_half_width_m must be >= 0")
    if cfg.car_width_overlap_margin_m < 0.0:
        raise ValueError("car_width_overlap_margin_m must be >= 0")
    if cfg.car_min_lane_overlap_m < 0.0:
        raise ValueError("car_min_lane_overlap_m must be >= 0")
    if cfg.car_blocking_confirm_frames < 1:
        raise ValueError("car_blocking_confirm_frames must be >= 1")
    if cfg.car_projection_backtrack_m < 0.0:
        raise ValueError("car_projection_backtrack_m must be >= 0")
    if cfg.car_projection_forward_m < 0.0:
        raise ValueError("car_projection_forward_m must be >= 0")
    if not (0.0 <= cfg.car_d_lpf_alpha <= 1.0):
        raise ValueError("car_d_lpf_alpha must be in [0, 1]")
    if cfg.car_lane_hysteresis_m < 0.0:
        raise ValueError("car_lane_hysteresis_m must be >= 0")
    if cfg.car_d_outlier_jump_m < 0.0:
        raise ValueError("car_d_outlier_jump_m must be >= 0")
    if cfg.car_d_outlier_hold_sec < 0.0:
        raise ValueError("car_d_outlier_hold_sec must be >= 0")
    if cfg.blocking_count_hold_sec < 0.0:
        raise ValueError("blocking_count_hold_sec must be >= 0")
    if cfg.obstacle_hold_sec < 0.0:
        raise ValueError("obstacle_hold_sec must be >= 0")
    if cfg.pedestrian_hold_sec < 0.0:
        raise ValueError("pedestrian_hold_sec must be >= 0")
    if cfg.pedestrian_confirm_frames < 1:
        raise ValueError("pedestrian_confirm_frames must be >= 1")
    if cfg.locked_marker_box_length_m <= 0.0:
        raise ValueError("locked_marker_box_length_m must be > 0")
    if cfg.locked_marker_box_width_m <= 0.0:
        raise ValueError("locked_marker_box_width_m must be > 0")
    if cfg.locked_marker_box_height_m <= 0.0:
        raise ValueError("locked_marker_box_height_m must be > 0")
    if cfg.locked_obstacle_history_max_markers < 0:
        raise ValueError("locked_obstacle_history_max_markers must be >= 0")
    if cfg.control_lookahead_state_timeout_sec < 0.0:
        raise ValueError("control_lookahead_state_timeout_sec must be >= 0")
    if cfg.control_target_corridor_margin_m < 0.0:
        raise ValueError("control_target_corridor_margin_m must be >= 0")
    if cfg.near_path_backtrack_m < 0.0:
        raise ValueError("near_path_backtrack_m must be >= 0")
    if cfg.near_path_forward_m < 0.0:
        raise ValueError("near_path_forward_m must be >= 0")
    if cfg.near_path_resample_ds <= 0.0:
        raise ValueError("near_path_resample_ds must be > 0")
    if cfg.near_path_min_span_m < 0.0:
        raise ValueError("near_path_min_span_m must be >= 0")
    if cfg.progress_regression_reset_m < 0.0:
        raise ValueError("progress_regression_reset_m must be >= 0")
    if cfg.car_blocking_window_lifetime_sec < 0.0:
        raise ValueError("car_blocking_window_lifetime_sec must be >= 0")
    if cfg.car_blocking_window_ds <= 0.0:
        raise ValueError("car_blocking_window_ds must be > 0")
    if cfg.locked_obstacle_timeout_sec < 0.0:
        raise ValueError("locked_obstacle_timeout_sec must be >= 0")
    if cfg.blocking_suppress_after_lane_change_sec < 0.0:
        raise ValueError("blocking_suppress_after_lane_change_sec must be >= 0")
    if cfg.lock_on_start_timeout_sec < 0.0:
        raise ValueError("lock_on_start_timeout_sec must be >= 0")
    if cfg.locked_obstacle_candidate_s_max < 0.0:
        raise ValueError("locked_obstacle_candidate_s_max must be >= 0")
    if cfg.locked_pass_margin_m < 0.0:
        raise ValueError("locked_pass_margin_m must be >= 0")
    if cfg.original_lane_clear_confirm_frames < 1:
        raise ValueError("original_lane_clear_confirm_frames must be >= 1")
    if cfg.original_lane_forward_check_s_min < 0.0:
        raise ValueError("original_lane_forward_check_s_min must be >= 0")
    if (
        cfg.original_lane_forward_check_s_max
        < cfg.original_lane_forward_check_s_min
    ):
        raise ValueError(
            "original_lane_forward_check_s_max must be >= original_lane_forward_check_s_min"
        )
    for color in cfg.traffic_light_stop_colors:
        if color not in (0, 1, 2):
            raise ValueError("traffic_light_stop_colors values must be 0, 1, or 2")
    for cid in cfg.traffic_light_stop_class_ids:
        if int(cid) < 0:
            raise ValueError("traffic_light_stop_class_ids values must be >= 0")
    if cfg.cruise_target_speed < 0.0:
        raise ValueError("cruise_target_speed must be >= 0")
    if cfg.crosswalk_target_speed < 0.0:
        raise ValueError("crosswalk_target_speed must be >= 0")
    if cfg.highway_target_speed < 0.0:
        raise ValueError("highway_target_speed must be >= 0")
    if cfg.follow_target_speed < 0.0:
        raise ValueError("follow_target_speed must be >= 0")
    if cfg.parking_sign_confirm_frames < 1:
        raise ValueError("parking_sign_confirm_frames must be >= 1")
    if cfg.detection_event_min_confirm_frames < 1:
        raise ValueError("detection_event_min_confirm_frames must be >= 1")
    if cfg.detection_event_cooldown_sec < 0.0:
        raise ValueError("detection_event_cooldown_sec must be >= 0")
    if cfg.detection_event_pos_quant_m < 0.0:
        raise ValueError("detection_event_pos_quant_m must be >= 0")
    if cfg.detection_event_neighbor_cells < 0:
        raise ValueError("detection_event_neighbor_cells must be >= 0")
    if cfg.pose_sync_tolerance_sec < 0.0:
        raise ValueError("pose_sync_tolerance_sec must be >= 0")
    if cfg.pose_buffer_sec < 0.0:
        raise ValueError("pose_buffer_sec must be >= 0")
    if cfg.parking_slot_occupancy_enabled:
        if len(cfg.parking_slot_boxes) != 40:
            raise ValueError(
                "parking_slot_boxes must contain exactly 40 floats "
                "(10 AABB × [x_min, y_min, x_max, y_max]) "
                "when parking_slot_occupancy_enabled=True"
            )
        for i in range(10):
            x_min, y_min, x_max, y_max = cfg.parking_slot_boxes[4 * i : 4 * i + 4]
            if not (x_min < x_max and y_min < y_max):
                raise ValueError(
                    f"parking_slot_boxes[{i}] invalid: "
                    f"need x_min < x_max and y_min < y_max "
                    f"(got [{x_min}, {y_min}, {x_max}, {y_max}])"
                )
    if cfg.parking_slot_min_score < 0.0:
        raise ValueError("parking_slot_min_score must be >= 0")
    if cfg.parking_slot_max_range_m <= 0.0:
        raise ValueError("parking_slot_max_range_m must be > 0")
    if cfg.parking_slot_occupied_confirm_frames <= 0:
        raise ValueError("parking_slot_occupied_confirm_frames must be > 0")
    if cfg.parking_slot_free_confirm_frames <= 0:
        raise ValueError("parking_slot_free_confirm_frames must be > 0")
    if cfg.parking_slot_observation_window_m <= 0.0:
        raise ValueError("parking_slot_observation_window_m must be > 0")
    if cfg.parking_slot_occupancy_enabled:
        for i in range(10):
            x_min, y_min, x_max, y_max = cfg.parking_slot_boxes[4 * i : 4 * i + 4]
            if x_min - cfg.parking_slot_box_margin_x_m >= x_max + cfg.parking_slot_box_margin_x_m:
                raise ValueError(
                    f"parking_slot_box_margin_x_m too negative for slot {i + 1}"
                )
            if y_min - cfg.parking_slot_box_margin_y_m >= y_max + cfg.parking_slot_box_margin_y_m:
                raise ValueError(
                    f"parking_slot_box_margin_y_m too negative for slot {i + 1}"
                )
    # parking_target_slot_min_ahead_m: 음수 허용 (camera offset 보정).
