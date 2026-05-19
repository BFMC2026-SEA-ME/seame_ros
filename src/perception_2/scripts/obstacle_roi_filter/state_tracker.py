#!/usr/bin/env python3
# coding: utf-8
"""State tracking for obstacle_roi_filter."""

from dataclasses import dataclass


LONGITUDINAL_COMMAND_CRUISE = 0
LONGITUDINAL_COMMAND_CHANGE = 1
LONGITUDINAL_COMMAND_STOP = 2

LONGITUDINAL_REASON_NONE = 0
LONGITUDINAL_REASON_PEDESTRIAN = 1
LONGITUDINAL_REASON_STOP_SIGN = 2
LONGITUDINAL_REASON_TRAFFIC_LIGHT = 3
LONGITUDINAL_REASON_CROSSWALK = 4
LONGITUDINAL_REASON_HIGHWAY_PROFILE = 5
LONGITUDINAL_REASON_PARKING = 6
LONGITUDINAL_REASON_CAR_FOLLOW = 7
LONGITUDINAL_REASON_CAR_STOP = 8

LATERAL_COMMAND_KEEP_LANE = 0
LATERAL_COMMAND_LANE_CHANGE = 1

LATERAL_REASON_NONE = 0
LATERAL_REASON_OBSTACLE = 1


@dataclass(frozen=True)
class LongitudinalDecision:
    command: int
    reason: int
    highway_mode: bool
    target_speed: float


@dataclass(frozen=True)
class LateralDecision:
    command: int
    reason: int


@dataclass
class FilterState:
    lane_change_count: int = 0
    front_blocking_count: int = 0
    pedestrian_count: int = 0
    stop_count: int = 0
    crosswalk_count: int = 0

    lane_change_needed: bool = False
    stop_required: bool = False
    crosswalk_required: bool = False
    crosswalk_active: bool = False
    crosswalk_zone_slowdown_active: bool = False
    crosswalk_sign_slowdown_active: bool = False
    stop_sign_slowdown_active: bool = False
    stop_sign_slowdown_x: float = 0.0
    # Path mode: ego 기준 slowdown trigger 거리 (ds = s_p - s_car).
    stop_sign_slowdown_ds: float = 0.0
    stop_sign_pending: bool = False
    path_obstacle_active: bool = False
    front_blocking_vehicle_active: bool = False
    return_path_stop_active: bool = False
    locked_obstacle_active: bool = False
    locked_track_id: int = -1
    locked_s_obs: float = 0.0
    locked_d_obs: float = 0.0
    locked_x: float = 0.0
    locked_y: float = 0.0
    locked_z: float = 0.0
    locked_width_est: float = 0.0
    locked_length_est: float = 0.0
    locked_yaw: float = 0.0
    locked_seen_count: int = 0
    locked_confirmed: bool = False
    locked_range_m: float = 0.0
    locked_confidence: float = 0.0
    locked_class_name: str = ""
    locked_last_seen_ns: int = 0
    locked_start_ns: int = 0
    locked_start_ego_s: float = 0.0
    locked_passed: bool = False
    locked_stop_candidate: bool = False
    locked_obstacle_stale: bool = False
    original_lane_front_clear: bool = False
    original_lane_clear_count: int = 0

    highway_mode: bool = False

    lane_change_detected: bool = False
    pedestrian_on_path: bool = False
    stop_sign_detected: bool = False
    traffic_light_detected: bool = False
    traffic_light_color: int = -1
    traffic_light_stop_active: bool = False
    # v3: 거리 기반 신호등 분기 state
    traffic_light_slowdown_active: bool = False
    traffic_light_slowdown_color: int = -1   # 11=RED, 12=YELLOW (디버깅용)
    traffic_light_pending: bool = False
    _traffic_light_stop_until_ns: int = 0    # mini-latch 종료 timestamp
    crosswalk_detected: bool = False
    parking_detected: bool = False
    highway_enter_detected: bool = False
    highway_exit_detected: bool = False
    path_in_lane_change_zone: bool = False
    path_state_zone_valid: bool = False
    path_in_highway_zone: bool = False
    path_highway_zone_valid: bool = False
    path_in_highway_enter_gate_zone: bool = False
    path_highway_enter_gate_valid: bool = False
    _highway_zone_was_active: bool = False
    path_in_crosswalk_zone: bool = False
    path_crosswalk_zone_valid: bool = False
    _crosswalk_zone_was_active: bool = False

    car_s: float = 0.0
    _has_car_s: bool = False
    _lane_change_true_start_ns: int = 0
    _mission_event_code: int = 0
    _mission_event_until_ns: int = 0
    _stop_active_until_ns: int = 0
    _stop_ignore_until_ns: int = 0
    _stop_hold_reason: int = LONGITUDINAL_REASON_NONE
    _stop_sign_pending_until_ns: int = 0
    _stopline_stop_confirm_count: int = 0
    _traffic_light_pending_until_ns: int = 0
    _traffic_light_stopline_confirm_count: int = 0
    _crosswalk_release_s: float = -1.0
    _crosswalk_active_until_ns: int = 0
    # Timestamp of the last frame where blocking_confirmed was True.
    # Used to protect pre-zone stop locks from stale-clear when detection
    # is momentarily lost but blocking was recently confirmed.
    _blocking_confirmed_last_ns: int = 0


class StateTracker:
    def __init__(self) -> None:
        self.state = FilterState()

    def _clear_detection_flags(self) -> None:
        st = self.state
        st.lane_change_detected = False
        st.pedestrian_on_path = False
        st.stop_sign_detected = False
        st.traffic_light_detected = False
        st.traffic_light_slowdown_active = False
        st.traffic_light_slowdown_color = -1
        st.crosswalk_detected = False
        st.parking_detected = False
        st.highway_enter_detected = False
        st.highway_exit_detected = False

    def reset_on_no_path(self) -> None:
        st = self.state
        st.lane_change_count = 0
        st.front_blocking_count = 0
        st.pedestrian_count = 0
        st.stop_count = 0
        st.crosswalk_count = 0
        st.lane_change_needed = False
        st.stop_required = False
        st.crosswalk_required = False
        st.crosswalk_active = False
        st.crosswalk_zone_slowdown_active = False
        st.crosswalk_sign_slowdown_active = False
        st.stop_sign_slowdown_active = False
        st.stop_sign_slowdown_x = 0.0
        st.stop_sign_slowdown_ds = 0.0
        st.stop_sign_pending = False
        st.path_obstacle_active = False
        st.front_blocking_vehicle_active = False
        st.return_path_stop_active = False
        st.traffic_light_stop_active = False
        st.traffic_light_slowdown_active = False
        st.traffic_light_slowdown_color = -1
        st.traffic_light_pending = False
        st._traffic_light_stop_until_ns = 0
        st.path_in_lane_change_zone = False
        st.path_state_zone_valid = False
        st.path_in_highway_zone = False
        st.path_highway_zone_valid = False
        st.path_in_highway_enter_gate_zone = False
        st.path_highway_enter_gate_valid = False
        st._highway_zone_was_active = False
        st.path_in_crosswalk_zone = False
        st.path_crosswalk_zone_valid = False
        st._crosswalk_zone_was_active = False
        st._lane_change_true_start_ns = 0
        st._stop_sign_pending_until_ns = 0
        st._stopline_stop_confirm_count = 0
        st._traffic_light_pending_until_ns = 0
        st._traffic_light_stopline_confirm_count = 0
        st._crosswalk_release_s = -1.0
        st._crosswalk_active_until_ns = 0
        st._blocking_confirmed_last_ns = 0
        self.clear_locked_obstacle()
        self._clear_detection_flags()

    def clear_path_dependent_state(self) -> None:
        """Reset only path-dependent state. Sign/light/parking state is preserved.

        Used when path/projection becomes unavailable. stop_count, crosswalk_count,
        stop_required, traffic_light_stop_active 같은 path-independent sign state 는
        지우지 않는다 — 그래야 path-independent fallback 에서 sign trigger 가 계속 동작.
        """
        st = self.state
        st.lane_change_count = 0
        st.front_blocking_count = 0
        st.pedestrian_count = 0
        st.lane_change_needed = False
        st.lane_change_detected = False
        st.pedestrian_on_path = False
        st.path_obstacle_active = False
        st.front_blocking_vehicle_active = False
        st.return_path_stop_active = False
        st.path_in_lane_change_zone = False
        st.path_state_zone_valid = False
        st.path_in_highway_zone = False
        st.path_highway_zone_valid = False
        st.path_in_highway_enter_gate_zone = False
        st.path_highway_enter_gate_valid = False
        st._highway_zone_was_active = False
        st.path_in_crosswalk_zone = False
        st.path_crosswalk_zone_valid = False
        st.crosswalk_zone_slowdown_active = False
        st._crosswalk_zone_was_active = False
        st._lane_change_true_start_ns = 0
        st._crosswalk_release_s = -1.0
        st._blocking_confirmed_last_ns = 0
        self.clear_locked_obstacle()
        self._sync_crosswalk_active()

    def _sync_crosswalk_active(self) -> None:
        st = self.state
        st.crosswalk_active = bool(
            st.crosswalk_zone_slowdown_active
            or st.crosswalk_sign_slowdown_active
        )

    def set_traffic_light_color(self, color: int) -> None:
        self.state.traffic_light_color = int(color)

    def set_path_lane_change_zone(
        self, *, in_lane_change_zone: bool, valid: bool
    ) -> None:
        st = self.state
        st.path_in_lane_change_zone = bool(in_lane_change_zone)
        st.path_state_zone_valid = bool(valid)

    def set_path_highway_zone(
        self, *, in_highway_zone: bool, valid: bool
    ) -> None:
        st = self.state
        st.path_in_highway_zone = bool(in_highway_zone)
        st.path_highway_zone_valid = bool(valid)

    def set_path_highway_enter_gate_zone(
        self, *, in_highway_enter_gate_zone: bool, valid: bool
    ) -> None:
        st = self.state
        st.path_in_highway_enter_gate_zone = bool(in_highway_enter_gate_zone)
        st.path_highway_enter_gate_valid = bool(valid)

    def set_path_crosswalk_zone(
        self, *, in_crosswalk_zone: bool, valid: bool
    ) -> None:
        st = self.state
        st.path_in_crosswalk_zone = bool(in_crosswalk_zone)
        st.path_crosswalk_zone_valid = bool(valid)

    def apply_crosswalk_zone_edge(self, now_ns: int, cfg) -> None:
        st = self.state

        cw_zone_active = bool(
            st.path_crosswalk_zone_valid and st.path_in_crosswalk_zone
        )
        st.crosswalk_zone_slowdown_active = cw_zone_active
        st._crosswalk_zone_was_active = cw_zone_active
        self._sync_crosswalk_active()

    def clear_locked_obstacle(self) -> None:
        st = self.state
        st.locked_obstacle_active = False
        st.locked_track_id = -1
        st.locked_s_obs = 0.0
        st.locked_d_obs = 0.0
        st.locked_x = 0.0
        st.locked_y = 0.0
        st.locked_z = 0.0
        st.locked_width_est = 0.0
        st.locked_length_est = 0.0
        st.locked_yaw = 0.0
        st.locked_seen_count = 0
        st.locked_confirmed = False
        st.locked_range_m = 0.0
        st.locked_confidence = 0.0
        st.locked_class_name = ""
        st.locked_last_seen_ns = 0
        st.locked_start_ns = 0
        st.locked_start_ego_s = 0.0
        st.locked_passed = False
        st.locked_stop_candidate = False
        st.locked_obstacle_stale = False
        st.original_lane_front_clear = False
        st.original_lane_clear_count = 0

    def _clear_stop_sign_pending(self) -> None:
        st = self.state
        st.stop_sign_pending = False
        st.stop_sign_slowdown_active = False
        st.stop_sign_slowdown_x = 0.0
        st.stop_sign_slowdown_ds = 0.0
        st._stop_sign_pending_until_ns = 0
        st._stopline_stop_confirm_count = 0

    def _clear_traffic_light_pending(self, *, clear_slowdown: bool = True) -> None:
        st = self.state
        st.traffic_light_pending = False
        st.traffic_light_stop_active = False
        if clear_slowdown:
            st.traffic_light_slowdown_active = False
            st.traffic_light_slowdown_color = -1
        st._traffic_light_pending_until_ns = 0
        st._traffic_light_stopline_confirm_count = 0
        st._traffic_light_stop_until_ns = 0

    def apply_stopline_stop(
        self, now_ns: int, cfg, *, stopline_stop_ready: bool
    ) -> None:
        if not bool(getattr(cfg, "stop_sign_use_stopline_stop", False)):
            return

        st = self.state
        if now_ns < st._stop_ignore_until_ns:
            self._clear_stop_sign_pending()
            return

        pending_expired = bool(
            st.stop_sign_pending
            and st._stop_sign_pending_until_ns > 0
            and now_ns >= st._stop_sign_pending_until_ns
        )
        if pending_expired:
            self._clear_stop_sign_pending()
            return

        if not st.stop_sign_pending:
            st._stopline_stop_confirm_count = 0
            st.stop_sign_slowdown_active = False
            return

        st.stop_sign_slowdown_active = True
        if st.path_obstacle_active:
            st._stopline_stop_confirm_count = 0
            return

        if stopline_stop_ready:
            st._stopline_stop_confirm_count += 1
        else:
            st._stopline_stop_confirm_count = 0

        if st._stopline_stop_confirm_count < max(1, int(cfg.stopline_confirm_frames)):
            return

        hold_ns = int(max(0.0, cfg.stop_hold_sec) * 1e9)
        cooldown_ns = int(max(0.0, cfg.stop_cooldown_sec) * 1e9)
        st._stop_hold_reason = LONGITUDINAL_REASON_STOP_SIGN
        st._stop_active_until_ns = max(st._stop_active_until_ns, now_ns + hold_ns)
        st._stop_ignore_until_ns = st._stop_active_until_ns + cooldown_ns
        self._clear_stop_sign_pending()

    def apply_traffic_light_stopline_stop(
        self, now_ns: int, cfg, *, stopline_stop_ready: bool
    ) -> None:
        if not bool(getattr(cfg, "traffic_light_use_stopline_stop", False)):
            return

        st = self.state
        if now_ns < st._stop_ignore_until_ns:
            self._clear_traffic_light_pending(clear_slowdown=True)
            return

        pending_expired = bool(
            st.traffic_light_pending
            and st._traffic_light_pending_until_ns > 0
            and now_ns >= st._traffic_light_pending_until_ns
        )
        if pending_expired:
            self._clear_traffic_light_pending(clear_slowdown=True)
            return

        if not st.traffic_light_pending:
            st._traffic_light_stopline_confirm_count = 0
            return

        st.traffic_light_slowdown_active = True
        if st.traffic_light_slowdown_color < 0:
            stop_ids = list(getattr(cfg, "traffic_light_stop_class_ids", []))
            st.traffic_light_slowdown_color = int(stop_ids[0]) if stop_ids else -1
        if st.path_obstacle_active:
            st._traffic_light_stopline_confirm_count = 0
            return

        if stopline_stop_ready:
            st._traffic_light_stopline_confirm_count += 1
        else:
            st._traffic_light_stopline_confirm_count = 0

        confirm_frames = max(
            1, int(getattr(cfg, "traffic_light_stopline_confirm_frames", 1))
        )
        if st._traffic_light_stopline_confirm_count < confirm_frames:
            return

        hold_ns = int(max(0.0, cfg.stop_hold_sec) * 1e9)
        cooldown_ns = int(max(0.0, cfg.stop_cooldown_sec) * 1e9)
        st._stop_hold_reason = LONGITUDINAL_REASON_TRAFFIC_LIGHT
        st._stop_active_until_ns = max(st._stop_active_until_ns, now_ns + hold_ns)
        st._stop_ignore_until_ns = st._stop_active_until_ns + cooldown_ns
        self._clear_traffic_light_pending(clear_slowdown=True)

    def _lane_change_trigger_ready(self) -> bool:
        st = self.state
        return bool(st.path_state_zone_valid and st.path_in_lane_change_zone)

    def set_locked_obstacle(
        self,
        *,
        track_id: int,
        s_obs: float,
        d_obs: float,
        x: float,
        y: float,
        z: float,
        width_est: float,
        length_est: float,
        yaw: float,
        seen_count: int,
        confirmed: bool,
        range_m: float,
        confidence: float,
        class_name: str,
        now_ns: int,
        ego_s: float,
    ) -> None:
        st = self.state
        st.locked_obstacle_active = True
        st.locked_track_id = int(track_id)
        st.locked_s_obs = float(s_obs)
        st.locked_d_obs = float(d_obs)
        st.locked_x = float(x)
        st.locked_y = float(y)
        st.locked_z = float(z)
        st.locked_width_est = float(width_est)
        st.locked_length_est = float(length_est)
        st.locked_yaw = float(yaw)
        st.locked_seen_count = int(seen_count)
        st.locked_confirmed = bool(confirmed)
        st.locked_range_m = float(range_m)
        st.locked_confidence = float(confidence)
        st.locked_class_name = str(class_name)
        st.locked_last_seen_ns = int(now_ns)
        st.locked_start_ns = int(now_ns)
        st.locked_start_ego_s = float(ego_s)
        st.locked_passed = False
        st.locked_obstacle_stale = False
        st.original_lane_front_clear = False
        st.original_lane_clear_count = 0

    def apply_hits(
        self,
        hits,
        now_ns: int,
        cfg,
        *,
        car_s=None,
        crosswalk_release_s=None,
        vehicle_blocking_active=None,
        stopline_stop_ready=False,
    ) -> None:
        st = self.state

        if car_s is None:
            car_s = hits.car_s
        if crosswalk_release_s is None:
            crosswalk_release_s = hits.crosswalk_release_s

        blocking_active = bool(vehicle_blocking_active)
        st.front_blocking_vehicle_active = blocking_active
        if blocking_active:
            st.front_blocking_count += 1
        else:
            hold_ns = int(
                max(0.0, getattr(cfg, "blocking_count_hold_sec", 0.0)) * 1e9
            )
            recently_confirmed = (
                st._blocking_confirmed_last_ns > 0
                and hold_ns > 0
                and (now_ns - st._blocking_confirmed_last_ns) <= hold_ns
            )
            if recently_confirmed:
                # detection miss 직후에도 count를 confirm_frames-1로 유지해
                # 다음 프레임에 바로 confirmed 상태로 복귀할 수 있게 한다.
                floor = max(0, int(getattr(cfg, "car_blocking_confirm_frames", 1)) - 1)
                st.front_blocking_count = max(floor, st.front_blocking_count - 1)
            else:
                st.front_blocking_count = 0
        if car_s is not None:
            st.car_s = float(car_s)
            st._has_car_s = True

        blocking_confirmed = st.front_blocking_count >= max(
            1, cfg.car_blocking_confirm_frames
        )
        if blocking_confirmed:
            st._blocking_confirmed_last_ns = now_ns
        st.pedestrian_on_path = bool(hits.path_obstacle_hit)
        st.stop_sign_detected = bool(hits.stop_sign_hit)
        st.traffic_light_detected = bool(hits.traffic_light_hit)
        st.crosswalk_detected = bool(hits.crosswalk_hit)
        st.parking_detected = bool(hits.park_hit)
        highway_enter_action_allowed = bool(
            st.path_highway_enter_gate_valid and st.path_in_highway_enter_gate_zone
        )
        st.highway_enter_detected = bool(
            hits.highway_enter_hit and highway_enter_action_allowed
        )
        st.highway_exit_detected = bool(hits.highway_exit_hit)

        # Stop sign action gate. stopline mode 에서는 기존 거리 기반 감속/정지를
        # 사용하지 않고, sign hit 는 pending slowdown 만 건다.
        use_path_action = bool(
            getattr(cfg, "use_path_sign_roi", False)
            and getattr(hits, "stop_sign_min_ds", None) is not None
        )
        use_stopline_stop = bool(getattr(cfg, "stop_sign_use_stopline_stop", False))
        stop_in_full_range = False
        stop_in_slowdown_range = False
        if use_stopline_stop:
            if hits.stop_sign_hit and now_ns >= st._stop_ignore_until_ns:
                pending_timeout_ns = int(
                    max(0.0, cfg.stop_sign_pending_timeout_sec) * 1e9
                )
                st.stop_sign_pending = True
                st._stop_sign_pending_until_ns = (
                    now_ns + pending_timeout_ns if pending_timeout_ns > 0 else 0
                )
                st.stop_sign_slowdown_active = True
                if getattr(hits, "stop_sign_min_ds", None) is not None:
                    st.stop_sign_slowdown_ds = float(hits.stop_sign_min_ds)
                    st.stop_sign_slowdown_x = 0.0
                elif hits.stop_sign_min_x is not None:
                    st.stop_sign_slowdown_x = float(hits.stop_sign_min_x)
                    st.stop_sign_slowdown_ds = 0.0
        elif use_path_action:
            stop_ds = float(hits.stop_sign_min_ds)
            stop_in_full_range = bool(
                hits.stop_sign_hit and stop_ds <= cfg.stop_sign_stop_s_m
            )
            stop_in_slowdown_range = bool(
                hits.stop_sign_hit
                and cfg.stop_sign_stop_s_m < stop_ds <= cfg.stop_sign_slowdown_start_s_m
            )
            st.stop_sign_slowdown_active = stop_in_slowdown_range
            st.stop_sign_slowdown_ds = stop_ds if stop_in_slowdown_range else 0.0
            st.stop_sign_slowdown_x = 0.0
        else:
            stop_x = hits.stop_sign_min_x
            stop_in_full_range = bool(
                hits.stop_sign_hit
                and stop_x is not None
                and stop_x <= cfg.stop_sign_stop_x_m
            )
            stop_in_slowdown_range = bool(
                hits.stop_sign_hit
                and stop_x is not None
                and cfg.stop_sign_stop_x_m < stop_x <= cfg.stop_sign_slowdown_start_x_m
            )
            st.stop_sign_slowdown_active = stop_in_slowdown_range
            st.stop_sign_slowdown_x = float(stop_x) if stop_in_slowdown_range else 0.0
            st.stop_sign_slowdown_ds = 0.0
        stop_sign_candidate_hit = stop_in_full_range
        # v3 신호등 결정: 거리 기반 stop / slowdown 분기.
        #   - in_stop_range: RED (stop_class_ids) + ds ≤ traffic_light_stop_s_m → STOP
        #   - in_slowdown_range: RED 또는 YELLOW (slowdown_class_ids) + stop_thr < ds ≤ slow_thr → flat slowdown
        # RED 깜빡임 대비 mini-latch (traffic_light_stop_hold_sec). GREEN detection 은 latch 즉시 release.
        nearest_light_cid = getattr(hits, "nearest_light_class_id", None)
        nearest_light_ds = getattr(hits, "nearest_light_min_ds", None)
        nearest_light_x = getattr(hits, "nearest_light_min_x", None)
        use_path_light = bool(getattr(cfg, "use_path_sign_roi", False)) and (
            nearest_light_ds is not None
        )
        light_cur = nearest_light_ds if use_path_light else nearest_light_x
        light_stop_thr = float(cfg.traffic_light_stop_s_m)
        light_slow_thr = float(cfg.traffic_light_slowdown_start_s_m)
        light_stop_set = set(int(c) for c in cfg.traffic_light_stop_class_ids)
        light_slowdown_set = set(int(c) for c in cfg.traffic_light_slowdown_class_ids)
        light_green_set = set(int(c) for c in cfg.traffic_light_green_class_ids)
        use_light_stopline_stop = bool(
            getattr(cfg, "traffic_light_use_stopline_stop", False)
        )

        in_light_stop_range = bool(
            cfg.lights_stop_enabled
            and nearest_light_cid is not None
            and int(nearest_light_cid) in light_stop_set
            and light_cur is not None
            and 0.0 <= float(light_cur) <= light_stop_thr
        )
        in_light_slowdown_range = bool(
            cfg.lights_stop_enabled
            and nearest_light_cid is not None
            and int(nearest_light_cid) in light_slowdown_set
            and light_cur is not None
            and not in_light_stop_range
            and 0.0 <= float(light_cur) <= light_slow_thr
        )

        traffic_light_stop_hit = False
        if use_light_stopline_stop:
            red_light_seen = bool(
                cfg.lights_stop_enabled
                and nearest_light_cid is not None
                and int(nearest_light_cid) in light_stop_set
                and light_cur is not None
                and 0.0 <= float(light_cur) <= light_slow_thr
            )
            slowdown_light_seen = bool(
                cfg.lights_stop_enabled
                and nearest_light_cid is not None
                and int(nearest_light_cid) in light_slowdown_set
                and light_cur is not None
                and 0.0 <= float(light_cur) <= light_slow_thr
            )
            green_light_seen = bool(
                nearest_light_cid is not None
                and int(nearest_light_cid) in light_green_set
            )

            if green_light_seen:
                self._clear_traffic_light_pending(clear_slowdown=True)
                if st._stop_hold_reason == LONGITUDINAL_REASON_TRAFFIC_LIGHT:
                    st._stop_active_until_ns = 0
                    st._stop_ignore_until_ns = 0
            elif red_light_seen and now_ns >= st._stop_ignore_until_ns:
                pending_timeout_ns = int(
                    max(0.0, cfg.traffic_light_pending_timeout_sec) * 1e9
                )
                st.traffic_light_pending = True
                st._traffic_light_pending_until_ns = (
                    now_ns + pending_timeout_ns if pending_timeout_ns > 0 else 0
                )
                st.traffic_light_slowdown_active = True
                st.traffic_light_slowdown_color = int(nearest_light_cid)
            elif slowdown_light_seen:
                st.traffic_light_slowdown_active = True
                st.traffic_light_slowdown_color = int(nearest_light_cid)
            elif not st.traffic_light_pending:
                st.traffic_light_slowdown_active = False
                st.traffic_light_slowdown_color = -1

            # Stopline mode intentionally bypasses legacy distance-based RED STOP.
            st.traffic_light_stop_active = False
        else:
            # Legacy traffic-light distance STOP. Disabled when stopline mode is enabled.
            if in_light_stop_range:
                light_hold_ns = int(max(0.0, cfg.traffic_light_stop_hold_sec) * 1e9)
                if light_hold_ns > 0:
                    st._traffic_light_stop_until_ns = max(
                        st._traffic_light_stop_until_ns, now_ns + light_hold_ns
                    )

            # GREEN detection → 즉시 latch release (RED→GREEN 출발 지연 방지).
            if (
                nearest_light_cid is not None
                and int(nearest_light_cid) in light_green_set
            ):
                st._traffic_light_stop_until_ns = 0

            light_stop_latched = now_ns < st._traffic_light_stop_until_ns
            traffic_light_stop_hit = bool(in_light_stop_range or light_stop_latched)
            st.traffic_light_slowdown_active = in_light_slowdown_range
            st.traffic_light_slowdown_color = (
                int(nearest_light_cid) if in_light_slowdown_range else -1
            )
        stop_sign_required = False

        st.lane_change_count = st.lane_change_count + 1 if hits.lane_change_hit else 0
        st.pedestrian_count = st.pedestrian_count + 1 if hits.path_obstacle_hit else 0
        st.stop_count = st.stop_count + 1 if (
            hits.stop_sign_hit if use_stopline_stop else stop_sign_candidate_hit
        ) else 0
        st.crosswalk_count = st.crosswalk_count + 1 if hits.crosswalk_hit else 0

        lane_change_trigger_ready = self._lane_change_trigger_ready()
        # Start the lane-change latch only after the vehicle reaches the
        # maneuver zone with a confirmed blocking car. Pre-zone blocking should
        # keep stop/lock behavior only.
        st.lane_change_needed = bool(blocking_confirmed and lane_change_trigger_ready)
        st.lane_change_detected = bool(st.lane_change_needed)
        st.path_obstacle_active = st.pedestrian_count >= max(
            1, cfg.pedestrian_confirm_frames
        )
        stop_sign_required = (
            False
            if use_stopline_stop
            else st.stop_count >= max(1, cfg.stop_confirm_frames)
        )
        st.traffic_light_stop_active = bool(traffic_light_stop_hit)
        st.stop_required = stop_sign_required or st.traffic_light_stop_active
        if st.path_obstacle_active:
            st.stop_required = True
        st.crosswalk_required = st.crosswalk_count >= max(
            1,
            int(getattr(cfg, "detection_event_min_confirm_frames", 3)),
            cfg.crosswalk_confirm_frames,
        )

        if (
            not use_stopline_stop
            and stop_sign_required
            and not st.path_obstacle_active
            and now_ns >= st._stop_ignore_until_ns
        ):
            hold_ns = int(max(0.0, cfg.stop_hold_sec) * 1e9)
            cooldown_ns = int(max(0.0, cfg.stop_cooldown_sec) * 1e9)
            st._stop_hold_reason = LONGITUDINAL_REASON_STOP_SIGN
            st._stop_active_until_ns = max(st._stop_active_until_ns, now_ns + hold_ns)
            st._stop_ignore_until_ns = st._stop_active_until_ns + cooldown_ns

        self.apply_traffic_light_stopline_stop(
            now_ns, cfg, stopline_stop_ready=bool(stopline_stop_ready)
        )
        self.apply_stopline_stop(
            now_ns, cfg, stopline_stop_ready=bool(stopline_stop_ready)
        )

        # 경로상 보행자 감지 시 최소 pedestrian_hold_sec 동안 STOP 유지.
        # detection 깜빡임에도 STOP이 끊기지 않게 하고, 보행자가 지나간 뒤에도
        # 최소 시간은 멈춰 있도록 보장한다.
        if st.path_obstacle_active:
            ped_hold_ns = int(max(0.0, getattr(cfg, "pedestrian_hold_sec", 0.0)) * 1e9)
            if ped_hold_ns > 0:
                st._stop_hold_reason = LONGITUDINAL_REASON_PEDESTRIAN
                st._stop_active_until_ns = max(
                    st._stop_active_until_ns, now_ns + ped_hold_ns
                )

        if st.crosswalk_required:
            hold_ns = int(max(0.0, cfg.crosswalk_max_hold_sec) * 1e9)
            st.crosswalk_sign_slowdown_active = True
            self._sync_crosswalk_active()
            st._crosswalk_active_until_ns = max(
                st._crosswalk_active_until_ns, now_ns + hold_ns
            )

            candidate_release_s = crosswalk_release_s
            if candidate_release_s is None and st._has_car_s:
                candidate_release_s = st.car_s + cfg.crosswalk_fallback_distance_m

            if candidate_release_s is not None:
                candidate_release_s = float(candidate_release_s)
                if st._crosswalk_release_s < 0.0:
                    st._crosswalk_release_s = candidate_release_s
                else:
                    st._crosswalk_release_s = max(
                        st._crosswalk_release_s, candidate_release_s
                    )

        if st.lane_change_needed:
            if st._lane_change_true_start_ns == 0:
                st._lane_change_true_start_ns = now_ns
        elif st._lane_change_true_start_ns > 0 and cfg.lane_change_max_hold_sec > 0.0:
            # Keep start timestamp so apply_lane_change_hold can maintain
            # a short latch even when per-frame hits momentarily drop.
            pass
        else:
            st._lane_change_true_start_ns = 0

        # Highway zone fallback: 표지판 감지 OR path 기반 zone edge.
        # zone_active = highway_node_ranges 내부 + Bool topic valid.
        # zone이 비어있거나 stale이면 zone_active=False.
        # HIGHWAYENTRANCE 표지판 latch는 별도 enter gate가 valid+true일 때만 허용한다.
        zone_active = bool(
            st.path_highway_zone_valid and st.path_in_highway_zone
        )
        zone_rising = zone_active and not st._highway_zone_was_active
        zone_falling = (not zone_active) and st._highway_zone_was_active

        if (hits.highway_enter_hit and highway_enter_action_allowed) or zone_rising:
            if not st.highway_mode:
                st.highway_mode = True
                self._set_mission_event(3, now_ns, cfg)
        if hits.highway_exit_hit or zone_falling:
            if st.highway_mode:
                st.highway_mode = False
                self._set_mission_event(4, now_ns, cfg)

        st._highway_zone_was_active = zone_active

    def apply_detection_timeout(self, now_ns: int, last_det_ns: int, cfg) -> None:
        st = self.state
        if cfg.detections_timeout_sec <= 0.0:
            return
        if (now_ns - last_det_ns) <= int(cfg.detections_timeout_sec * 1e9):
            return

        st.lane_change_count = 0
        st.front_blocking_count = 0
        st.pedestrian_count = 0
        st.stop_count = 0
        st.crosswalk_count = 0
        st.lane_change_needed = False
        st.stop_required = False
        st.crosswalk_required = False
        st.path_obstacle_active = False
        st.front_blocking_vehicle_active = False
        st.return_path_stop_active = False
        st.traffic_light_stop_active = False
        st.traffic_light_slowdown_active = False
        st.traffic_light_slowdown_color = -1
        st._traffic_light_stop_until_ns = 0
        st._lane_change_true_start_ns = 0
        self._clear_detection_flags()

    def apply_lane_change_hold(self, now_ns: int, cfg) -> None:
        st = self.state
        if cfg.lane_change_max_hold_sec <= 0.0:
            if not st.lane_change_needed:
                st._lane_change_true_start_ns = 0
            return

        if st._lane_change_true_start_ns <= 0:
            return

        hold_ns = int(cfg.lane_change_max_hold_sec * 1e9)
        if (now_ns - st._lane_change_true_start_ns) > hold_ns:
            st.lane_change_count = 0
            st.lane_change_needed = False
            st._lane_change_true_start_ns = 0
            return

        if not st.lane_change_needed:
            st.lane_change_needed = True
            st.lane_change_detected = True

    def apply_crosswalk_progress(self, now_ns: int) -> None:
        st = self.state
        if not st.crosswalk_sign_slowdown_active:
            self._sync_crosswalk_active()
            return

        timed_out = (
            st._crosswalk_active_until_ns > 0
            and now_ns >= st._crosswalk_active_until_ns
        )
        progressed = (
            st._has_car_s
            and st._crosswalk_release_s >= 0.0
            and st.car_s >= st._crosswalk_release_s
        )

        if not timed_out and not progressed:
            return

        st.crosswalk_sign_slowdown_active = False
        st.crosswalk_required = False
        st._crosswalk_release_s = -1.0
        st._crosswalk_active_until_ns = 0
        self._sync_crosswalk_active()

    def _set_mission_event(self, code: int, now_ns: int, cfg) -> None:
        hold_ns = int(max(0.0, cfg.mission_event_hold_sec) * 1e9)
        st = self.state
        st._mission_event_code = int(code)
        st._mission_event_until_ns = now_ns + hold_ns

    def _locked_obstacle_stop_active(self, cfg) -> bool:
        st = self.state
        if not bool(
            getattr(cfg, "blocking_vehicle_stop_outside_zone_enabled", False)
        ):
            return False
        # Outside the lane-change zone we stop and hold the lane. Once the
        # path state confirms we are inside the maneuver zone, release STOP so
        # the lane-change command can propagate to planning/control.
        if self._lane_change_trigger_ready():
            return False
        # Use both locked obstacle state and current per-frame blocking count.
        # This prevents a momentary stale-clear (which sets locked_obstacle_active
        # to False) from releasing the STOP command while the blocking car is
        # still actively being detected in the current frame stream.
        confirm_frames = max(1, int(getattr(cfg, "car_blocking_confirm_frames", 3)))
        blocking_confirmed = st.front_blocking_count >= confirm_frames
        # blocking 윈도우(car_blocking_s_max_m, 1.2m) 안이라고 즉시 STOP하지 않는다.
        # car_stop_s_max_m(0.6m) 안쪽에 들어와 stop_candidate=True일 때만 STOP.
        # 그 사이 거리는 cruise를 유지해 너무 멀리서 정지하는 문제를 막는다.
        if not (bool(st.locked_obstacle_active) or blocking_confirmed):
            return False
        return bool(st.locked_stop_candidate)

    def _car_follow_active(self, cfg) -> bool:
        if not bool(getattr(cfg, "car_follow_enabled", True)):
            return False
        if self._lane_change_trigger_ready():
            return False
        st = self.state
        confirm_frames = max(1, int(getattr(cfg, "car_blocking_confirm_frames", 3)))
        blocking_confirmed = st.front_blocking_count >= confirm_frames
        if not (bool(st.locked_obstacle_active) or blocking_confirmed):
            return False
        if bool(st.locked_stop_candidate):
            return False
        return True

    def current_stop_active(self, now_ns: int, cfg) -> bool:
        st = self.state
        return (
            st.path_obstacle_active
            or st.traffic_light_stop_active
            or now_ns < st._stop_active_until_ns
            or self._locked_obstacle_stop_active(cfg)
        )

    def build_longitudinal_decision(self, now_ns: int, cfg) -> LongitudinalDecision:
        st = self.state
        if st.path_obstacle_active:
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_STOP,
                reason=LONGITUDINAL_REASON_PEDESTRIAN,
                highway_mode=st.highway_mode,
                target_speed=0.0,
            )

        if st.traffic_light_stop_active:
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_STOP,
                reason=LONGITUDINAL_REASON_TRAFFIC_LIGHT,
                highway_mode=st.highway_mode,
                target_speed=0.0,
            )

        if now_ns < st._stop_active_until_ns:
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_STOP,
                reason=st._stop_hold_reason,
                highway_mode=st.highway_mode,
                target_speed=0.0,
            )

        if self._locked_obstacle_stop_active(cfg):
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_STOP,
                reason=LONGITUDINAL_REASON_CAR_STOP,
                highway_mode=st.highway_mode,
                target_speed=0.0,
            )

        if st.return_path_stop_active:
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_STOP,
                reason=LONGITUDINAL_REASON_CAR_STOP,
                highway_mode=st.highway_mode,
                target_speed=0.0,
            )

        if st.stop_sign_slowdown_active:
            # v3: 거리 비례 ramp 폐기. slowdown 구간 진입 즉시 flat target_speed.
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_CHANGE,
                reason=LONGITUDINAL_REASON_STOP_SIGN,
                highway_mode=st.highway_mode,
                target_speed=float(cfg.stop_sign_slowdown_target_speed),
            )

        if st.traffic_light_slowdown_active:
            # v3: RED (0.65 < ds ≤ 1.0) 또는 YELLOW (0 < ds ≤ 1.0) → flat slowdown.
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_CHANGE,
                reason=LONGITUDINAL_REASON_TRAFFIC_LIGHT,
                highway_mode=st.highway_mode,
                target_speed=float(cfg.traffic_light_slowdown_target_speed),
            )

        if st.crosswalk_zone_slowdown_active:
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_CHANGE,
                reason=LONGITUDINAL_REASON_CROSSWALK,
                highway_mode=st.highway_mode,
                target_speed=float(cfg.crosswalk_target_speed),
            )

        if self._car_follow_active(cfg):
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_CHANGE,
                reason=LONGITUDINAL_REASON_CAR_FOLLOW,
                highway_mode=st.highway_mode,
                target_speed=float(cfg.follow_target_speed),
            )

        if st.lane_change_needed:
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_CHANGE,
                reason=LONGITUDINAL_REASON_NONE,
                highway_mode=st.highway_mode,
                target_speed=float(cfg.cruise_target_speed),
            )

        if st.highway_mode:
            return LongitudinalDecision(
                command=LONGITUDINAL_COMMAND_CHANGE,
                reason=LONGITUDINAL_REASON_HIGHWAY_PROFILE,
                highway_mode=st.highway_mode,
                target_speed=float(cfg.highway_target_speed),
            )

        return LongitudinalDecision(
            command=LONGITUDINAL_COMMAND_CRUISE,
            reason=LONGITUDINAL_REASON_NONE,
            highway_mode=st.highway_mode,
            target_speed=float(cfg.cruise_target_speed),
        )

    def build_lateral_decision(self, cfg) -> LateralDecision:
        st = self.state
        # lane_change_needed를 먼저 체크한다.
        # hold 중 zone이 일시적으로 끊기면 _locked_obstacle_stop_active()가 True를 반환해
        # lane_change_needed=True임에도 KEEP_LANE으로 덮어쓰는 oscillation을 방지한다.
        # lane_change_needed는 blocking_confirmed AND zone_trigger_ready를 최초 만족한
        # 뒤에만 True가 되므로 zone 밖에서 이 분기가 잘못 실행될 위험은 없다.
        if st.lane_change_needed:
            return LateralDecision(
                command=LATERAL_COMMAND_LANE_CHANGE,
                reason=LATERAL_REASON_OBSTACLE,
            )
        if self._locked_obstacle_stop_active(cfg):
            return LateralDecision(
                command=LATERAL_COMMAND_KEEP_LANE,
                reason=LATERAL_REASON_NONE,
            )
        return LateralDecision(
            command=LATERAL_COMMAND_KEEP_LANE,
            reason=LATERAL_REASON_NONE,
        )

    def select_mission_code(self, now_ns: int, cfg) -> int:
        long_decision = self.build_longitudinal_decision(now_ns, cfg)
        lat_decision = self.build_lateral_decision(cfg)

        if long_decision.command == LONGITUDINAL_COMMAND_STOP:
            return 1
        if lat_decision.command == LATERAL_COMMAND_LANE_CHANGE:
            return 2
        if now_ns < self.state._mission_event_until_ns and self.state._mission_event_code:
            return int(self.state._mission_event_code)
        if long_decision.command == LONGITUDINAL_COMMAND_CHANGE:
            return 5
        return 0

    def crosswalk_release_s(self) -> float:
        return float(self.state._crosswalk_release_s)
