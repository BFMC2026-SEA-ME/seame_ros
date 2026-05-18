#!/usr/bin/env python3
# coding: utf-8
"""Detection evaluation logic for obstacle_roi_filter."""

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Set, Tuple

from .detection_utils import extract_class_id_and_score
from .projection import project_detection_to_path, project_vehicle_to_path
from .roi_checks import (
    in_crosswalk_sign_rect,
    in_lights_rect,
    in_park_sign_rect,
    in_sign_path_range,
    in_sign_rect_xmax,
)


@dataclass(frozen=True)
class DetectionEventCandidate:
    class_id: int
    x: float
    y: float


@dataclass(frozen=True)
class EvaluationResult:
    car_s: Optional[float]
    lane_change_hit: bool
    stop_sign_hit: bool
    stop_sign_min_x: Optional[float]
    # Path-mode stop sign 의 ego 기준 ds (= s_p - s_car). path_sign_mode 비활성 시 None.
    stop_sign_min_ds: Optional[float]
    traffic_light_hit: bool
    # path s 기준 가장 가까운 신호등 detection 의 class_id (RED=11/YELLOW=12/GREEN=13).
    # 신호등 detection 이 없으면 None. state_tracker 가 이 값으로 stop 판정.
    nearest_light_class_id: Optional[int]
    # 가장 가까운 신호등의 ds (path mode, s_p - s_car) 와 x (XY fallback).
    # state_tracker 가 stop/slowdown 거리 분기에 사용.
    nearest_light_min_ds: Optional[float]
    nearest_light_min_x: Optional[float]
    crosswalk_hit: bool
    crosswalk_release_s: Optional[float]
    park_hit: bool
    highway_enter_hit: bool
    highway_exit_hit: bool
    path_obstacle_hit: bool
    crosswalk_points: List[Tuple[float, float]]
    park_points: List[Tuple[float, float]]
    event_candidates: List[DetectionEventCandidate]
    debug_out: List[Dict[str, Any]]
    last_car_seg: Optional[int]


def _lane_roi_hit(
    class_id: int,
    s_p: Optional[float],
    d_p: Optional[float],
    cfg,
    *,
    s_start_base: float,
    s_end_base: float,
    s_end_path_stop: float,
    half_w_base: float,
    half_w_path_stop: float,
    lane_change_ids: Set[int],
    path_stop_ids: Set[int],
):
    in_cur = False
    in_left = False
    in_right = False
    lane_change_hit = False
    path_stop_hit = False

    if s_p is None or d_p is None:
        return in_cur, in_left, in_right, lane_change_hit, path_stop_hit

    s_start = s_start_base
    s_end = s_end_base
    half_w = half_w_base
    if class_id in path_stop_ids:
        s_end = s_end_path_stop
        half_w = half_w_path_stop

    in_s = s_start <= s_p <= s_end
    in_cur = in_s and abs(d_p - 0.0) <= half_w
    in_left = in_s and abs(d_p - cfg.lane_width_m) <= half_w
    in_right = in_s and abs(d_p + cfg.lane_width_m) <= half_w

    lane_change_hit = class_id in lane_change_ids and in_cur
    path_stop_hit = class_id in path_stop_ids and in_cur
    return in_cur, in_left, in_right, lane_change_hit, path_stop_hit


def evaluate_detections(
    detections,
    path_cache,
    pf_pose,
    cfg,
    last_car_seg: Optional[int],
    class_names: List[str],
    *,
    collect_debug: bool = False,
    projection_bounds: Optional[Tuple[int, int]] = None,
) -> EvaluationResult:
    # path projection 자체는 use_path_roi 또는 use_path_sign_roi 중 하나만 켜져도
    # 필요하다. lane_path_mode 는 lane_change/path_stop 의 path 게이팅, path_sign_mode
    # 는 표지판 path 게이팅. ego projection 실패 시 둘 다 false 로 fallback.
    want_path = bool(cfg.use_path_roi) or bool(cfg.use_path_sign_roi)
    path_projection_available = (
        want_path and bool(path_cache) and pf_pose is not None
    )
    s_car: Optional[float] = None
    car_seg = last_car_seg
    if path_projection_available:
        if projection_bounds is not None:
            min_seg, max_seg = projection_bounds
            car_proj = project_vehicle_to_path(
                path_cache, pf_pose, cfg, last_car_seg,
                min_seg_idx=min_seg, max_seg_idx=max_seg,
            )
        else:
            car_proj = project_vehicle_to_path(path_cache, pf_pose, cfg, last_car_seg)
        if car_proj is None:
            # ego projection 실패 → path-independent 모드로 fallback. sign 은 계속 처리.
            path_projection_available = False
        else:
            s_car, car_seg = car_proj

    lane_path_mode = bool(cfg.use_path_roi) and path_projection_available
    path_sign_mode = bool(cfg.use_path_sign_roi) and path_projection_available

    half_w_base = max(0.0, 0.5 * cfg.lane_width_m + cfg.roi_margin_m)
    half_w_path_stop = max(0.0, 0.5 * cfg.lane_width_m + cfg.path_stop_roi_margin_m)
    if lane_path_mode:
        s_start_base = float(s_car) + cfg.s_min
        s_end_base = float(s_car) + cfg.s_max
        s_end_path_stop = float(s_car) + cfg.path_stop_s_max
    else:
        s_start_base = cfg.s_min
        s_end_base = cfg.s_max
        s_end_path_stop = cfg.path_stop_s_max

    lane_change_ids = set(cfg.lane_change_class_ids)
    path_stop_ids = set(cfg.path_stop_class_ids)
    stop_ids = set(cfg.stop_class_ids)
    lights_ids = set(cfg.lights_class_ids)
    crosswalk_ids = set(cfg.crosswalk_class_ids)
    park_ids = set(cfg.park_class_ids)
    highway_enter_ids = set(cfg.highway_enter_class_ids)
    highway_exit_ids = set(cfg.highway_exit_class_ids)
    configured_event_ids = (
        lane_change_ids
        | path_stop_ids
        | stop_ids
        | lights_ids
        | crosswalk_ids
        | park_ids
        | highway_enter_ids
        | highway_exit_ids
    )

    lane_change_hit = False
    stop_sign_hit = False
    stop_sign_min_x: Optional[float] = None
    stop_sign_min_ds: Optional[float] = None
    # 가장 가까운 신호등 detection 추적. path mode 면 path s 기준, XY mode 면 base_link x 기준.
    nearest_light_class_id: Optional[int] = None
    nearest_light_min_ds: Optional[float] = None
    nearest_light_min_x: Optional[float] = None
    crosswalk_hit = False
    park_hit = False
    highway_enter_hit = False
    highway_exit_hit = False
    path_obstacle_hit = False
    crosswalk_release_s = None
    crosswalk_points: List[Tuple[float, float]] = []
    park_points: List[Tuple[float, float]] = []
    event_candidates: List[DetectionEventCandidate] = []
    debug_out: List[Dict[str, Any]] = []

    sign_y_half = 0.5 * cfg.sign_roi_y_m
    # 거리 클래스별 path-sign s_max 매핑. projection prefilter 의 broad-phase 한계로도 사용.
    sign_event_s_max = max(0.0, float(getattr(cfg, "sign_event_s_max_m", 0.0)))
    max_sign_s = max(
        cfg.stop_sign_detection_s_max_m,
        cfg.traffic_light_detection_s_max_m,
        cfg.parking_sign_detection_s_max_m,
        cfg.crosswalk_sign_detection_s_max_m,
        cfg.highway_enter_sign_detection_s_max_m,
        cfg.highway_exit_sign_detection_s_max_m,
        cfg.generic_sign_detection_s_max_m,
        sign_event_s_max,
    )
    sign_d_half = cfg.sign_detection_d_half_m
    # detection (x,y) 가 base_link 기준으로 너무 멀면 projection 비용 절감 (broad-phase).
    # max_sign_s + d_half 보다 멀리 있는 detection 은 어떤 class 도 path-gate 통과 불가.
    sign_prefilter_radius = max_sign_s + sign_d_half + 0.5

    for det in detections:
        parsed = extract_class_id_and_score(det)
        if parsed is None:
            continue
        class_id, score = parsed

        x = float(det.bbox.center.position.x)
        y = float(det.bbox.center.position.y)
        z = float(det.bbox.center.position.z)

        # XY rect hit 을 class별로 분리. stop / highway_enter / highway_exit /
        # generic event 가 단일 sign_roi_x_m 을 공유하던 구조 해체.
        stop_sign_rect_hit = in_sign_rect_xmax(x, y, cfg.stop_sign_roi_x_m, sign_y_half)
        highway_enter_rect_hit = in_sign_rect_xmax(
            x, y, cfg.highway_enter_roi_x_m, sign_y_half
        )
        highway_exit_rect_hit = in_sign_rect_xmax(
            x, y, cfg.highway_exit_roi_x_m, sign_y_half
        )
        generic_sign_rect_hit = in_sign_rect_xmax(
            x, y, cfg.generic_sign_roi_x_m, sign_y_half
        )
        crosswalk_sign_rect_hit = in_crosswalk_sign_rect(x, y, cfg)
        lights_rect_hit = in_lights_rect(x, y, cfg)
        park_sign_rect_hit = in_park_sign_rect(x, y, cfg)
        in_cur = False
        in_left = False
        in_right = False
        in_bl_roi = False
        event_hit = False
        sign_class_for_path = (
            class_id in stop_ids
            or class_id in lights_ids
            or class_id in park_ids
            or class_id in crosswalk_ids
            or class_id in highway_enter_ids
            or class_id in highway_exit_ids
            or class_id not in configured_event_ids
        )

        s_p = None
        d_p = None
        ds_p: Optional[float] = None
        needs_lane_roi = class_id in lane_change_ids or class_id in path_stop_ids
        # XY fallback mode 에서만 crosswalk release_s 계산용 projection 을 별도로 수행.
        # path-sign mode 에서는 아래 sign projection 경로에서 crosswalk detection 도 처리한다.
        needs_crosswalk_release_projection = (
            path_projection_available
            and not path_sign_mode
            and class_id in crosswalk_ids
            and crosswalk_sign_rect_hit
        )
        # path-sign mode 인 sign class 는 한 번만 projection (성능 가드).
        # broad-phase prefilter 로 명백히 멀리 있는 detection 은 projection skip.
        needs_path_sign_projection = (
            path_sign_mode
            and sign_class_for_path
            and x >= -0.2
            and (x * x + y * y) <= (sign_prefilter_radius * sign_prefilter_radius)
        )

        if path_projection_available and (
            needs_lane_roi
            or needs_crosswalk_release_projection
            or needs_path_sign_projection
        ):
            proj = project_detection_to_path(path_cache, pf_pose, cfg, car_seg, x, y)
            if proj is None and needs_lane_roi:
                continue
            if proj is not None:
                s_p, d_p, _ = proj
                if s_car is not None:
                    ds_p = s_p - s_car

        def _event_range_hit(detection_s_max: float) -> bool:
            if sign_event_s_max <= float(detection_s_max):
                return False
            hit, _ = in_sign_path_range(
                s_p, d_p, s_car, cfg.s_min, sign_event_s_max, sign_d_half
            )
            return hit

        if needs_lane_roi:
            if lane_path_mode:
                (
                    in_cur,
                    in_left,
                    in_right,
                    lane_hit_now,
                    path_stop_hit_now,
                ) = _lane_roi_hit(
                    class_id,
                    s_p,
                    d_p,
                    cfg,
                    s_start_base=s_start_base,
                    s_end_base=s_end_base,
                    s_end_path_stop=s_end_path_stop,
                    half_w_base=half_w_base,
                    half_w_path_stop=half_w_path_stop,
                    lane_change_ids=lane_change_ids,
                    path_stop_ids=path_stop_ids,
                )
                if lane_hit_now:
                    lane_change_hit = True
                    event_hit = True
                if path_stop_hit_now:
                    path_obstacle_hit = True
                    event_hit = True

        if path_sign_mode and sign_class_for_path:
            # Path 게이팅: detection (s_p, d_p) 가 class별 detection_s_max + d_half 안인지.
            if class_id in stop_ids:
                hit, ds = in_sign_path_range(
                    s_p, d_p, s_car, cfg.s_min,
                    cfg.stop_sign_detection_s_max_m, sign_d_half,
                )
                if hit:
                    stop_sign_hit = True
                    event_hit = True
                    if stop_sign_min_ds is None or (ds is not None and ds < stop_sign_min_ds):
                        stop_sign_min_ds = ds
                elif _event_range_hit(cfg.stop_sign_detection_s_max_m):
                    event_hit = True
            if class_id in lights_ids:
                hit, ds_light = in_sign_path_range(
                    s_p, d_p, s_car, cfg.s_min,
                    cfg.traffic_light_detection_s_max_m, sign_d_half,
                )
                if hit:
                    event_hit = True
                    # path s 기준 더 가까운 신호등이면 이 detection 의 class_id 채택.
                    if ds_light is not None and (
                        nearest_light_min_ds is None or ds_light < nearest_light_min_ds
                    ):
                        nearest_light_min_ds = ds_light
                        nearest_light_class_id = int(class_id)
                elif _event_range_hit(cfg.traffic_light_detection_s_max_m):
                    event_hit = True
            if class_id in crosswalk_ids:
                hit, _ = in_sign_path_range(
                    s_p, d_p, s_car, cfg.s_min,
                    cfg.crosswalk_sign_detection_s_max_m, sign_d_half,
                )
                if hit:
                    crosswalk_hit = True
                    event_hit = True
                    crosswalk_points.append((x, y))
                    if s_p is not None:
                        candidate = s_p + cfg.crosswalk_release_margin_m
                        if (
                            crosswalk_release_s is None
                            or candidate > crosswalk_release_s
                        ):
                            crosswalk_release_s = candidate
                elif _event_range_hit(cfg.crosswalk_sign_detection_s_max_m):
                    event_hit = True
            if class_id in park_ids:
                hit, _ = in_sign_path_range(
                    s_p, d_p, s_car, cfg.s_min,
                    cfg.parking_sign_detection_s_max_m, sign_d_half,
                )
                if hit:
                    park_hit = True
                    event_hit = True
                    park_points.append((x, y))
                elif _event_range_hit(cfg.parking_sign_detection_s_max_m):
                    event_hit = True
            if class_id in highway_enter_ids:
                hit, _ = in_sign_path_range(
                    s_p, d_p, s_car, cfg.s_min,
                    cfg.highway_enter_sign_detection_s_max_m, sign_d_half,
                )
                if hit:
                    highway_enter_hit = True
                    event_hit = True
                elif _event_range_hit(cfg.highway_enter_sign_detection_s_max_m):
                    event_hit = True
            if class_id in highway_exit_ids:
                hit, _ = in_sign_path_range(
                    s_p, d_p, s_car, cfg.s_min,
                    cfg.highway_exit_sign_detection_s_max_m, sign_d_half,
                )
                if hit:
                    highway_exit_hit = True
                    event_hit = True
                elif _event_range_hit(cfg.highway_exit_sign_detection_s_max_m):
                    event_hit = True
            if (not event_hit) and class_id not in configured_event_ids:
                hit, _ = in_sign_path_range(
                    s_p, d_p, s_car, cfg.s_min,
                    max(cfg.generic_sign_detection_s_max_m, sign_event_s_max),
                    sign_d_half,
                )
                if hit:
                    event_hit = True
        else:
            # XY mode (기존 경로). class별 rect_hit 변수를 사용.
            if class_id in stop_ids and stop_sign_rect_hit:
                stop_sign_hit = True
                event_hit = True
                if stop_sign_min_x is None or x < stop_sign_min_x:
                    stop_sign_min_x = x

            if class_id in lights_ids and lights_rect_hit:
                event_hit = True
                # XY 기준 더 가까운 신호등이면 이 detection 의 class_id 채택.
                if nearest_light_min_x is None or x < nearest_light_min_x:
                    nearest_light_min_x = x
                    nearest_light_class_id = int(class_id)

            if class_id in park_ids and park_sign_rect_hit:
                park_hit = True
                event_hit = True
                park_points.append((x, y))

            if class_id in highway_enter_ids and highway_enter_rect_hit:
                highway_enter_hit = True
                event_hit = True

            if class_id in highway_exit_ids and highway_exit_rect_hit:
                highway_exit_hit = True
                event_hit = True

            # Generic event publish (configured behavior set 밖의 sign).
            if (
                (not event_hit)
                and (class_id not in configured_event_ids)
                and generic_sign_rect_hit
            ):
                event_hit = True

        # Path-sign mode 에서는 crosswalk 도 s/d gate 로 위에서 처리한다.
        # path-sign 비활성 또는 projection fallback 시에는 기존 XY rect 동작을 유지한다.
        if (not path_sign_mode) and class_id in crosswalk_ids and crosswalk_sign_rect_hit:
            crosswalk_hit = True
            event_hit = True
            crosswalk_points.append((x, y))
            if path_projection_available:
                if s_p is not None:
                    candidate = s_p + cfg.crosswalk_release_margin_m
                elif s_car is not None:
                    candidate = s_car + cfg.crosswalk_fallback_distance_m
                else:
                    candidate = None
                if candidate is not None and (
                    crosswalk_release_s is None or candidate > crosswalk_release_s
                ):
                    crosswalk_release_s = candidate

        if event_hit:
            event_candidates.append(
                DetectionEventCandidate(
                    class_id=class_id,
                    x=x,
                    y=y,
                )
            )

        if collect_debug:
            name = (
                class_names[class_id]
                if isinstance(class_id, int) and 0 <= class_id < len(class_names)
                else str(class_id)
            )
            debug_out.append(
                {
                    "class_id": class_id,
                    "name": name,
                    "x": x,
                    "y": y,
                    "z": z,
                    "score": float(score) if score is not None else None,
                    "s": float(s_p) if s_p is not None else None,
                    "d": float(d_p) if d_p is not None else None,
                    "ds": float(ds_p) if ds_p is not None else None,
                    "in_cur": in_cur,
                    "in_left": in_left,
                    "in_right": in_right,
                    "in_bl_roi": in_bl_roi,
                    "in_stop_rect": stop_sign_rect_hit,
                    "in_highway_enter_rect": highway_enter_rect_hit,
                    "in_highway_exit_rect": highway_exit_rect_hit,
                    "in_generic_sign_rect": generic_sign_rect_hit,
                    "in_lights_rect": lights_rect_hit,
                    "path_sign_mode": path_sign_mode,
                    "path_stop": class_id in path_stop_ids and in_cur,
                    "crosswalk_release_s": (
                        float(crosswalk_release_s)
                        if crosswalk_release_s is not None
                        else None
                    ),
                }
            )

    if collect_debug and debug_out:
        release_value = (
            float(crosswalk_release_s) if crosswalk_release_s is not None else None
        )
        for item in debug_out:
            item["crosswalk_release_s"] = release_value

    # traffic_light_hit 은 호환을 위해 보존하되, nearest_light_class_id 로부터 도출.
    # 별도 추적 변수 불요 — nearest_light_class_id 가 set 됐다면 적어도 1개 hit.
    traffic_light_hit = nearest_light_class_id is not None

    return EvaluationResult(
        car_s=float(s_car) if s_car is not None else None,
        lane_change_hit=lane_change_hit,
        stop_sign_hit=stop_sign_hit,
        stop_sign_min_x=stop_sign_min_x,
        stop_sign_min_ds=(
            float(stop_sign_min_ds) if stop_sign_min_ds is not None else None
        ),
        traffic_light_hit=traffic_light_hit,
        nearest_light_class_id=nearest_light_class_id,
        nearest_light_min_ds=(
            float(nearest_light_min_ds)
            if nearest_light_min_ds is not None
            else None
        ),
        nearest_light_min_x=(
            float(nearest_light_min_x)
            if nearest_light_min_x is not None
            else None
        ),
        crosswalk_hit=crosswalk_hit,
        crosswalk_release_s=(
            float(crosswalk_release_s) if crosswalk_release_s is not None else None
        ),
        park_hit=park_hit,
        highway_enter_hit=highway_enter_hit,
        highway_exit_hit=highway_exit_hit,
        path_obstacle_hit=path_obstacle_hit,
        crosswalk_points=crosswalk_points,
        park_points=park_points,
        event_candidates=event_candidates,
        debug_out=debug_out,
        last_car_seg=car_seg,
    )
