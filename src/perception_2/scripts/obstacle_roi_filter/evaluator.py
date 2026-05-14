#!/usr/bin/env python3
# coding: utf-8
"""Detection evaluation logic for obstacle_roi_filter."""

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Set, Tuple

from .detection_utils import extract_class_id_and_score
from .projection import project_detection_to_path, project_vehicle_to_path
from .roi_checks import (
    in_base_link_roi,
    in_crosswalk_sign_rect,
    in_lights_rect,
    in_park_sign_rect,
    in_sign_rect,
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
    traffic_light_hit: bool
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
) -> Optional[EvaluationResult]:
    use_path_roi = bool(cfg.use_path_roi)
    s_car: Optional[float] = None
    car_seg = last_car_seg
    if use_path_roi:
        if not path_cache:
            return None
        if projection_bounds is not None:
            min_seg, max_seg = projection_bounds
            car_proj = project_vehicle_to_path(
                path_cache, pf_pose, cfg, last_car_seg,
                min_seg_idx=min_seg, max_seg_idx=max_seg,
            )
        else:
            car_proj = project_vehicle_to_path(path_cache, pf_pose, cfg, last_car_seg)
        if car_proj is None:
            return None
        s_car, car_seg = car_proj

    half_w_base = max(0.0, 0.5 * cfg.lane_width_m + cfg.roi_margin_m)
    half_w_path_stop = max(0.0, 0.5 * cfg.lane_width_m + cfg.path_stop_roi_margin_m)
    if use_path_roi:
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
    traffic_light_hit = False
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

    for det in detections:
        parsed = extract_class_id_and_score(det)
        if parsed is None:
            continue
        class_id, score = parsed

        x = float(det.bbox.center.position.x)
        y = float(det.bbox.center.position.y)
        z = float(det.bbox.center.position.z)

        sign_rect_hit = in_sign_rect(x, y, cfg)
        crosswalk_sign_rect_hit = in_crosswalk_sign_rect(x, y, cfg)
        lights_rect_hit = in_lights_rect(x, y, cfg)
        park_sign_rect_hit = in_park_sign_rect(x, y, cfg)
        in_cur = False
        in_left = False
        in_right = False
        in_bl_roi = False
        event_hit = False

        s_p = None
        d_p = None
        needs_lane_roi = class_id in lane_change_ids or class_id in path_stop_ids
        needs_crosswalk_projection = (
            use_path_roi and class_id in crosswalk_ids and crosswalk_sign_rect_hit
        )
        if use_path_roi and (needs_lane_roi or needs_crosswalk_projection):
            proj = project_detection_to_path(path_cache, pf_pose, cfg, car_seg, x, y)
            if proj is None and needs_lane_roi:
                continue
            if proj is not None:
                s_p, d_p, _ = proj

        if needs_lane_roi:
            if use_path_roi:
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
            else:
                in_bl_roi = in_base_link_roi(x, y, cfg)
                if class_id in lane_change_ids:
                    in_cur = in_bl_roi
                    if in_cur:
                        lane_change_hit = True
                        event_hit = True
                if class_id in path_stop_ids:
                    in_cur = in_bl_roi
                    if in_cur:
                        path_obstacle_hit = True
                        event_hit = True

        if class_id in stop_ids and sign_rect_hit:
            stop_sign_hit = True
            event_hit = True

        if class_id in lights_ids and lights_rect_hit:
            traffic_light_hit = True
            event_hit = True

        if class_id in crosswalk_ids and crosswalk_sign_rect_hit:
            crosswalk_hit = True
            event_hit = True
            crosswalk_points.append((x, y))
            if use_path_roi:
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

        if class_id in park_ids and park_sign_rect_hit:
            park_hit = True
            event_hit = True
            park_points.append((x, y))

        if class_id in highway_enter_ids and sign_rect_hit:
            highway_enter_hit = True
            event_hit = True

        if class_id in highway_exit_ids and sign_rect_hit:
            highway_exit_hit = True
            event_hit = True

        # Publish event for classes outside the configured behavior sets
        # when they are in the generic sign ROI.
        if (not event_hit) and (class_id not in configured_event_ids) and sign_rect_hit:
            event_hit = True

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
                    "in_cur": in_cur,
                    "in_left": in_left,
                    "in_right": in_right,
                    "in_bl_roi": in_bl_roi,
                    "in_rect": sign_rect_hit,
                    "in_lights_rect": lights_rect_hit,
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

    return EvaluationResult(
        car_s=float(s_car) if s_car is not None else None,
        lane_change_hit=lane_change_hit,
        stop_sign_hit=stop_sign_hit,
        traffic_light_hit=traffic_light_hit,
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
