#!/usr/bin/env python3
# coding: utf-8
"""Projection helpers for obstacle_roi_filter."""

import math
from typing import Iterable, Optional, Tuple

from .detection_utils import extract_class_id_and_score
from .roi_checks import in_crosswalk_sign_rect
from .path_utils import project_point_to_sd, quat_to_yaw, transform_to_path_frame


# detection projection 전용 heading tol. ego projection 은 cfg 기반 override 사용.
_HEADING_TOL_RAD = math.radians(60.0)


def project_vehicle_to_path(
    path_cache,
    pf_pose,
    cfg,
    last_car_seg: Optional[int],
    *,
    min_seg_idx: Optional[int] = None,
    max_seg_idx: Optional[int] = None,
    ego_x_bl: Optional[float] = None,
    ego_y_bl: Optional[float] = None,
    heading_tol_rad: Optional[float] = None,
) -> Optional[tuple[float, int]]:
    if not path_cache:
        return None

    pts = path_cache["points"]
    s_list = path_cache["s"]
    seg_cache = path_cache.get("segments")
    frame_id = path_cache["frame_id"]

    ego_x = float(ego_x_bl if ego_x_bl is not None else cfg.projection_ego_x_bl)
    ego_y = float(ego_y_bl if ego_y_bl is not None else cfg.projection_ego_y_bl)
    heading_tol = heading_tol_rad
    if heading_tol is None:
        heading_tol = math.radians(float(cfg.projection_heading_tol_deg))

    car_xy = transform_to_path_frame(ego_x, ego_y, frame_id, pf_pose)
    if car_xy is None:
        return None

    # seed 가 있을 때만 strict advance/backtrack limit 적용. seed=None 으로 호출되면
    # min/max_seg_idx 가 search 범위 역할을 한다.
    strict = bool(getattr(cfg, "projection_strict_path_order", False))
    max_adv = (
        int(getattr(cfg, "projection_max_index_advance_per_cycle", 0))
        if strict and last_car_seg is not None
        else None
    )
    max_back = (
        int(getattr(cfg, "projection_max_index_backtrack_per_cycle", 0))
        if strict and last_car_seg is not None
        else None
    )

    car_proj = project_point_to_sd(
        pts,
        s_list,
        car_xy[0],
        car_xy[1],
        cfg.search_window,
        last_car_seg,
        seg_cache,
        min_seg_idx,
        max_seg_idx,
        ref_yaw=quat_to_yaw(pf_pose.orientation),
        heading_tol_rad=heading_tol,
        max_advance=max_adv,
        max_backtrack=max_back,
    )
    if car_proj is None:
        return None

    s_car, _, car_seg = car_proj
    return s_car, car_seg


def project_detection_to_path(
    path_cache,
    pf_pose,
    cfg,
    seed_seg: Optional[int],
    x: float,
    y: float,
) -> Optional[tuple[float, float, int]]:
    if not path_cache:
        return None

    pts = path_cache["points"]
    s_list = path_cache["s"]
    seg_cache = path_cache.get("segments")
    frame_id = path_cache["frame_id"]

    pxy = transform_to_path_frame(x, y, frame_id, pf_pose)
    if pxy is None:
        return None

    return project_point_to_sd(
        pts,
        s_list,
        pxy[0],
        pxy[1],
        cfg.search_window,
        seed_seg,
        seg_cache,
        ref_yaw=quat_to_yaw(pf_pose.orientation),
        heading_tol_rad=_HEADING_TOL_RAD,
    )


def estimate_crosswalk_release_s(
    detections,
    path_cache,
    pf_pose,
    cfg,
    car_s: float,
    car_seg: Optional[int],
) -> Optional[float]:
    crosswalk_ids = set(cfg.crosswalk_class_ids)
    crosswalk_points = []
    for det in detections:
        parsed = extract_class_id_and_score(det)
        if parsed is None:
            continue
        class_id, _ = parsed
        if class_id not in crosswalk_ids:
            continue

        x = float(det.bbox.center.position.x)
        y = float(det.bbox.center.position.y)
        if not in_crosswalk_sign_rect(x, y, cfg):
            continue
        crosswalk_points.append((x, y))

    return estimate_crosswalk_release_s_from_points(
        crosswalk_points,
        path_cache,
        pf_pose,
        cfg,
        car_s,
        car_seg,
    )


def estimate_crosswalk_release_s_from_points(
    crosswalk_points: Iterable[Tuple[float, float]],
    path_cache,
    pf_pose,
    cfg,
    car_s: float,
    car_seg: Optional[int],
) -> Optional[float]:
    best_release_s = None
    for point in crosswalk_points:
        try:
            x = float(point[0])
            y = float(point[1])
        except (TypeError, ValueError, IndexError):
            continue

        proj = project_detection_to_path(path_cache, pf_pose, cfg, car_seg, x, y)
        if proj is not None:
            candidate = proj[0] + cfg.crosswalk_release_margin_m
        else:
            candidate = car_s + cfg.crosswalk_fallback_distance_m

        if best_release_s is None or candidate > best_release_s:
            best_release_s = candidate

    return best_release_s
