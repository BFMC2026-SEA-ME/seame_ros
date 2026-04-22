#!/usr/bin/env python3
# coding: utf-8
"""Vehicle footprint helpers for obstacle_roi_filter."""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class VehicleObstacle:
    track_id: int
    class_id: int
    class_name: str
    confidence: float
    x_local: float
    y_local: float
    z_local: float
    depth: float
    s_obs: float
    d_obs: float
    width_est: float
    length_est: float
    blocking_candidate: bool
    stop_candidate: bool
    ignore_for_lateral: bool
    in_current_lane_band: bool
    in_left_lane_band: bool
    in_right_lane_band: bool
    confirmed: bool
    seen_count: int
    yaw: float
    range_m: float
    s_anchor: float
    d_anchor: float
    s_rear: float
    s_front: float
    d_right: float
    d_left: float


def intervals_overlap(
    first_min: float,
    first_max: float,
    second_min: float,
    second_max: float,
) -> bool:
    return max(float(first_min), float(second_min)) <= min(
        float(first_max), float(second_max)
    )


def interval_overlap_length(
    first_min: float,
    first_max: float,
    second_min: float,
    second_max: float,
) -> float:
    return max(
        0.0,
        min(float(first_max), float(second_max))
        - max(float(first_min), float(second_min)),
    )


def overlaps_lane_band(
    d_center: float,
    width_est: float,
    lane_center: float,
    lane_half_width: float,
    margin: float = 0.0,
    min_overlap: float = 0.0,
) -> bool:
    half_width = 0.5 * max(0.0, float(width_est))
    band_half = max(0.0, float(lane_half_width)) + max(0.0, float(margin))
    vehicle_min = float(d_center) - half_width
    vehicle_max = float(d_center) + half_width
    band_min = float(lane_center) - band_half
    band_max = float(lane_center) + band_half
    overlap_len = interval_overlap_length(vehicle_min, vehicle_max, band_min, band_max)
    return overlap_len >= max(0.0, float(min_overlap))


def point_in_lane_band(
    d_value: float,
    lane_center: float,
    lane_half_width: float,
    margin: float = 0.0,
) -> bool:
    band_half = max(0.0, float(lane_half_width)) + max(0.0, float(margin))
    return abs(float(d_value) - float(lane_center)) <= band_half


def tangent_yaw_from_segment(path_cache, seg_idx: int) -> Optional[float]:
    segments = path_cache.get("segments")
    if not segments:
        return None

    vx_list = segments.get("vx")
    vy_list = segments.get("vy")
    if not isinstance(vx_list, list) or not isinstance(vy_list, list):
        return None
    if seg_idx < 0 or seg_idx >= len(vx_list):
        return None

    vx = float(vx_list[seg_idx])
    vy = float(vy_list[seg_idx])
    if vx * vx + vy * vy < 1e-9:
        return None
    return math.atan2(vy, vx)
