#!/usr/bin/env python3
# coding: utf-8
"""ROI checks used by obstacle_roi_filter evaluator."""

from typing import Optional, Tuple


def in_sign_rect(x: float, y: float, cfg) -> bool:
    return (0.0 <= x <= cfg.sign_roi_x_m) and (abs(y) <= 0.5 * cfg.sign_roi_y_m)


def in_park_sign_rect(x: float, y: float, cfg) -> bool:
    return (0.0 <= x <= cfg.park_sign_roi_x_m) and (
        abs(y) <= 0.5 * cfg.park_sign_roi_y_m
    )


def in_crosswalk_sign_rect(x: float, y: float, cfg) -> bool:
    return (0.0 <= x <= cfg.crosswalk_sign_roi_x_m) and (
        abs(y) <= 0.5 * cfg.crosswalk_sign_roi_y_m
    )


def in_lights_rect(x: float, y: float, cfg) -> bool:
    return (0.0 <= x <= cfg.lights_roi_x_m) and (abs(y) <= 0.5 * cfg.sign_roi_y_m)


def in_sign_rect_xmax(x: float, y: float, x_max: float, y_half_max: float) -> bool:
    """XY mode rect check with explicit x/y bounds (class별 ROI 분리용)."""
    return (0.0 <= x <= x_max) and (abs(y) <= y_half_max)


def in_sign_path_range(
    s_p: Optional[float],
    d_p: Optional[float],
    s_car: Optional[float],
    s_min: float,
    s_max: float,
    d_half: float,
) -> Tuple[bool, Optional[float]]:
    """Path-based sign gate. Returns (hit, ds) where ds = s_p - s_car."""
    if s_p is None or d_p is None or s_car is None:
        return False, None
    ds = s_p - s_car
    hit = (s_min <= ds <= s_max) and (abs(d_p) <= d_half)
    return hit, ds
