#!/usr/bin/env python3
# coding: utf-8
"""ROI checks used by obstacle_roi_filter evaluator."""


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


def in_base_link_roi(x: float, y: float, cfg) -> bool:
    return (cfg.bl_x_min <= x <= cfg.bl_x_max) and (abs(y) <= cfg.bl_y_half)
