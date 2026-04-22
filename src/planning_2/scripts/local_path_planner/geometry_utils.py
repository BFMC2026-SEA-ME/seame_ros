#!/usr/bin/env python3
# coding: utf-8

import math
from typing import List, Optional, Sequence, Tuple

Point2D = Tuple[float, float]


def nearest_index(
    points: Sequence[Point2D],
    x: float,
    y: float,
    last_idx: Optional[int] = None,
    window: Optional[int] = None,
):
    if not points:
        return None
    start = 0
    end = len(points) - 1
    if last_idx is not None and window is not None:
        start = max(0, last_idx - window)
        end = min(len(points) - 1, last_idx + window)
    best_idx = None
    best_d2 = None
    for i in range(start, end + 1):
        px, py = points[i]
        d2 = (x - px) ** 2 + (y - py) ** 2
        if best_d2 is None or d2 < best_d2:
            best_d2 = d2
            best_idx = i
    return best_idx


def interpolate_points(p0: Point2D, p1: Point2D, steps: int):
    if steps <= 0:
        return [p1]
    pts = []
    for i in range(steps + 1):
        t = i / steps
        pts.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])))
    return pts


def build_dense_path(coords: List[Tuple[int, float, float]], resolution: float):
    if len(coords) < 2:
        return []
    dense = []
    for i in range(len(coords) - 1):
        p0 = coords[i]
        p1 = coords[i + 1]
        dist = math.hypot(p1[1] - p0[1], p1[2] - p0[2])
        steps = max(1, int(dist / resolution))
        for j in range(steps):
            t = j / steps
            x = p0[1] + t * (p1[1] - p0[1])
            y = p0[2] + t * (p1[2] - p0[2])
            dense.append((x, y))
    dense.append((coords[-1][1], coords[-1][2]))
    return dense


def resample_polyline_linear(points: Sequence[Point2D], resolution: float):
    if not points:
        return []
    if len(points) < 2:
        return [(float(points[0][0]), float(points[0][1]))]

    ds = max(1e-4, float(resolution))
    dense: List[Point2D] = []
    for i in range(len(points) - 1):
        x0, y0 = float(points[i][0]), float(points[i][1])
        x1, y1 = float(points[i + 1][0]), float(points[i + 1][1])
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-9:
            continue
        steps = max(1, int(seg_len / ds))
        for k in range(steps + 1):
            if i > 0 and k == 0:
                continue
            t = k / steps
            dense.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))

    if not dense:
        dense = [(float(points[0][0]), float(points[0][1]))]
    last = (float(points[-1][0]), float(points[-1][1]))
    if (
        abs(dense[-1][0] - last[0]) > 1e-6
        or abs(dense[-1][1] - last[1]) > 1e-6
    ):
        dense.append(last)
    return dense


def resample_catmull_rom(points: List[Point2D], resolution: float):
    if not points or len(points) < 2:
        return []
    ds = max(1e-4, float(resolution))

    n = len(points)
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]

    tx = []
    ty = []
    for i in range(n):
        if i == 0:
            dx = xs[1] - xs[0]
            dy = ys[1] - ys[0]
        elif i == n - 1:
            dx = xs[-1] - xs[-2]
            dy = ys[-1] - ys[-2]
        else:
            dx = 0.5 * (xs[i + 1] - xs[i - 1])
            dy = 0.5 * (ys[i + 1] - ys[i - 1])
        tx.append(dx)
        ty.append(dy)

    dense = []
    for i in range(n - 1):
        x0, y0 = xs[i], ys[i]
        x1, y1 = xs[i + 1], ys[i + 1]
        mx0, my0 = tx[i], ty[i]
        mx1, my1 = tx[i + 1], ty[i + 1]

        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-6:
            continue
        steps = max(1, int(seg_len / ds))

        for k in range(steps + 1):
            t = k / steps
            t2 = t * t
            t3 = t2 * t
            h00 = 2.0 * t3 - 3.0 * t2 + 1.0
            h10 = t3 - 2.0 * t2 + t
            h01 = -2.0 * t3 + 3.0 * t2
            h11 = t3 - t2

            x = h00 * x0 + h10 * mx0 + h01 * x1 + h11 * mx1
            y = h00 * y0 + h10 * my0 + h01 * y1 + h11 * my1

            if i > 0 and k == 0:
                continue
            dense.append((x, y))

    if dense:
        last = points[-1]
        if (abs(dense[-1][0] - last[0]) > 1e-6 or
            abs(dense[-1][1] - last[1]) > 1e-6):
            dense.append((last[0], last[1]))
    return dense


def build_arc_length(points: Sequence[Point2D]) -> List[float]:
    if not points:
        return []
    s_values = [0.0]
    total = 0.0
    for i in range(1, len(points)):
        total += math.hypot(
            float(points[i][0]) - float(points[i - 1][0]),
            float(points[i][1]) - float(points[i - 1][1]),
        )
        s_values.append(float(total))
    return s_values


def sample_polyline_at_s(
    points: Sequence[Point2D],
    s_values: Sequence[float],
    s_query: float,
):
    if not points or not s_values or len(points) != len(s_values):
        return None
    if len(points) == 1:
        return float(points[0][0]), float(points[0][1]), 0

    s_query = float(s_query)
    if s_query <= float(s_values[0]):
        return float(points[0][0]), float(points[0][1]), 0
    if s_query >= float(s_values[-1]):
        last = len(points) - 1
        return float(points[last][0]), float(points[last][1]), max(0, last - 1)

    lo = 0
    hi = len(s_values) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if float(s_values[mid]) <= s_query:
            lo = mid
        else:
            hi = mid

    i0 = lo
    i1 = min(len(points) - 1, i0 + 1)
    s0 = float(s_values[i0])
    s1 = float(s_values[i1])
    if s1 <= s0 + 1e-9:
        return float(points[i0][0]), float(points[i0][1]), i0
    t = (s_query - s0) / (s1 - s0)
    x = float(points[i0][0]) + t * (float(points[i1][0]) - float(points[i0][0]))
    y = float(points[i0][1]) + t * (float(points[i1][1]) - float(points[i0][1]))
    return x, y, i0


def tangent_at_s(
    points: Sequence[Point2D],
    s_values: Sequence[float],
    s_query: float,
):
    sample = sample_polyline_at_s(points, s_values, s_query)
    if sample is None:
        return None
    _, _, seg_idx = sample
    if len(points) < 2:
        return None

    seg_idx = max(0, min(int(seg_idx), len(points) - 2))
    p0 = points[seg_idx]
    p1 = points[seg_idx + 1]

    dx = float(p1[0]) - float(p0[0])
    dy = float(p1[1]) - float(p0[1])
    norm = math.hypot(dx, dy)
    if norm < 1e-9:
        return None
    return dx / norm, dy / norm


def compute_path_yaws(points: Sequence[Point2D]) -> List[float]:
    if not points:
        return []
    if len(points) == 1:
        return [0.0]

    yaws: List[float] = []
    last_yaw = 0.0
    for i in range(len(points)):
        if i == 0:
            dx = float(points[1][0]) - float(points[0][0])
            dy = float(points[1][1]) - float(points[0][1])
        elif i == len(points) - 1:
            dx = float(points[-1][0]) - float(points[-2][0])
            dy = float(points[-1][1]) - float(points[-2][1])
        else:
            dx = float(points[i + 1][0]) - float(points[i - 1][0])
            dy = float(points[i + 1][1]) - float(points[i - 1][1])
        if math.hypot(dx, dy) < 1e-9:
            yaws.append(float(last_yaw))
            continue
        last_yaw = math.atan2(dy, dx)
        yaws.append(float(last_yaw))
    return yaws
