#!/usr/bin/env python3
# coding: utf-8
"""Path utilities for obstacle_roi_filter."""

from typing import Dict, List, Optional, Tuple
import bisect
import math


Point2D = Tuple[float, float]
PathCache = Dict[str, object]
BlToMapTransform = Tuple[float, float, float, float]


def _parse_double_token(text: str) -> Optional[float]:
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(value):
        return None
    return value


def _split_tokens(line: str) -> List[str]:
    normalized = line.replace(",", " ").replace("\t", " ")
    return [tok for tok in normalized.strip().split() if tok]


def _lower_copy(text: str) -> str:
    return str(text).strip().lower()


def _build_segment_cache(pts: List[Point2D]) -> Dict[str, List[float]]:
    """Precompute segment geometry used by point-to-path projection."""
    ax_list: List[float] = []
    ay_list: List[float] = []
    vx_list: List[float] = []
    vy_list: List[float] = []
    inv_vv_list: List[float] = []
    seg_len_list: List[float] = []

    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx = bx - ax
        vy = by - ay
        vv = vx * vx + vy * vy
        if vv < 1e-9:
            inv_vv = 0.0
            seg_len = 0.0
        else:
            inv_vv = 1.0 / vv
            seg_len = math.sqrt(vv)

        ax_list.append(ax)
        ay_list.append(ay)
        vx_list.append(vx)
        vy_list.append(vy)
        inv_vv_list.append(inv_vv)
        seg_len_list.append(seg_len)

    return {
        "ax": ax_list,
        "ay": ay_list,
        "vx": vx_list,
        "vy": vy_list,
        "inv_vv": inv_vv_list,
        "seg_len": seg_len_list,
    }


def build_path_cache(msg, resample_ds: float) -> Optional[PathCache]:
    if msg is None or not msg.poses:
        return None
    pts: List[Point2D] = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
    if len(pts) < 2:
        return None
    if resample_ds > 1e-4:
        pts = resample_points(pts, resample_ds)
    s = compute_s(pts)
    segments = _build_segment_cache(pts)
    return {
        "points": pts,
        "s": s,
        "segments": segments,
        "frame_id": msg.header.frame_id or "map",
    }


def build_path_cache_from_csv(
    csv_file: str,
    resample_ds: float,
    frame_id: str = "map",
) -> Optional[PathCache]:
    if not str(csv_file).strip():
        return None

    points: List[Point2D] = []
    header_parsed = False
    ix = -1
    iy = -1

    try:
        with open(csv_file, "r", encoding="utf-8") as f:
            for raw_line in f:
                line = raw_line.strip()
                if not line:
                    continue
                if line.startswith("#") or line.startswith("//"):
                    continue

                tokens = _split_tokens(line)
                if not tokens:
                    continue

                if not header_parsed:
                    tx = _parse_double_token(tokens[0]) if len(tokens) >= 1 else None
                    ty = _parse_double_token(tokens[1]) if len(tokens) >= 2 else None
                    first_row_is_data = tx is not None and ty is not None
                    if not first_row_is_data:
                        header_parsed = True
                        for i, token in enumerate(tokens):
                            key = _lower_copy(token)
                            if key == "x":
                                ix = int(i)
                            elif key == "y":
                                iy = int(i)
                        if ix < 0 or iy < 0:
                            return None
                        continue
                    header_parsed = True
                    ix = 0
                    iy = 1

                if ix < 0 or iy < 0 or max(ix, iy) >= len(tokens):
                    continue

                x = _parse_double_token(tokens[ix])
                y = _parse_double_token(tokens[iy])
                if x is None or y is None:
                    continue
                points.append((float(x), float(y)))
    except OSError:
        return None

    if len(points) < 2:
        return None
    if resample_ds > 1e-4:
        points = resample_points(points, resample_ds)
    if len(points) < 2:
        return None
    s = compute_s(points)
    segments = _build_segment_cache(points)
    return {
        "points": points,
        "s": s,
        "segments": segments,
        "frame_id": str(frame_id or "map"),
    }


def build_near_path_cache(
    path_cache: PathCache,
    center_s: float,
    backtrack_m: float,
    forward_m: float,
    sample_ds: float,
) -> Optional[PathCache]:
    """Build a short-horizon path cache around center_s while preserving global s-axis."""
    if not isinstance(path_cache, dict):
        return None
    pts = path_cache.get("points")
    s_list = path_cache.get("s")
    frame_id = path_cache.get("frame_id", "map")
    if not isinstance(pts, list) or not isinstance(s_list, list):
        return None
    if len(pts) < 2 or len(s_list) < 2 or len(pts) != len(s_list):
        return None

    try:
        center_s_f = float(center_s)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(center_s_f):
        return None

    backtrack = max(0.0, float(backtrack_m))
    forward = max(0.0, float(forward_m))
    ds = max(0.01, float(sample_ds))
    if forward <= 1e-6:
        return None

    s_min_all = float(s_list[0])
    s_max_all = float(s_list[-1])
    s_min = max(s_min_all, center_s_f - backtrack)
    s_max = min(s_max_all, center_s_f + forward)
    if s_max <= s_min + 1e-4:
        return None

    s_samples: List[float] = [s_min]
    s_curr = s_min
    while s_curr + ds < s_max:
        s_curr += ds
        s_samples.append(s_curr)
    if s_samples[-1] < s_max:
        s_samples.append(s_max)

    out_pts: List[Point2D] = []
    out_s: List[float] = []
    prev_pt: Optional[Point2D] = None
    for s_query in s_samples:
        sampled = sample_point_tangent_at_s(pts, s_list, s_query)
        if sampled is None:
            continue
        cx, cy, _, _, _ = sampled
        pt = (float(cx), float(cy))
        # Skip near-duplicate points to avoid zero-length segments.
        if prev_pt is not None:
            if math.hypot(pt[0] - prev_pt[0], pt[1] - prev_pt[1]) < 1e-6:
                continue
        out_pts.append(pt)
        out_s.append(float(s_query))
        prev_pt = pt

    if len(out_pts) < 2 or len(out_s) < 2:
        return None

    segments = _build_segment_cache(out_pts)
    return {
        "points": out_pts,
        "s": out_s,
        "segments": segments,
        "frame_id": str(frame_id or "map"),
    }


def resample_points(pts: List[Point2D], ds: float) -> List[Point2D]:
    out: List[Point2D] = [pts[0]]
    acc = 0.0
    i = 0
    while i < len(pts) - 1:
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        dx = x1 - x0
        dy = y1 - y0
        seg = math.hypot(dx, dy)
        if seg < 1e-6:
            i += 1
            continue
        while acc + seg >= ds:
            t = (ds - acc) / seg
            nx = x0 + t * dx
            ny = y0 + t * dy
            out.append((nx, ny))
            x0, y0 = nx, ny
            dx = x1 - x0
            dy = y1 - y0
            seg = math.hypot(dx, dy)
            acc = 0.0
            if seg < 1e-6:
                break
        acc += seg
        i += 1
    if out[-1] != pts[-1]:
        out.append(pts[-1])
    return out


def compute_s(pts: List[Point2D]) -> List[float]:
    s: List[float] = [0.0]
    for i in range(1, len(pts)):
        dx = pts[i][0] - pts[i - 1][0]
        dy = pts[i][1] - pts[i - 1][1]
        s.append(s[-1] + math.hypot(dx, dy))
    return s


def quat_to_yaw(q) -> float:
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def make_bl_to_map_transform(pf_pose) -> Optional[BlToMapTransform]:
    if not pf_pose:
        return None
    yaw = quat_to_yaw(pf_pose.orientation)
    return (
        pf_pose.position.x,
        pf_pose.position.y,
        math.cos(yaw),
        math.sin(yaw),
    )


def apply_bl_to_map_transform(
    x_bl: float, y_bl: float, transform: BlToMapTransform
) -> Point2D:
    tx, ty, cos_y, sin_y = transform
    mx = tx + cos_y * x_bl - sin_y * y_bl
    my = ty + sin_y * x_bl + cos_y * y_bl
    return mx, my


def transform_to_path_frame(
    x_bl: float, y_bl: float, frame_id: str, pf_pose
) -> Optional[Point2D]:
    if frame_id in ("", "base_link"):
        return x_bl, y_bl
    tf = make_bl_to_map_transform(pf_pose)
    if tf is None:
        return None
    return apply_bl_to_map_transform(x_bl, y_bl, tf)


def project_point_to_sd(
    pts: List[Point2D],
    s_list: List[float],
    px: float,
    py: float,
    search_window: int,
    seed_idx: Optional[int] = None,
    segment_cache: Optional[Dict[str, List[float]]] = None,
    min_seg_idx: Optional[int] = None,
    max_seg_idx: Optional[int] = None,
    *,
    ref_yaw: Optional[float] = None,
    heading_tol_rad: Optional[float] = None,
    max_advance: Optional[int] = None,
    max_backtrack: Optional[int] = None,
) -> Optional[Tuple[float, float, int]]:
    n = len(pts)
    if n < 2:
        return None

    ax_list = None
    ay_list = None
    vx_list = None
    vy_list = None
    inv_vv_list = None
    seg_len_list = None
    if segment_cache:
        ax_list = segment_cache.get("ax")
        ay_list = segment_cache.get("ay")
        vx_list = segment_cache.get("vx")
        vy_list = segment_cache.get("vy")
        inv_vv_list = segment_cache.get("inv_vv")
        seg_len_list = segment_cache.get("seg_len")
        if not (
            isinstance(ax_list, list)
            and isinstance(ay_list, list)
            and isinstance(vx_list, list)
            and isinstance(vy_list, list)
            and isinstance(inv_vv_list, list)
            and isinstance(seg_len_list, list)
            and len(ax_list) == n - 1
            and len(ay_list) == n - 1
            and len(vx_list) == n - 1
            and len(vy_list) == n - 1
            and len(inv_vv_list) == n - 1
            and len(seg_len_list) == n - 1
        ):
            ax_list = None
            ay_list = None
            vx_list = None
            vy_list = None
            inv_vv_list = None
            seg_len_list = None

    start = 0
    end = n - 2
    if seed_idx is not None:
        w = max(10, search_window)
        start = max(0, seed_idx - w)
        end = min(n - 2, seed_idx + w)
        # strict path-order 가드: control 의 max_index_advance/backtrack_per_cycle 와
        # 동등. seed 가 있을 때만 적용 — fresh full-search (seed_idx=None) 에는 무영향.
        if max_backtrack is not None:
            start = max(start, seed_idx - int(max(0, max_backtrack)))
        if max_advance is not None:
            end = min(end, seed_idx + int(max(0, max_advance)))
    if min_seg_idx is not None:
        start = max(start, int(min_seg_idx))
    if max_seg_idx is not None:
        end = min(end, int(max_seg_idx))
    if start > end:
        return None

    best_d2 = None
    best_i = None
    best_t = 0.0
    best_vx = 0.0
    best_vy = 0.0
    best_ax = 0.0
    best_ay = 0.0
    best_seg_len = 0.0
    for i in range(start, end + 1):
        if ax_list is not None:
            ax = ax_list[i]
            ay = ay_list[i]
            vx = vx_list[i]
            vy = vy_list[i]
            inv_vv = inv_vv_list[i]
            if inv_vv <= 0.0:
                continue
            seg_len = seg_len_list[i]
        else:
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            vx = bx - ax
            vy = by - ay
            vv = vx * vx + vy * vy
            if vv < 1e-9:
                continue
            inv_vv = 1.0 / vv
            seg_len = math.sqrt(vv)

        if ref_yaw is not None and heading_tol_rad is not None:
            if abs(_normalize_angle(math.atan2(vy, vx) - ref_yaw)) > heading_tol_rad:
                continue

        wx = px - ax
        wy = py - ay
        t = (wx * vx + wy * vy) * inv_vv
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        projx = ax + t * vx
        projy = ay + t * vy
        dx = px - projx
        dy = py - projy
        d2 = dx * dx + dy * dy
        if best_d2 is None or d2 < best_d2:
            best_d2 = d2
            best_i = i
            best_t = t
            best_vx = vx
            best_vy = vy
            best_ax = ax
            best_ay = ay
            best_seg_len = seg_len

    if best_i is None:
        return None

    s = s_list[best_i] + best_t * best_seg_len
    cross = best_vx * (py - best_ay) - best_vy * (px - best_ax)
    sign = 1.0 if cross >= 0.0 else -1.0
    d = sign * math.sqrt(best_d2)
    return s, d, best_i


def sample_point_tangent_at_s(
    pts: List[Point2D],
    s_list: List[float],
    s_query: float,
) -> Optional[Tuple[float, float, float, float, int]]:
    """Sample center point + unit tangent on path at arc-length s_query."""
    if len(pts) < 2 or len(s_list) != len(pts):
        return None

    s_min = float(s_list[0])
    s_max = float(s_list[-1])
    s_clamped = min(max(float(s_query), s_min), s_max)

    i = bisect.bisect_right(s_list, s_clamped) - 1
    if i < 0:
        i = 0
    if i >= len(pts) - 1:
        i = len(pts) - 2

    x0, y0 = pts[i]
    x1, y1 = pts[i + 1]
    ds = float(s_list[i + 1] - s_list[i])
    if ds <= 1e-9:
        # Fallback: find the nearest non-degenerate neighbor segment.
        found = False
        for j in range(max(0, i - 2), min(len(pts) - 1, i + 3)):
            tx = pts[j + 1][0] - pts[j][0]
            ty = pts[j + 1][1] - pts[j][1]
            norm = math.hypot(tx, ty)
            if norm > 1e-9:
                i = j
                x0, y0 = pts[j]
                ds = float(s_list[j + 1] - s_list[j])
                x1, y1 = pts[j + 1]
                found = True
                break
        if not found:
            return None

    ratio = 0.0
    if ds > 1e-9:
        ratio = (s_clamped - float(s_list[i])) / ds
    ratio = min(max(ratio, 0.0), 1.0)
    cx = x0 + (x1 - x0) * ratio
    cy = y0 + (y1 - y0) * ratio

    tx = x1 - x0
    ty = y1 - y0
    norm = math.hypot(tx, ty)
    if norm <= 1e-9:
        return None

    return cx, cy, tx / norm, ty / norm, i


def offset_point_with_normal(
    cx: float,
    cy: float,
    tx: float,
    ty: float,
    d: float,
) -> Point2D:
    """Offset a center point by signed lateral distance d in Frenet normal."""
    nx = -ty
    ny = tx
    return cx + float(d) * nx, cy + float(d) * ny
