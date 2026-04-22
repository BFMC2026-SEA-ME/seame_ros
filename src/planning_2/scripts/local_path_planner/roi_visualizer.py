#!/usr/bin/env python3
# coding: utf-8

import math
from typing import List, Optional, Sequence, Tuple

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

Point2D = Tuple[float, float]


class PathRoiCache:
    def __init__(self):
        self._cache_key = None
        self._left_pts: List[Point2D] = []
        self._right_pts: List[Point2D] = []

    def build_markers(
        self,
        points: Sequence[Point2D],
        idx: int,
        frame_id: str,
        stamp,
        lane_width_m: float,
        roi_margin_m: float,
        ahead_pts: int,
        behind_pts: int,
    ) -> Optional[MarkerArray]:
        if not points or len(points) < 2:
            return None

        n = len(points)
        ahead = max(1, int(ahead_pts))
        behind = max(0, int(behind_pts))
        start = max(0, idx - behind)
        end = min(n - 2, idx + ahead)
        if end <= start:
            return None

        half_w = max(0.0, 0.5 * lane_width_m + roi_margin_m)
        key = (id(points), idx, start, end, half_w)
        if key != self._cache_key:
            left_pts: List[Point2D] = []
            right_pts: List[Point2D] = []
            for i in range(start, end + 1):
                x0, y0 = points[i]
                x1, y1 = points[i + 1] if i + 1 < n else points[i]
                dx = x1 - x0
                dy = y1 - y0
                seg_len = math.hypot(dx, dy)
                if seg_len < 1e-6:
                    continue
                nx = -dy / seg_len
                ny = dx / seg_len
                left_pts.append((x0 + nx * half_w, y0 + ny * half_w))
                right_pts.append((x0 - nx * half_w, y0 - ny * half_w))

            self._cache_key = key
            self._left_pts = left_pts
            self._right_pts = right_pts

        if not self._left_pts or not self._right_pts:
            return None

        markers = MarkerArray()

        left = Marker()
        left.header.frame_id = frame_id
        left.header.stamp = stamp
        left.ns = "path_roi"
        left.id = 0
        left.type = Marker.LINE_STRIP
        left.action = Marker.ADD
        left.scale.x = 0.02
        left.color.r = 0.0
        left.color.g = 1.0
        left.color.b = 0.0
        left.color.a = 0.9
        for x, y in self._left_pts:
            left.points.append(Point(x=x, y=y, z=0.1))

        right = Marker()
        right.header.frame_id = frame_id
        right.header.stamp = stamp
        right.ns = "path_roi"
        right.id = 1
        right.type = Marker.LINE_STRIP
        right.action = Marker.ADD
        right.scale.x = 0.02
        right.color.r = 0.0
        right.color.g = 0.6
        right.color.b = 1.0
        right.color.a = 0.9
        for x, y in self._right_pts:
            right.points.append(Point(x=x, y=y, z=0.1))

        markers.markers.append(left)
        markers.markers.append(right)
        return markers
