#!/usr/bin/env python3
# coding: utf-8

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Bool, Int32MultiArray

from planning_2.msg import PathTrackingState


class EdgeTracker(Node):
    def __init__(self):
        super().__init__('edge_tracker')

        self.declare_parameter('pose_topic', '/global_pose')
        self.declare_parameter('pose_type', 'posestamped')
        self.declare_parameter('window_size', 80)
        self.declare_parameter('forward_only_window', 120)
        self.declare_parameter('jump_max', 80)
        self.declare_parameter('reacquire_dist_threshold', 1.0)
        self.declare_parameter('mode', 'KEEP_LANE')
        self.declare_parameter('track_path_topic', '/global_path')
        self.declare_parameter('track_path_node_ids_topic', '/track_path_node_ids')
        self.declare_parameter('lane_change_zone_topic', '/in_lane_change_zone')
        self.declare_parameter('lane_change_node_ranges', '')

        self.pose_topic = self.get_parameter('pose_topic').value
        self.pose_type = str(self.get_parameter('pose_type').value).lower()
        self.window_size = int(self.get_parameter('window_size').value)
        self.forward_only_window = int(
            self.get_parameter('forward_only_window').value
        )
        self.jump_max = int(self.get_parameter('jump_max').value)
        self.reacquire_dist_threshold = float(
            self.get_parameter('reacquire_dist_threshold').value
        )
        self.mode = str(self.get_parameter('mode').value).upper()
        self.track_path_topic = str(self.get_parameter('track_path_topic').value)
        self.track_path_node_ids_topic = str(
            self.get_parameter('track_path_node_ids_topic').value
        )
        self.lane_change_zone_topic = str(
            self.get_parameter('lane_change_zone_topic').value
        )
        self.lane_change_node_ranges = self._normalize_node_ranges(
            self.get_parameter('lane_change_node_ranges').value,
        )
        self.get_logger().info(
            f"lane_change_node_ranges loaded: {self.lane_change_node_ranges}"
        )

        self.path_points = []
        self.path_node_ids = []
        self.s_on_path = []
        self.prev_index = None
        self._path_len = 0

        self.create_subscription(Path, self.track_path_topic, self._path_cb, 10)
        self.create_subscription(
            Int32MultiArray,
            self.track_path_node_ids_topic,
            self._node_ids_cb,
            10,
        )

        if self.pose_type == 'odom':
            self.create_subscription(Odometry, self.pose_topic, self._odom_cb, 20)
        elif self.pose_type == 'posestamped':
            self.create_subscription(
                PoseStamped, self.pose_topic, self._pose_cb, 20
            )
        elif self.pose_type == 'posecov':
            self.create_subscription(
                PoseWithCovarianceStamped, self.pose_topic, self._pose_cov_cb, 20
            )
        else:
            self.get_logger().warn(
                f"Unknown pose_type '{self.pose_type}', defaulting to odom."
            )
            self.create_subscription(Odometry, self.pose_topic, self._odom_cb, 20)

        self.state_pub = self.create_publisher(
            PathTrackingState, '/path_tracking_state', 10
        )
        self.in_zone_pub = self.create_publisher(
            Bool, self.lane_change_zone_topic, 10
        )

    def _normalize_node_ranges(self, value):
        ranges = []
        entries = []
        if isinstance(value, str):
            tokens = [t for t in value.replace(',', ' ').split() if t]
            try:
                ints = [int(t) for t in tokens]
            except ValueError:
                ints = []
            if len(ints) % 2 == 0 and ints:
                entries = [ints[i:i + 2] for i in range(0, len(ints), 2)]
        elif isinstance(value, (list, tuple)):
            if value and all(isinstance(v, (list, tuple)) for v in value):
                entries = list(value)
            else:
                flat = []
                for v in value:
                    try:
                        flat.append(int(v))
                    except (TypeError, ValueError):
                        continue
                if len(flat) % 2 == 0 and flat:
                    entries = [flat[i:i + 2] for i in range(0, len(flat), 2)]

        for entry in entries:
            if len(entry) != 2:
                continue
            try:
                start = int(entry[0])
                end = int(entry[1])
            except (TypeError, ValueError):
                continue
            if start > end:
                start, end = end, start
            ranges.append((start, end))

        if not ranges:
            raise RuntimeError(
                "lane_change_node_ranges is empty or invalid. "
                "Set planning_2/config/lane_change.yaml with at least one [start, end] range."
            )
        return ranges

    def _node_in_any_range(self, node_id):
        for start, end in self.lane_change_node_ranges:
            if start <= node_id <= end:
                return True
        return False

    def _path_cb(self, msg: Path):
        points = []
        for pose in msg.poses:
            p = pose.pose.position
            points.append((p.x, p.y))

        self.path_points = points
        self._path_len = len(points)
        self.s_on_path = self._build_s_on_path(points)
        self.prev_index = None

    def _node_ids_cb(self, msg: Int32MultiArray):
        self.path_node_ids = list(msg.data)
        if self.path_points and len(self.path_node_ids) != len(self.path_points):
            self.get_logger().warn(
                'track_path_node_ids length does not match track_path.'
            )

    def _current_mode(self):
        return self.mode

    def _odom_cb(self, msg: Odometry):
        pos = msg.pose.pose.position
        self._process_pose(pos.x, pos.y, msg.header.stamp)

    def _pose_cb(self, msg: PoseStamped):
        pos = msg.pose.position
        self._process_pose(pos.x, pos.y, msg.header.stamp)

    def _pose_cov_cb(self, msg: PoseWithCovarianceStamped):
        pos = msg.pose.pose.position
        self._process_pose(pos.x, pos.y, msg.header.stamp)

    def _process_pose(self, x, y, stamp=None):
        if not self.path_points:
            return
        if self._path_len != len(self.path_points):
            self._path_len = len(self.path_points)
            self.prev_index = None

        idx, dist2 = self._find_nearest_index(x, y)
        if idx is None:
            return

        dist = math.sqrt(dist2)
        if self.reacquire_dist_threshold > 0.0 and dist > self.reacquire_dist_threshold:
            idx, dist2 = self._global_search(x, y)
            if idx is None:
                return
            dist = math.sqrt(dist2)

        if self.prev_index is not None and self.jump_max > 0:
            if abs(idx - self.prev_index) > self.jump_max:
                if idx > self.prev_index:
                    idx = self.prev_index + self.jump_max
                else:
                    idx = self.prev_index - self.jump_max
                idx = max(0, min(idx, len(self.path_points) - 1))
                dist = math.sqrt(self._dist2_to_index(x, y, idx))

        mode = self._current_mode()

        if mode == 'CHANGING' and self.prev_index is not None:
            if idx < self.prev_index:
                idx = self.prev_index
                dist = math.sqrt(self._dist2_to_index(x, y, idx))

        self.prev_index = idx

        node_id = -1
        if self.path_node_ids and len(self.path_node_ids) == len(self.path_points):
            node_id = int(self.path_node_ids[idx])

        s_on_path = 0.0
        if self.s_on_path and idx < len(self.s_on_path):
            s_on_path = float(self.s_on_path[idx])

        in_node_range = self._node_in_any_range(node_id) if node_id >= 0 else False
        in_lane_change_zone = in_node_range

        state = PathTrackingState()
        state.path_index = int(idx)
        state.edge_id = int(node_id)
        state.distance_to_path = float(dist)
        state.s_on_path = float(s_on_path)
        state.in_lane_change_zone = bool(in_lane_change_zone)
        self.state_pub.publish(state)

        zone_msg = Bool()
        zone_msg.data = bool(in_lane_change_zone)
        self.in_zone_pub.publish(zone_msg)

    def _find_nearest_index(self, x, y):
        if self.prev_index is None:
            return self._global_search(x, y)

        n = len(self.path_points)
        if n == 0:
            return None, None

        if self._current_mode() == 'CHANGING':
            start = self.prev_index
            end = min(n - 1, self.prev_index + max(1, self.forward_only_window))
        else:
            w = max(1, self.window_size)
            start = max(0, self.prev_index - w)
            end = min(n - 1, self.prev_index + w)

        return self._window_search(x, y, start, end)

    def _global_search(self, x, y):
        if not self.path_points:
            return None, None
        best_idx = None
        best_d2 = None
        for i, (px, py) in enumerate(self.path_points):
            d2 = (x - px) ** 2 + (y - py) ** 2
            if best_d2 is None or d2 < best_d2:
                best_d2 = d2
                best_idx = i
        return best_idx, best_d2

    def _window_search(self, x, y, start, end):
        best_idx = None
        best_d2 = None
        for i in range(start, end + 1):
            px, py = self.path_points[i]
            d2 = (x - px) ** 2 + (y - py) ** 2
            if best_d2 is None or d2 < best_d2:
                best_d2 = d2
                best_idx = i
        return best_idx, best_d2

    def _dist2_to_index(self, x, y, idx):
        px, py = self.path_points[idx]
        return (x - px) ** 2 + (y - py) ** 2

    def _build_s_on_path(self, points):
        if not points:
            return []
        s_vals = [0.0]
        total = 0.0
        for i in range(1, len(points)):
            dx = points[i][0] - points[i - 1][0]
            dy = points[i][1] - points[i - 1][1]
            total += math.hypot(dx, dy)
            s_vals.append(total)
        return s_vals


def main(args=None):
    rclpy.init(args=args)
    node = EdgeTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
