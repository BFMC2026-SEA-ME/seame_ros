#!/usr/bin/env python3
# coding: utf-8
"""Debug visualizer: label `/control_path` (or any nav_msgs/Path) with index.

Subscribes a Path topic and publishes a MarkerArray of TEXT markers showing the
path index at every `label_stride` poses, placed directly on top of the path.

Use in RViz alongside `/control/global_lookahead_target` and
`/car_blocking_window_markers` to verify which node is following the path's
index order correctly.

Run:
  ros2 run perception_2 path_index_marker.py

Params:
  path_topic     (str)   default "/control_path"
  marker_topic   (str)   default "/control_path/index_markers"
  label_stride   (int)   default 20    -- index 라벨 간격 (path 점 단위)
  text_size      (float) default 0.08  -- TEXT scale.z (m)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray


class PathIndexMarker(Node):
    def __init__(self):
        super().__init__("path_index_marker")

        self.path_topic = self.declare_parameter(
            "path_topic", "/control_path"
        ).get_parameter_value().string_value
        self.marker_topic = self.declare_parameter(
            "marker_topic", "/control_path/index_markers"
        ).get_parameter_value().string_value
        self.label_stride = int(self.declare_parameter("label_stride", 20).value)
        self.text_size = float(self.declare_parameter("text_size", 0.08).value)

        if self.label_stride < 1:
            self.label_stride = 1

        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        marker_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Path, self.path_topic, self._on_path, path_qos)
        self.pub = self.create_publisher(MarkerArray, self.marker_topic, marker_qos)

        self.get_logger().info(
            f"path_index_marker: subscribing '{self.path_topic}', publishing "
            f"'{self.marker_topic}', label_stride={self.label_stride}"
        )

    def _on_path(self, msg: Path):
        n = len(msg.poses)
        markers = MarkerArray()

        # 매 갱신마다 이전 마커 비우기 (path 크기 바뀌면 잔존 인덱스 잔상 방지)
        delete_all = Marker()
        delete_all.header.frame_id = msg.header.frame_id or "map"
        delete_all.header.stamp = msg.header.stamp
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        if n == 0:
            self.pub.publish(markers)
            self.get_logger().warn("Received empty path", throttle_duration_sec=2.0)
            return

        frame_id = msg.header.frame_id or "map"

        next_id = 0
        for i in range(0, n, self.label_stride):
            t = Marker()
            t.header.frame_id = frame_id
            t.header.stamp = msg.header.stamp
            t.ns = "path_index"
            t.id = next_id
            next_id += 1
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            p = msg.poses[i].pose.position
            t.pose.position.x = p.x
            t.pose.position.y = p.y
            t.pose.position.z = p.z + 0.02
            t.pose.orientation.w = 1.0
            t.scale.z = self.text_size
            t.color.a = 1.0
            t.color.r = 1.0
            t.color.g = 0.2
            t.color.b = 1.0
            t.text = str(i)
            markers.markers.append(t)

        self.pub.publish(markers)
        self.get_logger().info(
            f"Published {len(markers.markers) - 1} index labels for path "
            f"(n={n}, frame={frame_id})",
            throttle_duration_sec=5.0,
        )


def main():
    rclpy.init()
    node = PathIndexMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
