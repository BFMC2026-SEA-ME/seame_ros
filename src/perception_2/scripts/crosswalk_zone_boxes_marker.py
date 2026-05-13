#!/usr/bin/env python3
# coding: utf-8
"""Publish RViz markers for global_planning crosswalk_zone_boxes."""

import ast
import os
from pathlib import Path
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


Box = Tuple[float, float, float, float]


def default_lane_change_params_file() -> str:
    return str(Path(__file__).resolve().parents[3] / "src/Params/sim_lane_change.yaml")


def parse_boxes(value: str) -> List[Box]:
    text = str(value or "").strip()
    if not text:
        return []

    try:
        parsed = ast.literal_eval("[" + text + "]")
        boxes = []
        for item in parsed:
            if isinstance(item, (list, tuple)) and len(item) == 4:
                boxes.append(tuple(float(v) for v in item))
        if boxes:
            return boxes
    except (SyntaxError, ValueError, TypeError):
        pass

    buf = []
    for ch in text:
        if ch in ",[]();\n\t\r":
            buf.append(" ")
        else:
            buf.append(ch)
    nums = []
    for token in "".join(buf).split():
        try:
            nums.append(float(token))
        except ValueError:
            continue

    usable = len(nums) - (len(nums) % 4)
    return [
        (nums[i], nums[i + 1], nums[i + 2], nums[i + 3])
        for i in range(0, usable, 4)
    ]


def extract_boxes_from_yaml(path: str) -> Optional[str]:
    if not path or not os.path.exists(path):
        return None

    try:
        import yaml  # type: ignore

        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        params = (
            data.get("global_planning_node", {})
            .get("ros__parameters", {})
        )
        value = params.get("crosswalk_zone_boxes")
        if value is not None:
            return str(value)
    except Exception:
        pass

    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            stripped = line.strip()
            if stripped.startswith("crosswalk_zone_boxes:"):
                value = stripped.split(":", 1)[1].strip()
                if (
                    len(value) >= 2
                    and value[0] in ("'", '"')
                    and value[-1] == value[0]
                ):
                    value = value[1:-1]
                return value
    return None


class CrosswalkZoneBoxesMarker(Node):
    def __init__(self) -> None:
        super().__init__("crosswalk_zone_boxes_marker")

        self.declare_parameter("lane_change_params_file", default_lane_change_params_file())
        self.declare_parameter("crosswalk_zone_boxes", "")
        source_boxes = self.load_source_boxes()

        self.declare_parameter("max_edit_boxes", max(12, len(source_boxes)))
        self.max_edit_boxes = max(1, int(self.get_parameter("max_edit_boxes").value))
        self.declare_parameter("box_count", len(source_boxes))
        for i in range(self.max_edit_boxes):
            box = source_boxes[i] if i < len(source_boxes) else (0.0, 0.0, 0.0, 0.0)
            prefix = "box_%d" % (i + 1)
            self.declare_parameter(prefix + "_enabled", i < len(source_boxes))
            self.declare_parameter(prefix + "_x1", float(box[0]))
            self.declare_parameter(prefix + "_y1", float(box[1]))
            self.declare_parameter(prefix + "_x2", float(box[2]))
            self.declare_parameter(prefix + "_y2", float(box[3]))

        self.declare_parameter("marker_topic", "/debug/crosswalk_zone_boxes")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("publish_rate_hz", 1.0)
        self.declare_parameter("line_width", 0.04)
        self.declare_parameter("fill_alpha", 0.18)
        self.declare_parameter("box_scale", 1.0)
        self.declare_parameter("box_margin_x", 0.0)
        self.declare_parameter("box_margin_y", 0.0)
        self.declare_parameter("z", 0.03)

        marker_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(
            MarkerArray,
            str(self.get_parameter("marker_topic").value),
            marker_qos,
        )

        rate = max(0.1, float(self.get_parameter("publish_rate_hz").value))
        self.timer = self.create_timer(1.0 / rate, self.publish_markers)
        self._last_signature = None

        self.get_logger().info(
            "crosswalk_zone_boxes_marker publishing MarkerArray on %s"
            % str(self.get_parameter("marker_topic").value)
        )

    def load_source_boxes(self) -> List[Box]:
        raw = str(self.get_parameter("crosswalk_zone_boxes").value).strip()
        if not raw:
            path = str(self.get_parameter("lane_change_params_file").value).strip()
            raw = extract_boxes_from_yaml(path) or ""
        return parse_boxes(raw)

    def load_boxes(self) -> List[Box]:
        count = max(0, min(int(self.get_parameter("box_count").value), self.max_edit_boxes))
        boxes = []
        for i in range(count):
            prefix = "box_%d" % (i + 1)
            if not bool(self.get_parameter(prefix + "_enabled").value):
                continue
            boxes.append(
                (
                    float(self.get_parameter(prefix + "_x1").value),
                    float(self.get_parameter(prefix + "_y1").value),
                    float(self.get_parameter(prefix + "_x2").value),
                    float(self.get_parameter(prefix + "_y2").value),
                )
            )
        return boxes

    def publish_markers(self) -> None:
        boxes = self.load_boxes()
        frame_id = str(self.get_parameter("frame_id").value)
        line_width = float(self.get_parameter("line_width").value)
        fill_alpha = float(self.get_parameter("fill_alpha").value)
        box_scale = max(0.0, float(self.get_parameter("box_scale").value))
        box_margin_x = float(self.get_parameter("box_margin_x").value)
        box_margin_y = float(self.get_parameter("box_margin_y").value)
        z = float(self.get_parameter("z").value)

        signature = tuple(boxes)
        if signature != self._last_signature:
            self._last_signature = signature
            self.get_logger().info("loaded %d crosswalk zone boxes" % len(boxes))

        now = self.get_clock().now().to_msg()
        markers = MarkerArray()

        clear = Marker()
        clear.header.stamp = now
        clear.header.frame_id = frame_id
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for i, box in enumerate(boxes):
            x1, y1, x2, y2 = box
            xmin, xmax = min(x1, x2), max(x1, x2)
            ymin, ymax = min(y1, y2), max(y1, y2)
            cx = 0.5 * (xmin + xmax)
            cy = 0.5 * (ymin + ymax)
            half_w = max(0.0005, 0.5 * (xmax - xmin) * box_scale + box_margin_x)
            half_h = max(0.0005, 0.5 * (ymax - ymin) * box_scale + box_margin_y)
            xmin, xmax = cx - half_w, cx + half_w
            ymin, ymax = cy - half_h, cy + half_h

            fill = Marker()
            fill.header.stamp = now
            fill.header.frame_id = frame_id
            fill.ns = "crosswalk_zone_fill"
            fill.id = i
            fill.type = Marker.CUBE
            fill.action = Marker.ADD
            fill.pose.position.x = cx
            fill.pose.position.y = cy
            fill.pose.position.z = z
            fill.pose.orientation.w = 1.0
            fill.scale.x = max(0.001, xmax - xmin)
            fill.scale.y = max(0.001, ymax - ymin)
            fill.scale.z = 0.02
            fill.color.r = 1.0
            fill.color.g = 0.75
            fill.color.b = 0.05
            fill.color.a = max(0.0, min(1.0, fill_alpha))
            markers.markers.append(fill)

            outline = Marker()
            outline.header.stamp = now
            outline.header.frame_id = frame_id
            outline.ns = "crosswalk_zone_outline"
            outline.id = i
            outline.type = Marker.LINE_STRIP
            outline.action = Marker.ADD
            outline.pose.orientation.w = 1.0
            outline.scale.x = max(0.001, line_width)
            outline.color.r = 1.0
            outline.color.g = 0.45
            outline.color.b = 0.0
            outline.color.a = 1.0
            outline.points = [
                Point(x=xmin, y=ymin, z=z + 0.03),
                Point(x=xmax, y=ymin, z=z + 0.03),
                Point(x=xmax, y=ymax, z=z + 0.03),
                Point(x=xmin, y=ymax, z=z + 0.03),
                Point(x=xmin, y=ymin, z=z + 0.03),
            ]
            markers.markers.append(outline)

            label = Marker()
            label.header.stamp = now
            label.header.frame_id = frame_id
            label.ns = "crosswalk_zone_label"
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = cx
            label.pose.position.y = cy
            label.pose.position.z = z + 0.18
            label.pose.orientation.w = 1.0
            label.scale.z = 0.18
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0
            label.text = "CW %d" % (i + 1)
            markers.markers.append(label)

        self.pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CrosswalkZoneBoxesMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
