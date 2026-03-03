#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header
from geometry_msgs.msg import Pose, Point, Quaternion, TransformStamped
import tf2_ros

import numpy as np
import math
import cv2
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


class SimpleMapPublisher(Node):
    def __init__(self):
        super().__init__('simple_map_publisher')

        # 파라미터
        def _candidate_map_paths():
            candidates = []
            try:
                share_dir = get_package_share_directory('perception')
                candidates.extend([
                    Path(share_dir) / 'maps' / 'lab_track.pgm',
                    Path(share_dir) / 'maps' / 'lab_track.png',
                    Path(share_dir) / 'maps' / 'lab_track.jpg',
                ])
            except Exception:
                pass

            # fallback: repo src/map/lab/
            repo_root = Path(__file__).resolve().parents[3]
            candidates.extend([
                repo_root / 'src' / 'map' / 'lab' / 'lab_track.pgm',
                repo_root / 'src' / 'map' / 'lab' / 'lab_track.png',
                repo_root / 'src' / 'map' / 'lab' / 'lab_track.jpg',
            ])
            return candidates

        def _default_map_path() -> str:
            for path in _candidate_map_paths():
                if path.exists():
                    return str(path)
            return ""

        default_image_path = _default_map_path()
        self.declare_parameter('image_path', default_image_path)
        self.declare_parameter('resolution', 0.01008072)
        # self.declare_parameter('resolution',0.002378 )
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('origin_x', 0.0)
        self.declare_parameter('origin_y', 0.0)
        self.declare_parameter('origin_yaw', 0.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('publish_map_to_odom_tf', True)
        # use_sim_time is often pre-declared by launch; avoid double declaration
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)

        image_path = self.get_parameter('image_path').get_parameter_value().string_value
        res = self.get_parameter('resolution').get_parameter_value().double_value
        frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        origin_x = self.get_parameter('origin_x').get_parameter_value().double_value
        origin_y = self.get_parameter('origin_y').get_parameter_value().double_value
        origin_yaw = self.get_parameter('origin_yaw').get_parameter_value().double_value
        publish_map_to_odom_tf = self.get_parameter('publish_map_to_odom_tf').get_parameter_value().bool_value

        if not image_path or not os.path.isfile(image_path):
            self.get_logger().warn(
                f"Invalid image_path: {image_path}. Trying fallback candidates."
            )
            image_path = ""
            for candidate in _candidate_map_paths():
                if candidate.exists():
                    image_path = str(candidate)
                    break

        if not image_path or not os.path.isfile(image_path):
            self.get_logger().error(f"No valid map image found. image_path: {image_path}")
            raise SystemExit

        # PGM 그대로 읽어서 occupancygrid로 변환
        self.get_logger().info(f"Loading map image: {image_path}")
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            self.get_logger().error(f"Failed to load image: {image_path}")
            raise SystemExit

        height, width = img.shape[:2]

        # 좌표계 기준: 원점=왼쪽 아래, x=오른쪽, y=위
        # 이미지 좌표는 원점이 왼쪽 위이므로 상하 플립으로 y축을 맞춘다.
        img = cv2.flip(img, 0)

        # 0(흰색)~255(검정) → 0~100
        # 흰색 = free(0), 검정 = occupied(100)
        # occ = 100 - (img.astype(np.float32) / 255.0 * 100.0)
        # occ = np.clip(occ, 0, 100).astype(np.int8)

        occ = (img.astype(np.float32) / 255.0 * 100.0)
        occ = np.clip(occ, 0, 100).astype(np.int8)

        self.grid = OccupancyGrid()
        self.grid.header = Header()
        self.grid.header.frame_id = frame_id

        self.grid.info.resolution = res
        self.grid.info.width = width
        self.grid.info.height = height

        q = Quaternion()
        q.w = math.cos(origin_yaw * 0.5)
        q.z = math.sin(origin_yaw * 0.5)

        self.grid.info.origin = Pose(
            position=Point(x=origin_x, y=origin_y, z=0.0),
            orientation=q
        )

        self.grid.data = occ.flatten().tolist()

        # Publish a static TF map -> odom so RViz has a map frame (identity by default).
        if publish_map_to_odom_tf:
            self.tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
            tf_msg = TransformStamped()
            tf_msg.header.stamp = self.get_clock().now().to_msg()
            tf_msg.header.frame_id = frame_id
            tf_msg.child_frame_id = odom_frame
            tf_msg.transform.translation.x = 0.0
            tf_msg.transform.translation.y = 0.0
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(tf_msg)

        # Publish /map with transient_local durability to match typical map QoS.
        map_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(OccupancyGrid, '/map', map_qos)

        # 1Hz로 계속 퍼블리시 → QoS 꼬여도 RViz가 언젠간 받음
        self.timer = self.create_timer(1.0, self.timer_cb)

        self.get_logger().info(
            f"Publishing map from {image_path} as /map "
            f"({width} x {height}, res={res})"
        )

    def timer_cb(self):
        self.grid.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.grid)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleMapPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
