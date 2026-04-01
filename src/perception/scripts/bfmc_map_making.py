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

        # 노드 파라미터와 맵 탐색 경로를 준비한다.
        def _map_search_dirs():
            directories = []
            try:
                share_dir = get_package_share_directory('perception')
                directories.append(Path(share_dir) / 'maps')
            except Exception:
                pass

            # 설치본 share에 맵이 없으면 repo 내부 원본 경로를 fallback으로 사용한다.
            repo_root = Path(__file__).resolve().parents[3]
            directories.append(repo_root / 'src' / 'map' / 'bfmc')
            return directories

        def _candidate_map_paths(requested_path: str = ""):
            candidates = []

            if requested_path:
                requested = Path(requested_path).expanduser()
                candidates.append(requested)
                for directory in _map_search_dirs():
                    candidates.append(directory / requested.name)

            for directory in _map_search_dirs():
                candidates.extend([
                    directory / 'bfmc_track.pgm',
                    directory / 'bfmc_track.png',
                    directory / 'bfmc_track.jpg',
                ])
            return candidates

        def _default_map_path() -> str:
            for path in _candidate_map_paths():
                if path.exists():
                    return str(path)
            return ""

        default_image_path = _default_map_path()
        self.declare_parameter('image_path', default_image_path)
        # track.graphml 좌표 범위와 track.png 도형 bounding box를 기준으로
        # 잡은 1차 근사 해상도. (약 0.00207 m/px)
        self.declare_parameter('resolution', 0.00207)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('origin_x', 0.0)
        self.declare_parameter('origin_y', 0.0)
        self.declare_parameter('origin_yaw', 0.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('publish_map_to_odom_tf', True)
        # launch에서 미리 선언된 경우가 많아서 중복 선언을 피한다.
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
            for candidate in _candidate_map_paths(
                self.get_parameter('image_path').get_parameter_value().string_value
            ):
                if candidate.exists():
                    image_path = str(candidate)
                    break

        if not image_path or not os.path.isfile(image_path):
            self.get_logger().error(f"No valid map image found. image_path: {image_path}")
            raise SystemExit

        # 흑백 맵 이미지를 읽어 OccupancyGrid로 변환한다.
        self.get_logger().info(f"Loading map image: {image_path}")
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            self.get_logger().error(f"Failed to load image: {image_path}")
            raise SystemExit

        height, width = img.shape[:2]

        # ROS map 좌표계는 좌하단 원점, 이미지 좌표계는 좌상단 원점이므로
        # y축 방향을 맞추기 위해 상하 반전한다.
        img = cv2.flip(img, 0)

        # OpenCV grayscale 기준으로 0=검정, 255=흰색이다.
        # 현재 변환식은 검정 픽셀을 free(0), 흰 픽셀을 occupied(100)로 보낸다.
        # 따라서 검은 바탕 + 흰 차선 이미지라면 RViz에서는 흰 바탕 + 검은 차선으로 보인다.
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

        # 필요하면 map -> odom 정적 TF를 identity로 한 번 내보낸다.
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

        # /map은 일반적인 map server와 맞추기 위해 transient_local QoS로 퍼블리시한다.
        map_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(OccupancyGrid, '/map', map_qos)

        # 정적 맵이지만 1Hz로 반복 송신해서 늦게 붙은 구독자도 받을 수 있게 한다.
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
