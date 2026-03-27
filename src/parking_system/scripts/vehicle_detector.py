#!/usr/bin/env python3
"""
vehicle_detector.py - base_link 기준 주차 슬롯 차량 점유 감지

- Depth + CameraInfo 사용
- 좌/우 ROI에서 전방 거리 Xb 기반 점유 판정
- 상태 문자열(left/right/both/none)을 /vehicle_detection 으로 발행
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from cv_bridge import CvBridge


class VehicleDetector(Node):
    def __init__(self):
        super().__init__("vehicle_detector")

        # Topics
        self.declare_parameter("depth_topic", "/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("detection_topic", "/vehicle_detection")
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.detection_topic = str(self.get_parameter("detection_topic").value)

        # Detection params (base_link forward distance)
        self.detect_min_xb = 0.40
        self.detect_max_xb = 1.00
        self.occupancy_ratio = 0.20

        # Ground rejection
        self.enable_height_filter = True
        self.min_object_height_m = -0.05

        # Depth range
        self.valid_depth_min = 0.10
        self.valid_depth_max = 5.0

        # camera_link -> base_link extrinsic
        # CHANGED: values aligned to seame_ros/src/Params/lane_filtering.yaml
        #   cam_x=-0.032, cam_y=-0.01, cam_height=0.27, cam_pitch=0.3735005
        self.cam_tx = -0.032       # CHANGED from 0.07
        self.cam_ty = -0.01        # CHANGED from 0.0 (currently unused in this detector)
        self.cam_tz = 0.27         # CHANGED from 0.2742
        self.cam_pitch = 0.3735005 # CHANGED from 0.421149

        self.left_roi = None
        self.right_roi = None

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.bridge = CvBridge()
        self.last_log_time = self.get_clock().now()

        self.detection_pub = self.create_publisher(String, self.detection_topic, 10)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(Image, self.depth_topic, self.depth_callback, qos)
        self.create_subscription(CameraInfo, self.camera_info_topic, self.caminfo_callback, qos)

        self.get_logger().info("vehicle_detector started")
        self.get_logger().info(f"depth topic: {self.depth_topic}")
        self.get_logger().info(f"camera info topic: {self.camera_info_topic}")
        self.get_logger().info(
            f"camera->base_link: tx={self.cam_tx:.3f}, tz={self.cam_tz:.3f}, pitch={math.degrees(self.cam_pitch):.2f}deg"
        )

    def caminfo_callback(self, msg: CameraInfo):
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]

    def _depth_to_meters(self, depth_image: np.ndarray, encoding: str):
        # Gazebo/RealSense depth commonly comes as 16UC1(mm) or 32FC1(m)
        if depth_image.dtype == np.uint16 or encoding in ("16UC1", "mono16"):
            return depth_image.astype(np.float32) / 1000.0
        if depth_image.dtype == np.float32 or encoding == "32FC1":
            return depth_image.astype(np.float32)
        if depth_image.dtype == np.float64:
            return depth_image.astype(np.float32)
        return None

    def roi_depth_to_base_xz(self, depth_m: np.ndarray, roi):
        x0, y0, x1, y1 = roi
        patch = depth_m[y0:y1, x0:x1]

        valid = np.isfinite(patch) & (patch >= self.valid_depth_min) & (patch <= self.valid_depth_max)
        if not np.any(valid):
            return None, None, valid

        u = np.arange(x0, x1, dtype=np.float32)
        v = np.arange(y0, y1, dtype=np.float32)
        uu, vv = np.meshgrid(u, v)

        d = patch
        yc = ((vv - self.cy) / self.fy) * d

        cos_t = math.cos(self.cam_pitch)
        sin_t = math.sin(self.cam_pitch)

        # optical -> camera_link -> base_link (Xb forward, Zb up)
        xb = (cos_t * d) - (sin_t * yc) + self.cam_tx
        zb = (-sin_t * d) - (cos_t * yc) + self.cam_tz

        return xb, zb, valid

    def check_occupied_base(self, depth_m: np.ndarray, roi):
        xb, zb, valid = self.roi_depth_to_base_xz(depth_m, roi)
        info = {"median_xb": None, "close_ratio": 0.0}
        if xb is None:
            return False, info

        valid_xb = xb[valid]
        valid_zb = zb[valid]
        if valid_xb.size == 0:
            return False, info

        info["median_xb"] = float(np.median(valid_xb))

        close_mask = (valid_xb >= self.detect_min_xb) & (valid_xb <= self.detect_max_xb)
        if self.enable_height_filter:
            close_mask &= valid_zb > self.min_object_height_m

        close_ratio = float(np.sum(close_mask)) / float(valid_xb.size)
        info["close_ratio"] = close_ratio

        return close_ratio >= self.occupancy_ratio, info

    def depth_callback(self, msg: Image):
        if self.fx is None:
            return

        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, "passthrough")
            depth_m = self._depth_to_meters(depth_image, msg.encoding)
            if depth_m is None:
                self.get_logger().warn(f"Unsupported depth encoding/dtype: {msg.encoding}/{depth_image.dtype}")
                return

            if self.left_roi is None:
                h, w = depth_m.shape
                self.left_roi = [int(w * 0.00), int(h * 0.50), int(w * 0.28), int(h)]
                self.right_roi = [int(w * 0.72), int(h * 0.50), int(w), int(h)]
                self.get_logger().info(f"ROI left={self.left_roi}, right={self.right_roi}, size={w}x{h}")

            left_occupied, left_info = self.check_occupied_base(depth_m, self.left_roi)
            right_occupied, right_info = self.check_occupied_base(depth_m, self.right_roi)

            if left_occupied and right_occupied:
                status = "both"
            elif right_occupied:
                status = "right"
            elif left_occupied:
                status = "left"
            else:
                status = "none"

            out = String()
            out.data = status
            self.detection_pub.publish(out)

            now = self.get_clock().now()
            if (now - self.last_log_time).nanoseconds >= 1_000_000_000:
                ldist = left_info["median_xb"]
                rdist = right_info["median_xb"]
                ldist_str = f"{ldist:.2f}m" if ldist is not None else "None"
                rdist_str = f"{rdist:.2f}m" if rdist is not None else "None"
                self.get_logger().info(
                    f"left={left_occupied}({ldist_str}, conf={left_info['close_ratio']:.2f}) "
                    f"right={right_occupied}({rdist_str}, conf={right_info['close_ratio']:.2f}) "
                    f"status={status}"
                )
                self.last_log_time = now

        except Exception as exc:
            self.get_logger().error(f"depth callback error: {exc}")


def main():
    rclpy.init()
    node = VehicleDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
