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
        self.declare_parameter("detection_detail_topic", "/vehicle_detection/detail")
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.detection_topic = str(self.get_parameter("detection_topic").value)
        self.detection_detail_topic = str(self.get_parameter("detection_detail_topic").value)

        # Detection params (base_link forward distance)
        self.declare_parameter("detect_min_xb", 0.40)
        self.declare_parameter("detect_max_xb", 1.00)
        self.declare_parameter("occupancy_ratio", 0.20)
        self.detect_min_xb = float(self.get_parameter("detect_min_xb").value)
        self.detect_max_xb = float(self.get_parameter("detect_max_xb").value)
        self.occupancy_ratio = float(self.get_parameter("occupancy_ratio").value)

        # Ground rejection
        self.declare_parameter("enable_height_filter", True)
        self.declare_parameter("min_object_height_m", -0.05)
        self.declare_parameter("enable_adaptive_ground_filter", True)
        self.declare_parameter("ground_percentile", 25.0)
        self.declare_parameter("ground_margin_m", 0.05)
        self.enable_height_filter = bool(self.get_parameter("enable_height_filter").value)
        self.min_object_height_m = float(self.get_parameter("min_object_height_m").value)
        self.enable_adaptive_ground_filter = bool(self.get_parameter("enable_adaptive_ground_filter").value)
        self.ground_percentile = float(self.get_parameter("ground_percentile").value)
        self.ground_margin_m = float(self.get_parameter("ground_margin_m").value)

        # Depth range
        self.declare_parameter("valid_depth_min", 0.10)
        self.declare_parameter("valid_depth_max", 5.0)
        self.valid_depth_min = float(self.get_parameter("valid_depth_min").value)
        self.valid_depth_max = float(self.get_parameter("valid_depth_max").value)

        # camera_link -> base_link extrinsic
        # defaults aligned to real-car parking detector calibration
        self.declare_parameter("cam_tx", -0.032)
        self.declare_parameter("cam_ty", -0.01)
        self.declare_parameter("cam_tz", 0.195)
        self.declare_parameter("cam_pitch", 0.3735005)
        self.cam_tx = float(self.get_parameter("cam_tx").value)
        self.cam_ty = float(self.get_parameter("cam_ty").value)
        self.cam_tz = float(self.get_parameter("cam_tz").value)
        self.cam_pitch = float(self.get_parameter("cam_pitch").value)

        # ROI ratios (0.0 ~ 1.0)
        self.declare_parameter("roi_y_min_ratio", 0.50)
        self.declare_parameter("roi_y_max_ratio", 1.00)
        self.declare_parameter("left_roi_x_min_ratio", 0.00)
        self.declare_parameter("left_roi_x_max_ratio", 0.28)
        self.declare_parameter("right_roi_x_min_ratio", 0.72)
        self.declare_parameter("right_roi_x_max_ratio", 1.00)
        self.roi_y_min_ratio = float(self.get_parameter("roi_y_min_ratio").value)
        self.roi_y_max_ratio = float(self.get_parameter("roi_y_max_ratio").value)
        self.left_roi_x_min_ratio = float(self.get_parameter("left_roi_x_min_ratio").value)
        self.left_roi_x_max_ratio = float(self.get_parameter("left_roi_x_max_ratio").value)
        self.right_roi_x_min_ratio = float(self.get_parameter("right_roi_x_min_ratio").value)
        self.right_roi_x_max_ratio = float(self.get_parameter("right_roi_x_max_ratio").value)

        self.left_roi = None
        self.right_roi = None

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.bridge = CvBridge()

        self.detection_pub = self.create_publisher(String, self.detection_topic, 10)
        self.detection_detail_pub = self.create_publisher(String, self.detection_detail_topic, 10)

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
        self.get_logger().info(f"detection topic: {self.detection_topic}")
        self.get_logger().info(f"detection detail topic: {self.detection_detail_topic}")
        self.get_logger().info(
            f"camera->base_link: tx={self.cam_tx:.3f}, ty={self.cam_ty:.3f}, "
            f"tz={self.cam_tz:.3f}, pitch={math.degrees(self.cam_pitch):.2f}deg"
        )
        self.get_logger().info(
            f"detect: x=[{self.detect_min_xb:.2f}, {self.detect_max_xb:.2f}] "
            f"occ_ratio>={self.occupancy_ratio:.2f} "
            f"height_filter={self.enable_height_filter} z>{self.min_object_height_m:.2f} "
            f"adaptive_ground={self.enable_adaptive_ground_filter} "
            f"p{self.ground_percentile:.0f}+{self.ground_margin_m:.2f}m"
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

    @staticmethod
    def _clip_ratio(value: float) -> float:
        return max(0.0, min(1.0, value))

    def _build_rois(self, width: int, height: int):
        ly0 = int(height * self._clip_ratio(self.roi_y_min_ratio))
        ly1 = int(height * self._clip_ratio(self.roi_y_max_ratio))
        lx0 = int(width * self._clip_ratio(self.left_roi_x_min_ratio))
        lx1 = int(width * self._clip_ratio(self.left_roi_x_max_ratio))
        rx0 = int(width * self._clip_ratio(self.right_roi_x_min_ratio))
        rx1 = int(width * self._clip_ratio(self.right_roi_x_max_ratio))

        ly0 = max(0, min(height - 1, ly0))
        ly1 = max(ly0 + 1, min(height, ly1))
        lx0 = max(0, min(width - 1, lx0))
        lx1 = max(lx0 + 1, min(width, lx1))
        rx0 = max(0, min(width - 1, rx0))
        rx1 = max(rx0 + 1, min(width, rx1))

        self.left_roi = [lx0, ly0, lx1, ly1]
        self.right_roi = [rx0, ly0, rx1, ly1]

    def check_occupied_base(self, depth_m: np.ndarray, roi):
        xb, zb, valid = self.roi_depth_to_base_xz(depth_m, roi)
        info = {
            "median_xb": None,
            "close_ratio": 0.0,
            "range_ratio": 0.0,
            "z_threshold": None,
        }
        if xb is None:
            return False, info

        valid_xb = xb[valid]
        valid_zb = zb[valid]
        if valid_xb.size == 0:
            return False, info

        info["median_xb"] = float(np.median(valid_xb))

        close_mask = (valid_xb >= self.detect_min_xb) & (valid_xb <= self.detect_max_xb)
        info["range_ratio"] = float(np.sum(close_mask)) / float(valid_xb.size)
        if self.enable_height_filter:
            z_threshold = self.min_object_height_m

            # Estimate floor level in ROI and raise the height gate above it.
            if self.enable_adaptive_ground_filter:
                in_range = (valid_xb >= self.detect_min_xb) & (valid_xb <= self.detect_max_xb)
                ground_samples = valid_zb[in_range]
                if ground_samples.size < 30:
                    ground_samples = valid_zb

                if ground_samples.size > 0:
                    floor_estimate = float(np.percentile(ground_samples, self.ground_percentile))
                    z_threshold = max(z_threshold, floor_estimate + self.ground_margin_m)

            info["z_threshold"] = z_threshold
            close_mask &= valid_zb > z_threshold

        close_ratio = float(np.sum(close_mask)) / float(valid_xb.size)
        info["close_ratio"] = close_ratio

        return close_ratio >= self.occupancy_ratio, info

    @staticmethod
    def _format_optional_meter(v):
        return f"{v:.2f}m" if v is not None else "None"

    @staticmethod
    def _format_optional_threshold(v):
        return f"{v:.2f}m" if v is not None else "N/A"

    def _build_detail_text(self, status, left_occupied, left_info, right_occupied, right_info):
        ldist_str = self._format_optional_meter(left_info["median_xb"])
        rdist_str = self._format_optional_meter(right_info["median_xb"])
        lz_str = self._format_optional_threshold(left_info["z_threshold"])
        rz_str = self._format_optional_threshold(right_info["z_threshold"])
        return (
            f"left={left_occupied}({ldist_str}, range={left_info['range_ratio']:.2f}, "
            f"conf={left_info['close_ratio']:.2f}, z>{lz_str}) "
            f"right={right_occupied}({rdist_str}, range={right_info['range_ratio']:.2f}, "
            f"conf={right_info['close_ratio']:.2f}, z>{rz_str}) "
            f"status={status}"
        )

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
                self._build_rois(w, h)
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

            detail = String()
            detail.data = self._build_detail_text(
                status=status,
                left_occupied=left_occupied,
                left_info=left_info,
                right_occupied=right_occupied,
                right_info=right_info,
            )
            self.detection_detail_pub.publish(detail)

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
