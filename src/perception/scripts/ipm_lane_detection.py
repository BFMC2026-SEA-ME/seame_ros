#!/usr/bin/env python3
import sys
from dataclasses import dataclass
from typing import List, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2, PointField, Image
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from cv_bridge import CvBridge


# 카메라 이미지 ipm 변환, 차선 마스크 추출 후 포인트 클라우드로 출력. 

@dataclass
class IpmLaneParams:
    lane_width: float = 0.35
    cam_height: float = 0.2742
    cam_pitch: float = 0.421149
    cam_x: float = -0.032
    cam_y: float = 0.0
    cam_z: float = 0.24

    x_min: float = 0.2
    x_max: float = 1.5
    y_min: float = -0.6
    y_max: float = 0.6

    bev_width: int = 240
    bev_height: int = 180

    x_filter_min: float = 0.15
    x_filter_max: float = 1.0

    hsv_s_max: float = 60.0
    hsv_v_min: float = 200.0
    bgr_white_min: int = 150

    downsample_stride: int = 4
    target_points: int = 200
    morph_kernel_size: int = 3


def declare_ipm_lane_params(node: Node) -> IpmLaneParams:
    cfg = IpmLaneParams()

    cfg.lane_width = node.declare_parameter("lane_width", cfg.lane_width).value
    cfg.cam_height = node.declare_parameter("cam_height", cfg.cam_height).value
    cfg.cam_pitch = node.declare_parameter("cam_pitch", cfg.cam_pitch).value
    cfg.cam_x = node.declare_parameter("cam_x", cfg.cam_x).value
    cfg.cam_y = node.declare_parameter("cam_y", cfg.cam_y).value
    cfg.cam_z = node.declare_parameter("cam_z", cfg.cam_z).value

    cfg.x_min = node.declare_parameter("x_min", cfg.x_min).value
    cfg.x_max = node.declare_parameter("x_max", cfg.x_max).value
    cfg.y_min = node.declare_parameter("y_min", cfg.y_min).value
    cfg.y_max = node.declare_parameter("y_max", cfg.y_max).value

    cfg.bev_width = int(node.declare_parameter("bev_width", cfg.bev_width).value)
    cfg.bev_height = int(node.declare_parameter("bev_height", cfg.bev_height).value)

    cfg.x_filter_min = node.declare_parameter("x_filter_min", cfg.x_filter_min).value
    cfg.x_filter_max = node.declare_parameter("x_filter_max", cfg.x_filter_max).value

    cfg.hsv_s_max = node.declare_parameter("hsv_s_max", cfg.hsv_s_max).value
    cfg.hsv_v_min = node.declare_parameter("hsv_v_min", cfg.hsv_v_min).value
    cfg.bgr_white_min = int(node.declare_parameter("bgr_white_min", cfg.bgr_white_min).value)

    cfg.downsample_stride = int(node.declare_parameter("downsample_stride", cfg.downsample_stride).value)
    cfg.target_points = int(node.declare_parameter("target_points", cfg.target_points).value)
    cfg.morph_kernel_size = int(node.declare_parameter("morph_kernel_size", cfg.morph_kernel_size).value)

    return cfg


def _validate_params(cfg: IpmLaneParams) -> Tuple[bool, str]:
    if cfg.bev_width <= 0 or cfg.bev_height <= 0:
        return False, "bev_width and bev_height must be > 0"
    if cfg.x_max <= cfg.x_min:
        return False, "x_max must be > x_min"
    if cfg.y_max <= cfg.y_min:
        return False, "y_max must be > y_min"
    if cfg.downsample_stride < 1:
        return False, "downsample_stride must be >= 1"
    if cfg.target_points < 1:
        return False, "target_points must be >= 1"
    if cfg.morph_kernel_size < 1:
        return False, "morph_kernel_size must be >= 1"
    if cfg.bgr_white_min < 0 or cfg.bgr_white_min > 255:
        return False, "bgr_white_min must be in [0, 255]"
    if (cfg.hsv_s_max < 0.0 or cfg.hsv_s_max > 255.0 or
            cfg.hsv_v_min < 0.0 or cfg.hsv_v_min > 255.0):
        return False, "hsv_s_max/hsv_v_min must be in [0, 255]"
    return True, ""


def update_ipm_lane_params(params: List, cfg: IpmLaneParams) -> Tuple[bool, IpmLaneParams, bool, bool, bool, str]:
    geometry_dirty = False
    mask_dirty = False
    sampler_dirty = False

    next_cfg = IpmLaneParams(**cfg.__dict__)

    for p in params:
        name = p.name
        value = p.value

        if name == "lane_width":
            next_cfg.lane_width = float(value)
        elif name == "cam_height":
            next_cfg.cam_height = float(value)
            geometry_dirty = True
        elif name == "cam_pitch":
            next_cfg.cam_pitch = float(value)
            geometry_dirty = True
        elif name == "cam_x":
            next_cfg.cam_x = float(value)
            sampler_dirty = True
        elif name == "cam_y":
            next_cfg.cam_y = float(value)
        elif name == "cam_z":
            next_cfg.cam_z = float(value)
        elif name == "x_min":
            next_cfg.x_min = float(value)
            geometry_dirty = True
        elif name == "x_max":
            next_cfg.x_max = float(value)
            geometry_dirty = True
        elif name == "y_min":
            next_cfg.y_min = float(value)
            geometry_dirty = True
        elif name == "y_max":
            next_cfg.y_max = float(value)
            geometry_dirty = True
        elif name == "bev_width":
            next_cfg.bev_width = int(value)
            geometry_dirty = True
        elif name == "bev_height":
            next_cfg.bev_height = int(value)
            geometry_dirty = True
        elif name == "x_filter_min":
            next_cfg.x_filter_min = float(value)
            sampler_dirty = True
        elif name == "x_filter_max":
            next_cfg.x_filter_max = float(value)
            sampler_dirty = True
        elif name == "hsv_s_max":
            next_cfg.hsv_s_max = float(value)
            mask_dirty = True
        elif name == "hsv_v_min":
            next_cfg.hsv_v_min = float(value)
            mask_dirty = True
        elif name == "bgr_white_min":
            next_cfg.bgr_white_min = int(value)
            mask_dirty = True
        elif name == "downsample_stride":
            next_cfg.downsample_stride = int(value)
            sampler_dirty = True
        elif name == "target_points":
            next_cfg.target_points = int(value)
            sampler_dirty = True
        elif name == "morph_kernel_size":
            next_cfg.morph_kernel_size = int(value)
            mask_dirty = True

    ok, reason = _validate_params(next_cfg)
    return ok, next_cfg, geometry_dirty, mask_dirty, sampler_dirty, reason


class IpmGeometry:
    def __init__(self) -> None:
        self._fx = 0.0
        self._fy = 0.0
        self._cx = 0.0
        self._cy = 0.0
        self._camera_ready = False

        self._cam_height = 0.0
        self._cam_pitch = 0.0
        self._x_min = 0.0
        self._x_max = 0.0
        self._y_min = 0.0
        self._y_max = 0.0
        self._bev_width = 0
        self._bev_height = 0

        self._scale_x = 0.0
        self._scale_y = 0.0
        self._lut_x = np.array([], dtype=np.float32)
        self._lut_y = np.array([], dtype=np.float32)
        self._H = None

    def set_params(self, cfg: IpmLaneParams) -> None:
        self._cam_height = cfg.cam_height
        self._cam_pitch = cfg.cam_pitch
        self._x_min = cfg.x_min
        self._x_max = cfg.x_max
        self._y_min = cfg.y_min
        self._y_max = cfg.y_max
        self._bev_width = int(cfg.bev_width)
        self._bev_height = int(cfg.bev_height)

        self._update_bev_scale()
        if self._camera_ready:
            self._compute_homography()

    def set_camera(self, fx: float, fy: float, cx: float, cy: float) -> bool:
        self._fx = fx
        self._fy = fy
        self._cx = cx
        self._cy = cy
        self._camera_ready = True
        return self._compute_homography()

    def ready(self) -> bool:
        return self._H is not None

    def homography(self):
        return self._H

    def lut_x(self) -> np.ndarray:
        return self._lut_x

    def lut_y(self) -> np.ndarray:
        return self._lut_y

    def bev_width(self) -> int:
        return self._bev_width

    def bev_height(self) -> int:
        return self._bev_height

    def _update_bev_scale(self) -> None:
        if self._bev_width <= 0 or self._bev_height <= 0:
            self._lut_x = np.array([], dtype=np.float32)
            self._lut_y = np.array([], dtype=np.float32)
            return

        self._scale_x = (self._x_min - self._x_max) / float(self._bev_height)
        self._scale_y = (self._y_min - self._y_max) / float(self._bev_width)

        rows = np.arange(self._bev_height, dtype=np.float32)
        cols = np.arange(self._bev_width, dtype=np.float32)
        self._lut_x = (self._x_max + rows * self._scale_x).astype(np.float32)
        self._lut_y = (self._y_max + cols * self._scale_y).astype(np.float32)

    def _compute_homography(self) -> bool:
        if not self._camera_ready or self._bev_width <= 0 or self._bev_height <= 0:
            self._H = None
            return False

        src_ground = [
            (self._x_max, self._y_max, 0.0),
            (self._x_max, self._y_min, 0.0),
            (self._x_min, self._y_max, 0.0),
            (self._x_min, self._y_min, 0.0),
        ]

        pixel_coords = []
        theta = self._cam_pitch
        cos_t = np.cos(theta)
        sin_t = np.sin(theta)

        for p in src_ground:
            dx = p[0]
            dy = p[1]
            dz = p[2] - self._cam_height

            rot_x = dx * cos_t - dz * sin_t
            rot_y = dy
            rot_z = dx * sin_t + dz * cos_t

            opt_x = -rot_y
            opt_y = -rot_z
            opt_z = rot_x
            if opt_z <= 0.01:
                self._H = None
                return False

            u = float(self._fx * (opt_x / opt_z) + self._cx)
            v = float(self._fy * (opt_y / opt_z) + self._cy)
            pixel_coords.append([u, v])

        if len(pixel_coords) != 4:
            self._H = None
            return False

        src_pts = np.array(pixel_coords, dtype=np.float32)
        dst_pts = np.array([
            [0.0, 0.0],
            [float(self._bev_width), 0.0],
            [0.0, float(self._bev_height)],
            [float(self._bev_width), float(self._bev_height)],
        ], dtype=np.float32)

        self._H = cv2.getPerspectiveTransform(src_pts, dst_pts)
        return self._H is not None


class LaneMaskExtractor:
    def __init__(self) -> None:
        self._hsv_s_max = 60.0
        self._hsv_v_min = 200.0
        self._bgr_white_min = 200
        self._kernel_size = 3
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (self._kernel_size, self._kernel_size))
        self._mask = None

    def set_params(self, cfg: IpmLaneParams) -> None:
        self._hsv_s_max = cfg.hsv_s_max
        self._hsv_v_min = cfg.hsv_v_min
        self._bgr_white_min = int(cfg.bgr_white_min)
        self._kernel_size = max(1, int(cfg.morph_kernel_size))
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (self._kernel_size, self._kernel_size))

    def extract(self, bev: np.ndarray) -> np.ndarray:
        if bev is None or bev.size == 0:
            self._mask = None
            return None

        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
        mask_hsv = cv2.inRange(
            hsv,
            (0, 0, self._hsv_v_min),
            (180, self._hsv_s_max, 255),
        )
        mask_bgr = cv2.inRange(
            bev,
            (self._bgr_white_min, self._bgr_white_min, self._bgr_white_min),
            (255, 255, 255),
        )
        mask = cv2.bitwise_and(mask_hsv, mask_bgr)

        if self._kernel is not None and self._kernel_size > 0:
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)

        self._mask = mask
        return mask

    def mask(self) -> np.ndarray:
        return self._mask


class LanePointSampler:
    def __init__(self) -> None:
        self._base_stride = 4
        self._target_points = 200
        self._adaptive_stride = 4
        self._x_filter_min = 0.15
        self._x_filter_max = 1.0
        self._cam_x = 0.07

    def set_params(self, cfg: IpmLaneParams) -> None:
        self._base_stride = max(1, int(cfg.downsample_stride))
        self._target_points = max(1, int(cfg.target_points))
        self._adaptive_stride = self._base_stride
        self._x_filter_min = cfg.x_filter_min
        self._x_filter_max = cfg.x_filter_max
        self._cam_x = cfg.cam_x

    def adaptive_stride(self) -> int:
        return self._adaptive_stride

    def sample(self, mask: np.ndarray, geom: IpmGeometry) -> np.ndarray:
        if mask is None or mask.size == 0:
            return np.empty((0, 3), dtype=np.float32)

        height, width = mask.shape[:2]
        lut_x = geom.lut_x()
        lut_y = geom.lut_y()
        if lut_x.shape[0] != height or lut_y.shape[0] != width:
            return np.empty((0, 3), dtype=np.float32)

        rows, cols = np.nonzero(mask)
        if rows.size == 0:
            return np.empty((0, 3), dtype=np.float32)

        base_x = lut_x[rows] + self._cam_x
        valid = (base_x >= self._x_filter_min) & (base_x <= self._x_filter_max)
        if not np.any(valid):
            return np.empty((0, 3), dtype=np.float32)

        rows = rows[valid]
        cols = cols[valid]
        base_x = base_x[valid]

        seen = rows.size
        stride = max(1, int(self._adaptive_stride))
        keep = (np.arange(seen) % stride) == 0

        rows = rows[keep]
        cols = cols[keep]
        base_x = base_x[keep]

        real_y = lut_y[cols]
        zeros = np.zeros_like(base_x, dtype=np.float32)
        points = np.column_stack((base_x.astype(np.float32), real_y.astype(np.float32), zeros))

        if seen > 0:
            self._adaptive_stride = max(self._base_stride, int(seen / self._target_points))
            if self._adaptive_stride < 1:
                self._adaptive_stride = 1

        return points


class IpmLaneDetectionCompressedPy(Node):
    def __init__(self) -> None:
        super().__init__("ipm_lane_detection_compressed_py")

        self.params = declare_ipm_lane_params(self)
        self.geometry = IpmGeometry()
        self.mask_extractor = LaneMaskExtractor()
        self.sampler = LanePointSampler()

        self.geometry.set_params(self.params)
        self.mask_extractor.set_params(self.params)
        self.sampler.set_params(self.params)

        self._setup_param_callback()

        qos_sensor = QoSProfile(depth=10)
        qos_sensor.reliability = ReliabilityPolicy.BEST_EFFORT
        qos_sensor.history = HistoryPolicy.KEEP_LAST

        self.sub_info = self.create_subscription(
            CameraInfo,
            "/d455f/d455f/color/camera_info",
            self._cb_cam_info,
            qos_sensor,
        )
        self.sub_image = self.create_subscription(
            CompressedImage,
            "/d455f/d455f/color/image_raw/compressed",
            self._cb_image,
            qos_sensor,
        )

        self.pub_lane_base = self.create_publisher(PointCloud2, "/lane_points_base", 10)
        self.pub_debug_bev = self.create_publisher(Image, "/debug/bev_image", 10)

        self._camera_info_received = False
        self._bridge = CvBridge()

        self._pc_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        self.get_logger().info("IPM Node Started (Compressed Mode: High FPS). Reusable pipeline enabled.")

    def _setup_param_callback(self) -> None:
        def _on_params(params):
            ok, next_cfg, geometry_dirty, mask_dirty, sampler_dirty, reason = update_ipm_lane_params(params, self.params)
            result = SetParametersResult()
            if not ok:
                result.successful = False
                result.reason = reason
                return result

            self.params = next_cfg
            if geometry_dirty:
                self.geometry.set_params(self.params)
            if mask_dirty:
                self.mask_extractor.set_params(self.params)
            if sampler_dirty:
                self.sampler.set_params(self.params)

            result.successful = True
            return result

        self.add_on_set_parameters_callback(_on_params)

    def _cb_cam_info(self, msg: CameraInfo) -> None:
        if self._camera_info_received:
            return

        fx = msg.k[0]
        fy = msg.k[4]
        cx = msg.k[2]
        cy = msg.k[5]
        self._camera_info_received = True

        if not self.geometry.set_camera(fx, fy, cx, cy):
            self.get_logger().warn("Failed to compute homography from camera info.")

    def _cb_image(self, msg: CompressedImage) -> None:
        if not self.geometry.ready():
            return
        if not msg.data:
            return

        try:
            np_arr = np.frombuffer(msg.data, dtype=np.uint8)
            raw_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        except Exception as exc:
            self.get_logger().error(f"cv2.imdecode error: {exc}")
            return

        if raw_img is None or raw_img.size == 0:
            return

        bev_img = cv2.warpPerspective(
            raw_img,
            self.geometry.homography(),
            (self.geometry.bev_width(), self.geometry.bev_height()),
            flags=cv2.INTER_NEAREST,
        )
        # self.pub_debug_bev.publish(self._bridge.cv2_to_imgmsg(bev_img, encoding="bgr8"))

        mask = self.mask_extractor.extract(bev_img)
        points = self.sampler.sample(mask, self.geometry)

        if mask is not None:
            masked_bev = cv2.bitwise_and(bev_img, bev_img, mask=mask)
            self.pub_debug_bev.publish(self._bridge.cv2_to_imgmsg(masked_bev, encoding="bgr8"))

        if points.size == 0:
            return

        pc_msg = self._create_pointcloud2(points, msg.header.stamp, "base_link")
        self.pub_lane_base.publish(pc_msg)

    def _create_pointcloud2(self, points: np.ndarray, stamp, frame_id: str) -> PointCloud2:
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id

        msg.height = 1
        msg.width = int(points.shape[0])
        msg.is_bigendian = False
        msg.is_dense = True
        msg.fields = self._pc_fields
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.data = points.astype(np.float32, copy=False).tobytes()
        return msg


def _has_params_file_arg(argv: List[str]) -> bool:
    for arg in argv:
        if arg == "--params-file":
            return True
        if arg.startswith("--params-file="):
            return True
    return False


def main(args=None) -> None:
    argv = sys.argv if args is None else args
    if not _has_params_file_arg(argv):
        param_path = None
        for pkg in ("perception",):
            try:
                share_dir = get_package_share_directory(pkg)
            except Exception:
                continue
            candidate = Path(share_dir) / "config" / "lane_filtering.yaml"
            if candidate.exists():
                param_path = str(candidate)
                break
        if not param_path:
            # fallback to repo src/Params when running from source
            repo_root = Path(__file__).resolve().parents[3]
            candidate = repo_root / "src" / "Params" / "lane_filtering.yaml"
            if candidate.exists():
                param_path = str(candidate)
        if param_path:
            argv = list(argv) + ["--ros-args", "--params-file", param_path]

    rclpy.init(args=argv)
    node = IpmLaneDetectionCompressedPy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
