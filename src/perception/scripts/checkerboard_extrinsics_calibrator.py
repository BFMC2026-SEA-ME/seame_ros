#!/usr/bin/env python3
import math
import os
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


@dataclass
class PoseEstimate:
    cam_height_m: float
    cam_pitch_rad: float
    cam_pitch_deg: float
    plane_normal_cam: np.ndarray
    rvec: np.ndarray
    tvec: np.ndarray
    reprojection_rmse_px: float
    solver_name: str
    camera_model_name: str


@dataclass
class DetectionCandidate:
    corners: np.ndarray
    pattern_size: Tuple[int, int]
    method: str
    aspect_score: float


class CheckerboardExtrinsicsCalibrator(Node):
    def __init__(self) -> None:
        super().__init__("checkerboard_extrinsics_calibrator")

        self.image_topic = self.declare_parameter(
            "image_topic", "/d455f/d455f/color/image_raw").value
        self.camera_info_topic = self.declare_parameter(
            "camera_info_topic", "/d455f/d455f/color/camera_info").value
        self.board_cols = int(self.declare_parameter("board_cols", 8).value)
        self.board_rows = int(self.declare_parameter("board_rows", 6).value)
        self.square_size_m = float(self.declare_parameter("square_size_m", 0.02445).value)
        self.frames_to_average = max(1, int(self.declare_parameter("frames_to_average", 20).value))
        self.log_every_n = max(1, int(self.declare_parameter("log_every_n", 10).value))
        self.process_every_n_frames = max(
            1, int(self.declare_parameter("process_every_n_frames", 3).value)
        )
        self.detection_scale = float(self.declare_parameter("detection_scale", 0.5).value)
        self.roi_y_min_ratio = float(self.declare_parameter("roi_y_min_ratio", 0.45).value)
        self.enable_full_frame_fallback = bool(
            self.declare_parameter("enable_full_frame_fallback", True).value)
        self.full_frame_search_every_n = max(
            1, int(self.declare_parameter("full_frame_search_every_n", 2).value)
        )
        self.heavy_search_every_n = max(
            1, int(self.declare_parameter("heavy_search_every_n", 10).value)
        )
        self.display_debug = bool(self.declare_parameter("display_debug", True).value)
        self.draw_pose_axes = bool(self.declare_parameter("draw_pose_axes", False).value)
        self.axis_length_m = float(self.declare_parameter("axis_length_m", 0.05).value)
        self.axis_thickness = max(1, int(self.declare_parameter("axis_thickness", 1).value))
        self.auto_scale_camera_matrix_to_image = bool(
            self.declare_parameter("auto_scale_camera_matrix_to_image", True).value)
        self.try_projection_matrix_model = bool(
            self.declare_parameter("try_projection_matrix_model", True).value)
        self.use_find_chessboard_sb = bool(
            self.declare_parameter("use_find_chessboard_sb", True).value)
        self.allow_transposed_pattern = bool(
            self.declare_parameter("allow_transposed_pattern", False).value)
        self.known_cam_height_m = float(self.declare_parameter("known_cam_height_m", 0.0).value)

        self.pattern_size = (self.board_cols, self.board_rows)
        self.object_points_by_pattern: Dict[Tuple[int, int], np.ndarray] = {
            self.pattern_size: self._build_object_points(
                self.board_cols, self.board_rows, self.square_size_m)
        }
        self.transposed_pattern_size = (self.board_rows, self.board_cols)
        if self.transposed_pattern_size != self.pattern_size:
            self.object_points_by_pattern[self.transposed_pattern_size] = self._build_object_points(
                self.board_rows, self.board_cols, self.square_size_m)

        self.bridge = CvBridge()
        self.window_name = "checkerboard_extrinsics_calibrator"
        self.camera_matrix: Optional[np.ndarray] = None
        self.projection_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None
        self.camera_info_width = 0
        self.camera_info_height = 0
        self.logged_camera_info_mismatch = False
        self.samples: Deque[PoseEstimate] = deque(maxlen=self.frames_to_average)
        self.detection_count = 0
        self.image_count = 0
        self.no_detection_count = 0
        self.processed_frame_count = 0
        self.gui_available = self.display_debug
        self.detected_pattern_size = self.pattern_size
        self.detected_method = "none"
        self.logged_transposed_pattern = False

        qos_sensor = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.sub_info = self.create_subscription(
            CameraInfo, self.camera_info_topic, self.cb_camera_info, qos_sensor)
        self.sub_image = self.create_subscription(
            Image, self.image_topic, self.cb_image, qos_sensor)

        if self.square_size_m <= 0.0:
            self.get_logger().error(
                "square_size_m must be > 0 and must match the real checkerboard spacing in meters.")
        else:
            self.get_logger().info(
                f"Checkerboard calibrator started: topic={self.image_topic}, "
                f"camera_info={self.camera_info_topic}, pattern(inner_corners)="
                f"{self.board_cols}x{self.board_rows}, "
                f"square_size_m={self.square_size_m:.4f}, "
                f"process_every_n_frames={self.process_every_n_frames}, "
                f"detection_scale={self.detection_scale:.2f}, "
                f"roi_y_min_ratio={self.roi_y_min_ratio:.2f}, "
                f"full_frame_fallback={self.enable_full_frame_fallback}, "
                f"draw_pose_axes={self.draw_pose_axes}, "
                f"auto_scale_camera_matrix={self.auto_scale_camera_matrix_to_image}, "
                f"try_projection_matrix_model={self.try_projection_matrix_model}")

        if self.display_debug and not os.environ.get("DISPLAY"):
            self.gui_available = False
            self.get_logger().warn(
                "DISPLAY is not set. Debug window is disabled; calibration will continue in headless mode.")

        self.get_logger().info(
            "Lay the checkerboard flat on the ground. "
            "The script estimates camera height and downward pitch from the board plane.")
        self.get_logger().info(
            "board_cols means horizontal inner corners across the image. "
            "board_rows means vertical inner corners down the image.")
        self._log_board_geometry()

    @staticmethod
    def _build_object_points(cols: int, rows: int, square_size_m: float) -> np.ndarray:
        obj = np.zeros((rows * cols, 3), dtype=np.float32)
        grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
        obj[:, :2] = grid.astype(np.float32) * square_size_m
        return obj

    def _log_board_geometry(self) -> None:
        inner_span_x_m = max(0, self.board_cols - 1) * self.square_size_m
        inner_span_y_m = max(0, self.board_rows - 1) * self.square_size_m
        self.get_logger().info(
            "Configured checkerboard inner-corner span: "
            f"width={(inner_span_x_m * 100.0):.1f} cm, "
            f"height={(inner_span_y_m * 100.0):.1f} cm.")
        self.get_logger().info(
            "Height/translation scale is proportional to square_size_m. "
            "If the measured camera height is higher than the estimate, increase square_size_m "
            "by the same ratio.")
        if self.known_cam_height_m > 0.0:
            self.get_logger().info(
                f"known_cam_height_m={self.known_cam_height_m:.4f} m. "
                "The node will print a corrected square_size_m suggestion from the observed height.")
        if self.allow_transposed_pattern:
            self.get_logger().warn(
                "allow_transposed_pattern is enabled. "
                "For accurate calibration, set board_cols/board_rows to the real inner-corner order "
                "and disable this fallback once the layout is confirmed.")

    def cb_camera_info(self, msg: CameraInfo) -> None:
        if self.camera_matrix is not None:
            return

        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.projection_matrix = np.array(msg.p, dtype=np.float64).reshape(3, 4)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.camera_info_width = int(msg.width)
        self.camera_info_height = int(msg.height)

        self.get_logger().info(
            "Received camera_info. "
            f"fx={self.camera_matrix[0, 0]:.3f}, fy={self.camera_matrix[1, 1]:.3f}, "
            f"cx={self.camera_matrix[0, 2]:.3f}, cy={self.camera_matrix[1, 2]:.3f}, "
            f"Pfx={self.projection_matrix[0, 0]:.3f}, Pfy={self.projection_matrix[1, 1]:.3f}, "
            f"Pcx={self.projection_matrix[0, 2]:.3f}, Pcy={self.projection_matrix[1, 2]:.3f}, "
            f"size={self.camera_info_width}x{self.camera_info_height}, "
            f"dist_coeffs={self.dist_coeffs.tolist()}")
        if self.sub_info is not None:
            self.destroy_subscription(self.sub_info)
            self.sub_info = None

    def cb_image(self, msg: Image) -> None:
        self.image_count += 1
        if self.camera_matrix is None or self.dist_coeffs is None:
            return
        if self.square_size_m <= 0.0:
            return
        if self.image_count % self.process_every_n_frames != 0:
            return

        bgr = self._msg_to_bgr(msg)
        if bgr is None or bgr.size == 0:
            return

        self.processed_frame_count += 1
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found, corners, pattern_size, method = self._find_checkerboard(gray)
        debug = bgr.copy() if self.gui_available else None

        if found and corners is not None:
            self.no_detection_count = 0
            self.detected_pattern_size = pattern_size
            self.detected_method = method
            if pattern_size != self.pattern_size and not self.logged_transposed_pattern:
                self.logged_transposed_pattern = True
                self.get_logger().warn(
                    "Checkerboard was detected after swapping board_cols and board_rows. "
                    f"configured={self.pattern_size[0]}x{self.pattern_size[1]}, "
                    f"detected={pattern_size[0]}x{pattern_size[1]}. "
                    "Update the parameters if the swapped order is the real board layout.")
            estimate = self._solve_pose(
                self.object_points_by_pattern[pattern_size],
                corners,
                gray.shape[1],
                gray.shape[0],
            )
            if estimate is not None:
                self.samples.append(estimate)
                self.detection_count += 1

                if debug is not None:
                    cv2.drawChessboardCorners(debug, pattern_size, corners, found)
                    if self.draw_pose_axes:
                        axis_len = max(self.axis_length_m, self.square_size_m * 2.0)
                        cv2.drawFrameAxes(
                            debug,
                            self._camera_model_for_estimate(estimate, gray.shape[1], gray.shape[0])[0],
                            self._camera_model_for_estimate(estimate, gray.shape[1], gray.shape[0])[1],
                            estimate.rvec,
                            estimate.tvec.reshape(3, 1),
                            axis_len,
                            self.axis_thickness,
                        )
                    self._annotate_debug(debug, estimate)

                if self.detection_count == 1 or self.detection_count % self.log_every_n == 0:
                    self._log_summary(estimate)
        else:
            self.no_detection_count += 1

        if debug is not None and not found:
            cv2.putText(
                debug,
                "Checkerboard not found",
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.9,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )

        if self.no_detection_count > 0 and self.no_detection_count % self.log_every_n == 0:
            self.get_logger().warn(
                "Checkerboard detection failed repeatedly. "
                f"Current pattern(inner corners)={self.pattern_size[0]}x{self.pattern_size[1]}. "
                "board_cols/board_rows must be the number of inner corners, not the number of squares.")

        if debug is not None:
            try:
                cv2.imshow(self.window_name, debug)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    self.get_logger().info("Exit requested from debug window.")
                    rclpy.shutdown()
            except cv2.error as exc:
                self.gui_available = False
                self.get_logger().warn(
                    f"OpenCV GUI is unavailable ({exc}). "
                    "Continuing without the debug window. "
                    "You can also set display_debug:=false.")

    def _msg_to_bgr(self, msg: Image) -> Optional[np.ndarray]:
        try:
            cv_ptr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as exc:  # pragma: no cover - runtime ROS bridge path
            self.get_logger().error(f"cv_bridge conversion failed: {exc}")
            return None

        if msg.encoding == "bgr8":
            return cv_ptr
        if msg.encoding == "rgb8":
            return cv2.cvtColor(cv_ptr, cv2.COLOR_RGB2BGR)

        try:
            return self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # pragma: no cover - runtime ROS bridge path
            self.get_logger().error(f"Fallback BGR conversion failed: {exc}")
            return None

    def _find_checkerboard(
        self, gray: np.ndarray
    ) -> Tuple[bool, Optional[np.ndarray], Tuple[int, int], str]:
        run_heavy_search = self._should_run_heavy_search()
        candidates: List[DetectionCandidate] = []

        for region_gray, roi_offset, region_name in self._search_regions(gray):
            search_variants = self._gray_variants(region_gray)
            region_candidates_before = len(candidates)
            for pattern_size in self._pattern_sizes_to_try():
                for scale, gray_variant, variant_name, heavy_variant in search_variants:
                    if heavy_variant and not run_heavy_search:
                        continue

                    found, corners, method = self._run_chessboard_detector(
                        gray_variant, pattern_size, heavy_search=heavy_variant
                    )
                    if not found or corners is None:
                        continue

                    corners = corners.astype(np.float32)
                    if not math.isclose(scale, 1.0):
                        corners /= float(scale)
                    corners[:, 0, 0] += float(roi_offset[0])
                    corners[:, 0, 1] += float(roi_offset[1])

                    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
                    cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)
                    candidates.append(
                        DetectionCandidate(
                            corners=corners,
                            pattern_size=pattern_size,
                            method=f"{method}/{variant_name}/{region_name}",
                            aspect_score=self._pattern_aspect_score(corners, pattern_size),
                        )
                    )
                    break

            if len(candidates) > region_candidates_before:
                break

        if not candidates:
            return False, None, self.pattern_size, "none"

        best_candidate = min(
            candidates,
            key=lambda candidate: (
                candidate.aspect_score,
                candidate.pattern_size != self.pattern_size,
            ),
        )
        return True, best_candidate.corners, best_candidate.pattern_size, best_candidate.method

    def _pattern_sizes_to_try(self) -> List[Tuple[int, int]]:
        pattern_sizes = [self.pattern_size]
        if self.allow_transposed_pattern and self.transposed_pattern_size != self.pattern_size:
            pattern_sizes.append(self.transposed_pattern_size)
        return pattern_sizes

    def _build_detection_roi(self, gray: np.ndarray) -> Tuple[np.ndarray, Tuple[int, int]]:
        if self.roi_y_min_ratio <= 0.0:
            return gray, (0, 0)
        height = gray.shape[0]
        y_min = int(round(height * self.roi_y_min_ratio))
        y_min = max(0, min(height - 1, y_min))
        return gray[y_min:, :], (0, y_min)

    def _search_regions(self, gray: np.ndarray) -> List[Tuple[np.ndarray, Tuple[int, int], str]]:
        regions: List[Tuple[np.ndarray, Tuple[int, int], str]] = []

        roi_gray, roi_offset = self._build_detection_roi(gray)
        regions.append((roi_gray, roi_offset, "roi"))

        should_try_full_frame = (
            self.enable_full_frame_fallback
            and roi_offset != (0, 0)
            and (
                self.no_detection_count > 0
                or self.processed_frame_count % self.full_frame_search_every_n == 0
            )
        )
        if should_try_full_frame:
            regions.append((gray, (0, 0), "full"))

        return regions

    def _gray_variants(self, gray: np.ndarray) -> List[Tuple[float, np.ndarray, str, bool]]:
        base_scale = self.detection_scale if 0.05 <= self.detection_scale <= 1.0 else 1.0
        scales_to_try: List[float] = [base_scale]
        if not math.isclose(base_scale, 1.0):
            scales_to_try.append(1.0)

        variants: List[Tuple[float, np.ndarray, str, bool]] = []
        for scale in scales_to_try:
            scaled_gray = gray
            if not math.isclose(scale, 1.0):
                scaled_gray = cv2.resize(
                    gray,
                    None,
                    fx=scale,
                    fy=scale,
                    interpolation=self._resize_interp(scale),
                )

            variants.append((scale, scaled_gray, f"gray@{scale:.2f}", False))

            blurred = cv2.GaussianBlur(scaled_gray, (5, 5), 0)
            variants.append((scale, blurred, f"blur@{scale:.2f}", False))

            equalized = cv2.equalizeHist(scaled_gray)
            variants.append((scale, equalized, f"equalized@{scale:.2f}", True))

            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(scaled_gray)
            variants.append((scale, clahe, f"clahe@{scale:.2f}", True))
        return variants

    @staticmethod
    def _resize_interp(scale: float) -> int:
        return cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR

    def _should_run_heavy_search(self) -> bool:
        return self.no_detection_count == 0 or self.no_detection_count % self.heavy_search_every_n == 0

    def _run_chessboard_detector(
        self, gray: np.ndarray, pattern_size: Tuple[int, int], heavy_search: bool
    ) -> Tuple[bool, Optional[np.ndarray], str]:
        fast_check_flags = cv2.CALIB_CB_FAST_CHECK | cv2.CALIB_CB_NORMALIZE_IMAGE
        fast_found, _ = cv2.findChessboardCorners(gray, pattern_size, fast_check_flags)
        if not fast_found and not heavy_search:
            return False, None, "fast-reject"

        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FILTER_QUADS
        found, corners = cv2.findChessboardCorners(gray, pattern_size, flags)
        if found:
            return True, corners, "classic"

        if self.use_find_chessboard_sb and heavy_search and hasattr(cv2, "findChessboardCornersSB"):
            sb_flags = cv2.CALIB_CB_NORMALIZE_IMAGE
            found, corners = cv2.findChessboardCornersSB(gray, pattern_size, sb_flags)
            if found:
                return True, corners, "sb"

        return False, None, "none"

    @staticmethod
    def _pattern_aspect_score(corners: np.ndarray, pattern_size: Tuple[int, int]) -> float:
        coords = corners.reshape(-1, 2)
        span_x = float(np.max(coords[:, 0]) - np.min(coords[:, 0]))
        span_y = float(np.max(coords[:, 1]) - np.min(coords[:, 1]))
        if span_x < 1e-6 or span_y < 1e-6:
            return float("inf")

        image_is_wider = span_x >= span_y
        pattern_is_wider = pattern_size[0] >= pattern_size[1]
        orientation_penalty = 0.0 if image_is_wider == pattern_is_wider else 1.0

        pattern_span_x = max(pattern_size[0] - 1, 1)
        pattern_span_y = max(pattern_size[1] - 1, 1)
        image_aspect = span_x / span_y
        pattern_aspect = float(pattern_span_x) / float(pattern_span_y)
        aspect_penalty = abs(math.log(max(image_aspect, 1e-6) / max(pattern_aspect, 1e-6)))
        return orientation_penalty + aspect_penalty

    def _scaled_camera_matrix(
        self,
        base_camera_matrix: np.ndarray,
        image_width: int,
        image_height: int,
    ) -> np.ndarray:
        if self.camera_matrix is None:
            raise RuntimeError("camera_matrix is not initialized")

        if self.camera_info_width <= 0 or self.camera_info_height <= 0:
            return base_camera_matrix

        if image_width == self.camera_info_width and image_height == self.camera_info_height:
            return base_camera_matrix

        if not self.logged_camera_info_mismatch:
            self.logged_camera_info_mismatch = True
            self.get_logger().warn(
                "Image size does not match camera_info size. "
                f"image={image_width}x{image_height}, "
                f"camera_info={self.camera_info_width}x{self.camera_info_height}.")
            if self.auto_scale_camera_matrix_to_image:
                self.get_logger().warn(
                    "Scaling camera matrix to image size for solvePnP. "
                    "If the stream is cropped rather than resized, use matching camera_info instead.")

        if not self.auto_scale_camera_matrix_to_image:
            return base_camera_matrix

        scale_x = float(image_width) / float(self.camera_info_width)
        scale_y = float(image_height) / float(self.camera_info_height)
        scaled_camera_matrix = base_camera_matrix.copy()
        scaled_camera_matrix[0, 0] *= scale_x
        scaled_camera_matrix[1, 1] *= scale_y
        scaled_camera_matrix[0, 2] *= scale_x
        scaled_camera_matrix[1, 2] *= scale_y
        return scaled_camera_matrix

    def _camera_model_candidates(
        self,
        image_width: int,
        image_height: int,
    ) -> List[Tuple[str, np.ndarray, np.ndarray]]:
        if self.camera_matrix is None or self.dist_coeffs is None:
            raise RuntimeError("camera model is not initialized")

        candidates: List[Tuple[str, np.ndarray, np.ndarray]] = [
            (
                "K+dist",
                self._scaled_camera_matrix(self.camera_matrix, image_width, image_height),
                self.dist_coeffs,
            )
        ]

        if self.try_projection_matrix_model and self.projection_matrix is not None:
            projection_intrinsics = self.projection_matrix[:, :3].copy()
            candidates.append(
                (
                    "P+zero-dist",
                    self._scaled_camera_matrix(projection_intrinsics, image_width, image_height),
                    np.zeros((5,), dtype=np.float64),
                )
            )

        return candidates

    def _camera_model_for_estimate(
        self,
        estimate: PoseEstimate,
        image_width: int,
        image_height: int,
    ) -> Tuple[np.ndarray, np.ndarray]:
        for name, camera_matrix, dist_coeffs in self._camera_model_candidates(image_width, image_height):
            if name == estimate.camera_model_name:
                return camera_matrix, dist_coeffs
        return self._camera_model_candidates(image_width, image_height)[0][1:]

    def _solve_pose(
        self,
        object_points: np.ndarray,
        image_points: np.ndarray,
        image_width: int,
        image_height: int,
    ) -> Optional[PoseEstimate]:
        candidates: List[PoseEstimate] = []
        for camera_model_name, camera_matrix, dist_coeffs in self._camera_model_candidates(
            image_width, image_height
        ):
            iterative_result = cv2.solvePnP(
                object_points,
                image_points,
                camera_matrix,
                dist_coeffs,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
            if iterative_result[0]:
                candidates.append(
                    self._estimate_pose(
                        iterative_result[1],
                        iterative_result[2],
                        object_points,
                        image_points,
                        camera_matrix,
                        dist_coeffs,
                        "iterative",
                        camera_model_name,
                    )
                )

            if not (hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE")):
                continue

            try:
                generic_result = cv2.solvePnPGeneric(
                    object_points,
                    image_points,
                    camera_matrix,
                    dist_coeffs,
                    flags=cv2.SOLVEPNP_IPPE,
                )
                if generic_result[0]:
                    rvecs = generic_result[1]
                    tvecs = generic_result[2]
                    for idx, (rvec, tvec) in enumerate(zip(rvecs, tvecs), start=1):
                        candidates.append(
                            self._estimate_pose(
                                rvec,
                                tvec,
                                object_points,
                                image_points,
                                camera_matrix,
                                dist_coeffs,
                                f"ippe#{idx}",
                                camera_model_name,
                            )
                        )
            except cv2.error as exc:
                if self.detection_count == 0:
                    self.get_logger().warn(f"SOLVEPNP_IPPE failed, falling back to iterative only: {exc}")

        if not candidates:
            return None

        # Prefer low reprojection error; use the more front-facing pose as a tiebreaker.
        return min(
            candidates,
            key=lambda estimate: (
                estimate.reprojection_rmse_px,
                -estimate.tvec[2],
            ),
        )

    def _estimate_pose(
        self,
        rvec: np.ndarray,
        tvec: np.ndarray,
        object_points: np.ndarray,
        image_points: np.ndarray,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
        solver_name: str,
        camera_model_name: str,
    ) -> PoseEstimate:
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        normal_cam = rotation_matrix[:, 2].astype(np.float64)
        normal_norm = np.linalg.norm(normal_cam)
        if normal_norm < 1e-9:
            raise RuntimeError("Invalid checkerboard normal from solvePnP.")
        normal_cam /= normal_norm

        if normal_cam[1] > 0.0:
            normal_cam = -normal_cam

        tvec_flat = tvec.reshape(3).astype(np.float64)
        cam_height_m = abs(float(np.dot(normal_cam, tvec_flat)))
        cam_pitch_rad = math.atan2(-normal_cam[2], math.hypot(normal_cam[0], normal_cam[1]))
        cam_pitch_deg = math.degrees(cam_pitch_rad)
        projected_points, _ = cv2.projectPoints(
            object_points,
            rvec,
            tvec,
            camera_matrix,
            dist_coeffs,
        )
        reprojection_error = projected_points.reshape(-1, 2) - image_points.reshape(-1, 2)
        reprojection_rmse_px = float(np.sqrt(np.mean(np.sum(reprojection_error ** 2, axis=1))))

        return PoseEstimate(
            cam_height_m=cam_height_m,
            cam_pitch_rad=cam_pitch_rad,
            cam_pitch_deg=cam_pitch_deg,
            plane_normal_cam=normal_cam,
            rvec=rvec.reshape(3).astype(np.float64),
            tvec=tvec_flat,
            reprojection_rmse_px=reprojection_rmse_px,
            solver_name=solver_name,
            camera_model_name=camera_model_name,
        )

    def _annotate_debug(self, image: np.ndarray, estimate: PoseEstimate) -> None:
        mean_height, std_height, mean_pitch_rad, std_pitch_rad = self._stats()
        lines = [
            f"cam_height: {estimate.cam_height_m:.4f} m",
            f"cam_pitch: {estimate.cam_pitch_rad:.6f} rad ({estimate.cam_pitch_deg:.2f} deg)",
            f"reproj_rmse: {estimate.reprojection_rmse_px:.2f} px",
            f"avg_height: {mean_height:.4f} +- {std_height:.4f} m",
            f"avg_pitch: {mean_pitch_rad:.6f} +- {std_pitch_rad:.6f} rad",
            f"square_size: {self.square_size_m * 1000.0:.2f} mm",
            f"pose_solver: {estimate.solver_name}",
            f"camera_model: {estimate.camera_model_name}",
            f"detections: {self.detection_count}",
            f"pattern: {self.detected_pattern_size[0]}x{self.detected_pattern_size[1]} ({self.detected_method})",
        ]
        suggested_square_size_m = self._suggest_square_size_m(mean_height)
        if suggested_square_size_m is not None:
            lines.append(f"suggested_square: {suggested_square_size_m * 1000.0:.2f} mm")

        y = 28
        for line in lines:
            cv2.putText(
                image,
                line,
                (16, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            y += 28

    def _stats(self) -> Tuple[float, float, float, float]:
        if not self.samples:
            return 0.0, 0.0, 0.0, 0.0

        heights = np.array([sample.cam_height_m for sample in self.samples], dtype=np.float64)
        pitches = np.array([sample.cam_pitch_rad for sample in self.samples], dtype=np.float64)
        return (
            float(np.mean(heights)),
            float(np.std(heights)),
            float(np.mean(pitches)),
            float(np.std(pitches)),
        )

    def _suggest_square_size_m(self, estimated_height_m: float) -> Optional[float]:
        if self.known_cam_height_m <= 0.0 or estimated_height_m <= 1e-9:
            return None
        return self.square_size_m * self.known_cam_height_m / estimated_height_m

    def _log_summary(self, latest: PoseEstimate) -> None:
        mean_height, std_height, mean_pitch_rad, std_pitch_rad = self._stats()
        mean_pitch_deg = math.degrees(mean_pitch_rad)
        std_pitch_deg = math.degrees(std_pitch_rad)

        self.get_logger().info(
            f"[{self.detection_count}] latest: cam_height={latest.cam_height_m:.4f} m, "
            f"cam_pitch={latest.cam_pitch_rad:.6f} rad ({latest.cam_pitch_deg:.2f} deg), "
            f"reproj_rmse={latest.reprojection_rmse_px:.2f} px, "
            f"solver={latest.solver_name}, "
            f"camera_model={latest.camera_model_name}")
        self.get_logger().info(
            f"[{self.detection_count}] average({len(self.samples)} frames): "
            f"cam_height={mean_height:.4f} +- {std_height:.4f} m, "
            f"cam_pitch={mean_pitch_rad:.6f} +- {std_pitch_rad:.6f} rad "
            f"({mean_pitch_deg:.2f} +- {std_pitch_deg:.2f} deg)")
        suggested_square_size_m = self._suggest_square_size_m(mean_height)
        if suggested_square_size_m is not None:
            self.get_logger().info(
                f"[{self.detection_count}] known_cam_height={self.known_cam_height_m:.4f} m -> "
                f"suggested square_size_m={suggested_square_size_m:.6f} "
                f"({suggested_square_size_m * 1000.0:.2f} mm)")
        self.get_logger().info(
            "Recommended YAML snippet: "
            f"cam_height: {mean_height:.6f}, cam_pitch: {mean_pitch_rad:.6f}")

    def destroy_node(self) -> bool:
        if self.gui_available:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CheckerboardExtrinsicsCalibrator()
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
