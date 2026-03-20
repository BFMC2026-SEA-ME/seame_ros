#!/usr/bin/env python3
import math
import os
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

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


class CheckerboardExtrinsicsCalibrator(Node):
    def __init__(self) -> None:
        super().__init__("checkerboard_extrinsics_calibrator")

        self.image_topic = self.declare_parameter(
            "image_topic", "/d455f/d455f/color/image_raw").value
        self.camera_info_topic = self.declare_parameter(
            "camera_info_topic", "/d455f/d455f/color/camera_info").value
        self.board_cols = int(self.declare_parameter("board_cols", 9).value)
        self.board_rows = int(self.declare_parameter("board_rows", 7).value)
        self.square_size_m = float(self.declare_parameter("square_size_m", 0.02445).value)
        self.frames_to_average = max(1, int(self.declare_parameter("frames_to_average", 20).value))
        self.log_every_n = max(1, int(self.declare_parameter("log_every_n", 10).value))
        self.display_debug = bool(self.declare_parameter("display_debug", True).value)
        self.use_find_chessboard_sb = bool(
            self.declare_parameter("use_find_chessboard_sb", True).value)

        self.pattern_size = (self.board_cols, self.board_rows)
        self.object_points = self._build_object_points(
            self.board_cols, self.board_rows, self.square_size_m)

        self.bridge = CvBridge()
        self.window_name = "checkerboard_extrinsics_calibrator"
        self.camera_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None
        self.samples: Deque[PoseEstimate] = deque(maxlen=self.frames_to_average)
        self.detection_count = 0
        self.image_count = 0
        self.gui_available = self.display_debug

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
                f"camera_info={self.camera_info_topic}, pattern={self.board_cols}x{self.board_rows}, "
                f"square_size_m={self.square_size_m:.4f}")

        if self.display_debug and not os.environ.get("DISPLAY"):
            self.gui_available = False
            self.get_logger().warn(
                "DISPLAY is not set. Debug window is disabled; calibration will continue in headless mode.")

        self.get_logger().info(
            "Lay the checkerboard flat on the ground. "
            "The script estimates camera height and downward pitch from the board plane.")

    @staticmethod
    def _build_object_points(cols: int, rows: int, square_size_m: float) -> np.ndarray:
        obj = np.zeros((rows * cols, 3), dtype=np.float32)
        grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
        obj[:, :2] = grid.astype(np.float32) * square_size_m
        return obj

    def cb_camera_info(self, msg: CameraInfo) -> None:
        if self.camera_matrix is not None:
            return

        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)

        self.get_logger().info(
            "Received camera_info. "
            f"fx={self.camera_matrix[0, 0]:.3f}, fy={self.camera_matrix[1, 1]:.3f}, "
            f"cx={self.camera_matrix[0, 2]:.3f}, cy={self.camera_matrix[1, 2]:.3f}, "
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

        bgr = self._msg_to_bgr(msg)
        if bgr is None or bgr.size == 0:
            return

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found, corners = self._find_checkerboard(gray)
        debug = bgr.copy() if self.gui_available else None

        if found and corners is not None:
            success, rvec, tvec = cv2.solvePnP(
                self.object_points,
                corners,
                self.camera_matrix,
                self.dist_coeffs,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )

            if success:
                estimate = self._estimate_pose(rvec, tvec)
                self.samples.append(estimate)
                self.detection_count += 1

                if debug is not None:
                    cv2.drawChessboardCorners(debug, self.pattern_size, corners, found)
                    axis_len = max(self.square_size_m * 3.0, 0.05)
                    cv2.drawFrameAxes(
                        debug, self.camera_matrix, self.dist_coeffs, rvec, tvec, axis_len, 2)
                    self._annotate_debug(debug, estimate)

                if self.detection_count == 1 or self.detection_count % self.log_every_n == 0:
                    self._log_summary(estimate)
        elif debug is not None:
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

    def _find_checkerboard(self, gray: np.ndarray) -> Tuple[bool, Optional[np.ndarray]]:
        if self.use_find_chessboard_sb and hasattr(cv2, "findChessboardCornersSB"):
            flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
            found, corners = cv2.findChessboardCornersSB(gray, self.pattern_size, flags)
            if found:
                return True, corners.astype(np.float32)

        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        found, corners = cv2.findChessboardCorners(gray, self.pattern_size, flags)
        if not found:
            return False, None

        term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)
        return True, corners

    def _estimate_pose(self, rvec: np.ndarray, tvec: np.ndarray) -> PoseEstimate:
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

        return PoseEstimate(
            cam_height_m=cam_height_m,
            cam_pitch_rad=cam_pitch_rad,
            cam_pitch_deg=cam_pitch_deg,
            plane_normal_cam=normal_cam,
            rvec=rvec.reshape(3).astype(np.float64),
            tvec=tvec_flat,
        )

    def _annotate_debug(self, image: np.ndarray, estimate: PoseEstimate) -> None:
        mean_height, std_height, mean_pitch_rad, std_pitch_rad = self._stats()
        lines = [
            f"cam_height: {estimate.cam_height_m:.4f} m",
            f"cam_pitch: {estimate.cam_pitch_rad:.6f} rad ({estimate.cam_pitch_deg:.2f} deg)",
            f"avg_height: {mean_height:.4f} +- {std_height:.4f} m",
            f"avg_pitch: {mean_pitch_rad:.6f} +- {std_pitch_rad:.6f} rad",
            f"detections: {self.detection_count}",
        ]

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

    def _log_summary(self, latest: PoseEstimate) -> None:
        mean_height, std_height, mean_pitch_rad, std_pitch_rad = self._stats()
        mean_pitch_deg = math.degrees(mean_pitch_rad)
        std_pitch_deg = math.degrees(std_pitch_rad)

        self.get_logger().info(
            f"[{self.detection_count}] latest: cam_height={latest.cam_height_m:.4f} m, "
            f"cam_pitch={latest.cam_pitch_rad:.6f} rad ({latest.cam_pitch_deg:.2f} deg)")
        self.get_logger().info(
            f"[{self.detection_count}] average({len(self.samples)} frames): "
            f"cam_height={mean_height:.4f} +- {std_height:.4f} m, "
            f"cam_pitch={mean_pitch_rad:.6f} +- {std_pitch_rad:.6f} rad "
            f"({mean_pitch_deg:.2f} +- {std_pitch_deg:.2f} deg)")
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
