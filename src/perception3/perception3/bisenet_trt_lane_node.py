#!/usr/bin/env python3
from __future__ import annotations

import os
import sys
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


class TRTEngine:
    def __init__(self, engine_path: str):
        try:
            import torch
            try:
                import tensorrt_lean as trt
            except ImportError:
                import tensorrt as trt
        except Exception as exc:
            raise RuntimeError(f"TensorRT/PyTorch import failed: {exc}") from exc

        if not os.path.exists(engine_path):
            raise RuntimeError(f"TensorRT engine does not exist: {engine_path}")

        self.trt = trt
        self.torch = torch
        logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, "rb") as f:
            runtime = trt.Runtime(logger)
            try:
                runtime.engine_host_code_allowed = True
            except Exception:
                if hasattr(runtime, "set_engine_host_code_allowed"):
                    runtime.set_engine_host_code_allowed(True)
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"Failed to deserialize TensorRT engine: {engine_path}")
        self.context = self.engine.create_execution_context()

        self.input_name = None
        self.output_name = None
        self.input_dtype = torch.float32
        self.output_dtype = torch.float32
        if hasattr(self.engine, "num_io_tensors"):
            for i in range(self.engine.num_io_tensors):
                name = self.engine.get_tensor_name(i)
                mode = self.engine.get_tensor_mode(name)
                if mode == trt.TensorIOMode.INPUT:
                    self.input_name = name
                    self.input_dtype = self._torch_dtype(self.engine.get_tensor_dtype(name))
                else:
                    self.output_name = name
                    self.output_dtype = self._torch_dtype(self.engine.get_tensor_dtype(name))
        else:
            for i in range(self.engine.num_bindings):
                name = self.engine.get_binding_name(i)
                if self.engine.binding_is_input(i):
                    self.input_name = name
                    self.input_dtype = self._torch_dtype(self.engine.get_binding_dtype(i))
                else:
                    self.output_name = name
                    self.output_dtype = self._torch_dtype(self.engine.get_binding_dtype(i))

        if self.input_name is None or self.output_name is None:
            raise RuntimeError("TensorRT engine must have one input and one output")

        self.input_tensor = None
        self.output_tensor = None
        self.bindings = None

    def _torch_dtype(self, trt_dtype):
        trt = self.trt
        torch = self.torch
        if trt_dtype == trt.DataType.HALF:
            return torch.float16
        if trt_dtype == trt.DataType.INT32:
            return torch.int32
        if hasattr(trt.DataType, "INT8") and trt_dtype == trt.DataType.INT8:
            return torch.int8
        return torch.float32

    def _shape(self, name: str):
        if hasattr(self.engine, "get_tensor_shape"):
            return tuple(int(v) for v in self.engine.get_tensor_shape(name))
        return tuple(int(v) for v in self.engine.get_binding_shape(name))

    def _ensure_buffers(self, x_np: np.ndarray) -> None:
        torch = self.torch
        inp_shape = tuple(x_np.shape)
        if self.input_tensor is not None and tuple(self.input_tensor.shape) == inp_shape:
            return

        if hasattr(self.context, "set_input_shape"):
            self.context.set_input_shape(self.input_name, inp_shape)
        elif hasattr(self.context, "set_binding_shape"):
            idx = self.engine.get_binding_index(self.input_name)
            self.context.set_binding_shape(idx, inp_shape)

        out_shape = self._shape(self.output_name)
        out_shape = tuple(inp_shape[0] if v < 0 and i == 0 else v for i, v in enumerate(out_shape))
        if any(v < 0 for v in out_shape):
            if hasattr(self.context, "get_tensor_shape"):
                out_shape = tuple(int(v) for v in self.context.get_tensor_shape(self.output_name))
            else:
                out_idx = self.engine.get_binding_index(self.output_name)
                out_shape = tuple(int(v) for v in self.context.get_binding_shape(out_idx))

        if self.input_tensor is None or tuple(self.input_tensor.shape) != inp_shape:
            self.input_tensor = torch.empty(inp_shape, device="cuda", dtype=self.input_dtype)
        if self.output_tensor is None or tuple(self.output_tensor.shape) != out_shape:
            self.output_tensor = torch.empty(out_shape, device="cuda", dtype=self.output_dtype)

        if hasattr(self.context, "set_tensor_address"):
            self.context.set_tensor_address(self.input_name, int(self.input_tensor.data_ptr()))
            self.context.set_tensor_address(self.output_name, int(self.output_tensor.data_ptr()))
        else:
            bindings = [0] * self.engine.num_bindings
            bindings[self.engine.get_binding_index(self.input_name)] = int(self.input_tensor.data_ptr())
            bindings[self.engine.get_binding_index(self.output_name)] = int(self.output_tensor.data_ptr())
            self.bindings = bindings

    def infer(self, x_np: np.ndarray) -> np.ndarray:
        torch = self.torch
        self._ensure_buffers(x_np)
        self.input_tensor.copy_(torch.from_numpy(x_np), non_blocking=True)

        stream = torch.cuda.current_stream()
        if hasattr(self.context, "execute_async_v3"):
            self.context.execute_async_v3(stream_handle=stream.cuda_stream)
        else:
            self.context.execute_async_v2(bindings=self.bindings, stream_handle=stream.cuda_stream)
        pred = self.output_tensor.argmax(dim=1)[0].to(dtype=torch.uint8).detach().cpu().numpy()
        return pred


class BiSeNetTRTLaneNode(Node):
    def __init__(self):
        super().__init__("bisenet_trt_lane_node")

        default_model = os.path.join(
            get_package_share_directory("perception"), "models", "finetuned.pth")
        self.engine_path = self.declare_parameter("engine_path", "").value
        self.model_path = self.declare_parameter("model_path", default_model).value
        self.n_classes = int(self.declare_parameter("n_classes", 3).value)
        self.model_width = int(self.declare_parameter("model_width", 640).value)
        self.model_height = int(self.declare_parameter("model_height", 352).value)
        self.device_str = self.declare_parameter("device", "cuda").value

        self.cam_height = float(self.declare_parameter("cam_height", 0.27).value)
        self.cam_pitch = float(self.declare_parameter("cam_pitch", 0.3735).value)
        self.cam_x = float(self.declare_parameter("cam_x", -0.042).value)
        self.cam_y = float(self.declare_parameter("cam_y", 0.0).value)
        self.x_min = float(self.declare_parameter("x_min", 0.0).value)
        self.x_max = float(self.declare_parameter("x_max", 1.5).value)
        self.y_min = float(self.declare_parameter("y_min", -0.35).value)
        self.y_max = float(self.declare_parameter("y_max", 0.35).value)
        self.polar_bins = max(1, int(self.declare_parameter("polar_bins", 120).value))
        self.target_points = max(1, int(self.declare_parameter("target_points", 150).value))
        self.process_every_n = max(1, int(self.declare_parameter("process_every_n", 1).value))
        self.publish_debug = bool(self.declare_parameter("publish_debug", False).value)
        self.publish_pointclouds = bool(self.declare_parameter("publish_pointclouds", True).value)
        self.publish_perspective_masks = bool(
            self.declare_parameter("publish_perspective_masks", False).value)
        self.publish_class_map = bool(self.declare_parameter("publish_class_map", False).value)

        self.bridge = CvBridge()
        self.frame_count = 0
        self.warned_no_camera = False
        self.fx = self.fy = self.cx = self.cy = 0.0
        self.camera_width = self.camera_height = 0
        self.cam_ready = False
        self.project_lut: Optional[
            Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]
        ] = None

        self.mean = np.array([0.485, 0.456, 0.406], dtype=np.float32).reshape(1, 3, 1, 1)
        self.inv_std = (1.0 / np.array([0.229, 0.224, 0.225], dtype=np.float32)).reshape(1, 3, 1, 1)
        self.trt_engine: Optional[TRTEngine] = None
        self.use_fp16 = False
        self.torch = None
        self.model = None
        self._init_inference()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub_info = None
        if self.publish_pointclouds:
            self.sub_info = self.create_subscription(
                CameraInfo, "/d455f/d455f/color/camera_info", self.cb_camera_info, qos)
        self.sub_image = self.create_subscription(
            Image, "/d455f/d455f/color/image_raw", self.cb_image, qos)
        self.pub_lane = (
            self.create_publisher(PointCloud2, "/lane_points_base", 10)
            if self.publish_pointclouds else None
        )
        self.pub_stopline = (
            self.create_publisher(PointCloud2, "/stopline_points_base", 10)
            if self.publish_pointclouds else None
        )
        self.pub_mask = (
            self.create_publisher(Image, "/lane_mask_perspective", 10)
            if self.publish_perspective_masks else None
        )
        self.pub_stopline_mask = (
            self.create_publisher(Image, "/stopline_mask_perspective", 10)
            if self.publish_perspective_masks else None
        )
        self.pub_class_map = (
            self.create_publisher(Image, "/lane_segmentation_perspective", 10)
            if self.publish_class_map else None
        )
        self.pub_debug = self.create_publisher(Image, "/debug/lane_proj", 10)

        mode = "TensorRT" if self.trt_engine is not None else "PyTorch"
        self.get_logger().info(
            f"perception3 ready: mode={mode} input={self.model_width}x{self.model_height}")

    def _init_inference(self) -> None:
        if self.engine_path:
            try:
                self.trt_engine = TRTEngine(self.engine_path)
                return
            except Exception as exc:
                self.get_logger().warn(f"TensorRT unavailable, using PyTorch fallback: {exc}")

        try:
            import torch
            models_dir = os.path.join(get_package_share_directory("perception"), "models")
            if models_dir not in sys.path:
                sys.path.insert(0, models_dir)
            from bisenetv2 import BiSeNetV2
        except Exception as exc:
            raise RuntimeError(f"PyTorch fallback import failed: {exc}") from exc

        self.torch = torch
        device = self.device_str if self.device_str != "cpu" and torch.cuda.is_available() else "cpu"
        self.device = torch.device(device)
        self.model = BiSeNetV2(n_classes=self.n_classes, aux_mode="eval")
        if not self.model_path or not os.path.exists(self.model_path):
            raise RuntimeError(f"PyTorch model_path does not exist: {self.model_path}")

        checkpoint = torch.load(self.model_path, map_location=self.device, weights_only=False)
        if "model_state_dict" in checkpoint:
            state_dict = checkpoint["model_state_dict"]
        elif "state_dict" in checkpoint:
            state_dict = checkpoint["state_dict"]
        else:
            state_dict = checkpoint
        model_sd = self.model.state_dict()
        filtered = {
            k: v for k, v in state_dict.items()
            if k in model_sd and v.shape == model_sd[k].shape
        }
        self.model.load_state_dict(filtered, strict=False)
        self.model.to(self.device)
        self.model.eval()
        self.use_fp16 = False

    def cb_camera_info(self, msg: CameraInfo) -> None:
        if self.cam_ready:
            return
        self.fx = float(msg.k[0])
        self.fy = float(msg.k[4])
        self.cx = float(msg.k[2])
        self.cy = float(msg.k[5])
        self.camera_width = int(msg.width)
        self.camera_height = int(msg.height)
        self._build_projection_lut()
        self.cam_ready = True
        if self.sub_info is not None:
            self.destroy_subscription(self.sub_info)
            self.sub_info = None
        self.get_logger().info(
            f"camera_info received: fx={self.fx:.2f} fy={self.fy:.2f} "
            f"size={self.camera_width}x{self.camera_height}")

    def _build_projection_lut(self) -> None:
        sx = float(self.model_width) / max(1, self.camera_width)
        sy = float(self.model_height) / max(1, self.camera_height)
        fx = self.fx * sx
        fy = self.fy * sy
        cx = self.cx * sx
        cy = self.cy * sy

        us = np.arange(self.model_width, dtype=np.float32)[None, :]
        vs = np.arange(self.model_height, dtype=np.float32)[:, None]
        xn = (us - cx) / fx
        yn = (vs - cy) / fy

        sin_p = np.float32(np.sin(self.cam_pitch))
        cos_p = np.float32(np.cos(self.cam_pitch))
        denom = yn * cos_p + sin_p
        ground_x = self.cam_height * (cos_p - yn * sin_p) / denom
        x_base = self.cam_x + ground_x
        x_base = np.broadcast_to(x_base, (self.model_height, self.model_width))
        y_base = self.cam_y - xn * (ground_x * cos_p + self.cam_height * sin_p)
        y_base = np.broadcast_to(y_base, (self.model_height, self.model_width))
        valid = np.broadcast_to(
            denom > np.float32(1e-6),
            (self.model_height, self.model_width),
        ).copy()
        valid &= (
            (x_base >= self.x_min) & (x_base <= self.x_max) &
            (y_base >= self.y_min) & (y_base <= self.y_max)
        )

        valid_idx = np.flatnonzero(valid.ravel()).astype(np.int32)
        self.project_lut = (
            valid_idx,
            np.ascontiguousarray(x_base.ravel()[valid_idx], dtype=np.float32),
            np.ascontiguousarray(y_base.ravel()[valid_idx], dtype=np.float32),
            (valid_idx % self.model_width).astype(np.int32),
            (valid_idx // self.model_width).astype(np.int32),
        )

    def _image_to_array(self, msg: Image) -> Tuple[np.ndarray, bool]:
        encoding = msg.encoding.lower()
        if encoding in ("bgr8", "rgb8") and not msg.is_bigendian:
            image = np.ndarray(
                shape=(msg.height, msg.width, 3),
                dtype=np.uint8,
                buffer=msg.data,
                strides=(msg.step, 3, 1),
            )
            if msg.step != msg.width * 3:
                image = np.ascontiguousarray(image)
            return image, encoding == "rgb8"

        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        return bgr, False

    def _preprocess(self, image: np.ndarray, input_is_rgb: bool) -> np.ndarray:
        blob = cv2.dnn.blobFromImage(
            image,
            scalefactor=1.0 / 255.0,
            size=(self.model_width, self.model_height),
            mean=(0.0, 0.0, 0.0),
            swapRB=not input_is_rgb,
            crop=False,
        )
        blob -= self.mean
        blob *= self.inv_std
        return blob

    def _infer(self, x_np: np.ndarray) -> np.ndarray:
        if self.trt_engine is not None:
            return self.trt_engine.infer(x_np)

        torch = self.torch
        with self.torch.inference_mode():
            tensor = self.torch.from_numpy(x_np).to(self.device, non_blocking=True)
            with self.torch.autocast("cuda", enabled=self.use_fp16):
                logits = self.model(tensor)[0]
            pred = logits.argmax(dim=1)[0].to(dtype=torch.uint8).detach().cpu().numpy()
        return pred

    def _project_class(
        self,
        pred_valid: np.ndarray,
        class_id: int,
        need_pixels: bool,
    ) -> Tuple[np.ndarray, np.ndarray, int]:
        if self.project_lut is None:
            return (
                np.empty((0, 3), dtype=np.float32),
                np.empty((0, 2), dtype=np.int32),
                0,
            )

        _, x_valid, y_valid, u_valid, v_valid = self.project_lut
        selected = np.flatnonzero(pred_valid == class_id)
        raw_count = int(selected.size)
        if raw_count == 0:
            return (
                np.empty((0, 3), dtype=np.float32),
                np.empty((0, 2), dtype=np.int32),
                0,
            )

        xs = x_valid[selected]
        ys = y_valid[selected]
        keep = self._polar_subsample(xs, ys)
        selected = selected[keep]

        points = np.empty((selected.size, 3), dtype=np.float32)
        points[:, 0] = x_valid[selected]
        points[:, 1] = y_valid[selected]
        points[:, 2] = 0.0

        if need_pixels:
            pixels = np.empty((selected.size, 2), dtype=np.int32)
            pixels[:, 0] = u_valid[selected]
            pixels[:, 1] = v_valid[selected]
        else:
            pixels = np.empty((0, 2), dtype=np.int32)
        return points, pixels, raw_count

    def _polar_subsample(self, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        angles = np.arctan2(ys, xs)
        a_min = float(angles.min())
        a_max = float(angles.max())
        if a_max <= a_min + 1e-6:
            keep = np.arange(xs.size)
        else:
            bins = np.floor((angles - a_min) / (a_max - a_min + 1e-6) * self.polar_bins).astype(np.int32)
            bins = np.clip(bins, 0, self.polar_bins - 1)
            order = np.lexsort((xs, bins))
            sorted_bins = bins[order]
            first = np.r_[True, sorted_bins[1:] != sorted_bins[:-1]]
            keep = order[first]

        if keep.size > self.target_points:
            sample_idx = np.linspace(0, keep.size - 1, self.target_points).round().astype(np.int32)
            keep = keep[sample_idx]
        return keep

    def _points_to_msg(self, points: np.ndarray, stamp) -> PointCloud2:
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = "base_link"
        msg.height = 1
        msg.width = int(points.shape[0])
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        msg.data = bytearray(np.ascontiguousarray(points, dtype=np.float32).tobytes())
        return msg

    def _publish_perspective_masks(self, pred: np.ndarray, msg: Image) -> None:
        if self.pub_mask is None or self.pub_stopline_mask is None:
            return
        if pred.shape != (msg.height, msg.width):
            pred = cv2.resize(pred, (msg.width, msg.height), interpolation=cv2.INTER_NEAREST)

        lane_mask = cv2.compare(pred, 1, cv2.CMP_EQ)
        stopline_mask = cv2.compare(pred, 2, cv2.CMP_EQ)

        lane_msg = Image()
        lane_msg.header = msg.header
        lane_msg.height = msg.height
        lane_msg.width = msg.width
        lane_msg.encoding = "mono8"
        lane_msg.is_bigendian = False
        lane_msg.step = msg.width
        lane_msg.data = bytearray(lane_mask.tobytes())
        self.pub_mask.publish(lane_msg)

        stopline_msg = Image()
        stopline_msg.header = msg.header
        stopline_msg.height = msg.height
        stopline_msg.width = msg.width
        stopline_msg.encoding = "mono8"
        stopline_msg.is_bigendian = False
        stopline_msg.step = msg.width
        stopline_msg.data = bytearray(stopline_mask.tobytes())
        self.pub_stopline_mask.publish(stopline_msg)

    def _publish_class_map(self, pred: np.ndarray, msg: Image) -> None:
        if self.pub_class_map is None:
            return
        if pred.shape != (msg.height, msg.width):
            pred = cv2.resize(pred, (msg.width, msg.height), interpolation=cv2.INTER_NEAREST)
        pred = np.ascontiguousarray(pred, dtype=np.uint8)

        class_msg = Image()
        class_msg.header = msg.header
        class_msg.height = msg.height
        class_msg.width = msg.width
        class_msg.encoding = "mono8"
        class_msg.is_bigendian = False
        class_msg.step = msg.width
        class_msg.data = bytearray(pred.tobytes())
        self.pub_class_map.publish(class_msg)

    def cb_image(self, msg: Image) -> None:
        self.frame_count += 1
        if (self.frame_count - 1) % self.process_every_n != 0:
            return
        if self.publish_pointclouds and not self.cam_ready:
            if not self.warned_no_camera:
                self.get_logger().warn("camera_info not received yet; skipping images")
                self.warned_no_camera = True
            return

        try:
            image, input_is_rgb = self._image_to_array(msg)
        except Exception as exc:
            self.get_logger().error(f"image conversion: {exc}")
            return

        pred = self._infer(self._preprocess(image, input_is_rgb))
        if self.publish_class_map:
            self._publish_class_map(pred, msg)
        if self.publish_perspective_masks:
            self._publish_perspective_masks(pred, msg)
        if not self.publish_pointclouds:
            return
        if self.project_lut is None:
            return

        valid_idx = self.project_lut[0]
        pred_valid = pred.ravel()[valid_idx]
        need_pixels = self.publish_debug and self.pub_debug.get_subscription_count() > 0
        lane_points, lane_pixels, lane_px = self._project_class(pred_valid, 1, need_pixels)
        stop_points, stop_pixels, stop_px = self._project_class(pred_valid, 2, need_pixels)

        if self.frame_count % 30 == 1:
            self.get_logger().info(
                "seg/project: "
                f"lane_px={lane_px} "
                f"stop_px={stop_px} "
                f"lane_pts={lane_points.shape[0]} stop_pts={stop_points.shape[0]}"
            )

        if lane_points.size and self.pub_lane is not None:
            self.pub_lane.publish(self._points_to_msg(lane_points, msg.header.stamp))
        if stop_points.size and self.pub_stopline is not None:
            self.pub_stopline.publish(self._points_to_msg(stop_points, msg.header.stamp))

        if need_pixels:
            dbg = np.zeros((self.model_height, self.model_width), dtype=np.uint8)
            if lane_pixels.size:
                dbg[lane_pixels[:, 1], lane_pixels[:, 0]] = 255
            if stop_pixels.size:
                dbg[stop_pixels[:, 1], stop_pixels[:, 0]] = 128
            dbg_msg = self.bridge.cv2_to_imgmsg(dbg, encoding="mono8")
            dbg_msg.header = msg.header
            self.pub_debug.publish(dbg_msg)


def main(args=None):
    rclpy.init(args=args)
    node = BiSeNetTRTLaneNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
