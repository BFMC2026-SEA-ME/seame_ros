#!/usr/bin/env python3
from __future__ import annotations

import os
import site
import subprocess
import sys
import time
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class TRTEngine:
    def __init__(self, engine_path: str):
        try:
            import torch
            trt_module = os.environ.get("PERCEPTION3_TRT_MODULE", "auto").strip().lower()
            if trt_module in ("lean", "tensorrt_lean"):
                trt = self._import_trt_module("tensorrt_lean")
            elif trt_module in ("standard", "tensorrt"):
                if not self._standard_tensorrt_importable():
                    raise RuntimeError("standard TensorRT import failed in a subprocess")
                trt = self._import_trt_module("tensorrt")
            elif self._standard_tensorrt_importable():
                trt = self._import_trt_module("tensorrt")
            else:
                trt = self._import_trt_module("tensorrt_lean")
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

    @staticmethod
    def _remove_user_site() -> None:
        try:
            user_site = site.getusersitepackages()
        except Exception:
            return
        if isinstance(user_site, str):
            user_sites = {user_site}
        else:
            user_sites = set(user_site)
        sys.path[:] = [path for path in sys.path if path not in user_sites]

    @classmethod
    def _import_trt_module(cls, module_name: str):
        saved_path = list(sys.path)
        cls._remove_user_site()
        try:
            if module_name == "tensorrt":
                import tensorrt as trt
            else:
                import tensorrt_lean as trt
            return trt
        finally:
            sys.path[:] = saved_path

    @staticmethod
    def _standard_tensorrt_importable() -> bool:
        try:
            result = subprocess.run(
                [
                    sys.executable,
                    "-c",
                    (
                        "import site, sys; import torch; "
                        "u=site.getusersitepackages(); "
                        "us={u} if isinstance(u, str) else set(u); "
                        "sys.path[:]=[p for p in sys.path if p not in us]; "
                        "import tensorrt"
                    ),
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=5.0,
                check=False,
            )
        except Exception:
            return False
        return result.returncode == 0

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

        self.process_every_n = max(1, int(self.declare_parameter("process_every_n", 1).value))
        self.profile_every_n = max(0, int(self.declare_parameter("profile_every_n", 0).value))
        self.publish_debug = bool(self.declare_parameter("publish_debug", False).value)
        self.publish_perspective_masks = bool(
            self.declare_parameter("publish_perspective_masks", False).value)
        self.publish_class_map = bool(self.declare_parameter("publish_class_map", False).value)

        self.bridge = CvBridge()
        self.frame_count = 0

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
        self.sub_image = self.create_subscription(
            Image, "/d455f/d455f/color/image_raw", self.cb_image, qos)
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
        pred = np.ascontiguousarray(pred, dtype=np.uint8)

        class_msg = Image()
        class_msg.header = msg.header
        class_msg.height = self.model_height
        class_msg.width = self.model_width
        class_msg.encoding = "mono8"
        class_msg.is_bigendian = False
        class_msg.step = self.model_width
        class_msg.data = bytearray(pred.tobytes())
        self.pub_class_map.publish(class_msg)

    def cb_image(self, msg: Image) -> None:
        self.frame_count += 1
        if (self.frame_count - 1) % self.process_every_n != 0:
            return
        do_profile = self.profile_every_n > 0 and self.frame_count % self.profile_every_n == 0
        t0 = time.perf_counter() if do_profile else 0.0

        try:
            image, input_is_rgb = self._image_to_array(msg)
        except Exception as exc:
            self.get_logger().error(f"image conversion: {exc}")
            return
        t1 = time.perf_counter() if do_profile else 0.0

        x_np = self._preprocess(image, input_is_rgb)
        t2 = time.perf_counter() if do_profile else 0.0
        pred = self._infer(x_np)
        t3 = time.perf_counter() if do_profile else 0.0
        if self.publish_class_map:
            self._publish_class_map(pred, msg)
        if self.publish_perspective_masks:
            self._publish_perspective_masks(pred, msg)
        if do_profile:
            t4 = time.perf_counter()
            self.get_logger().info(
                "profile ms: "
                f"image={(t1 - t0) * 1000.0:.1f} "
                f"pre={(t2 - t1) * 1000.0:.1f} "
                f"infer={(t3 - t2) * 1000.0:.1f} "
                f"publish={(t4 - t3) * 1000.0:.1f} "
                f"total={(t4 - t0) * 1000.0:.1f}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = BiSeNetTRTLaneNode()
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
