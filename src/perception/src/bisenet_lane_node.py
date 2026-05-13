#!/usr/bin/env python3
"""
BiSeNet 차선 검출 노드.

/d455f/d455f/color/image_raw 를 구독해 BiSeNetV2 추론을 수행하고,
원근(perspective) 이진 마스크를 /lane_mask_perspective 로 발행한다.
C++ Ipm_lane_detector 노드가 이 마스크를 BEV 로 변환해 좌표를 뽑는다.
"""

import sys
import os
import numpy as np
import torch
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory

# perception 패키지 share 디렉토리의 models/ 에서 bisenetv2.py 를 찾는다.
_models_dir = os.path.join(get_package_share_directory('perception'), 'models')
sys.path.insert(0, _models_dir)
from bisenetv2 import BiSeNetV2


class BiSeNetLaneNode(Node):
    def __init__(self):
        super().__init__('bisenet_lane_node')

        _default_model_path = os.path.join(get_package_share_directory('perception'), 'models', 'finetuned.pth')
        model_path   = self.declare_parameter('model_path', _default_model_path).value
        n_classes    = self.declare_parameter('n_classes',    2).value
        model_width  = self.declare_parameter('model_width',  640).value
        model_height = self.declare_parameter('model_height', 352).value  # 32 배수
        device_str   = self.declare_parameter('device',       'cuda').value

        self.bridge = CvBridge()
        self.model_size = (model_height, model_width)  # (H, W)

        self.device = torch.device(device_str if (device_str != 'cpu' and torch.cuda.is_available()) else 'cpu')
        self.get_logger().info(f'Device: {self.device}')

        self._load_model(model_path, n_classes)

        # ImageNet 정규화 상수
        self.mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        self.std  = np.array([0.229, 0.224, 0.225], dtype=np.float32)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub_image = self.create_subscription(
            Image,
            '/d455f/d455f/color/image_raw',
            self.cb_image,
            qos,
        )
        self.pub_mask = self.create_publisher(Image, '/lane_mask_perspective', 10)
        self.pub_stopline_mask = self.create_publisher(Image, '/stopline_mask_perspective', 10)

        self.get_logger().info(
            f'BiSeNet lane node ready  '
            f'model={model_path}  input={model_width}x{model_height}  classes={n_classes}'
        )

    def _load_model(self, model_path: str, n_classes: int):
        self.model = BiSeNetV2(n_classes=n_classes, aux_mode='eval')

        checkpoint = torch.load(model_path, map_location=self.device, weights_only=False)
        if 'model_state_dict' in checkpoint:
            state_dict = checkpoint['model_state_dict']
        elif 'state_dict' in checkpoint:
            state_dict = checkpoint['state_dict']
        else:
            state_dict = checkpoint

        # shape이 다른 키는 건너뛰어 n_classes 불일치로 인한 crash 방지
        model_sd = self.model.state_dict()
        filtered = {k: v for k, v in state_dict.items()
                    if k in model_sd and v.shape == model_sd[k].shape}
        skipped = len(state_dict) - len(filtered)
        self.model.load_state_dict(filtered, strict=False)
        self.model.to(self.device)
        self.model.eval()
        self.get_logger().info(f'BiSeNet model loaded. (skipped {skipped} mismatched keys)')

    def _preprocess(self, bgr: np.ndarray) -> torch.Tensor:
        orig_h, orig_w = bgr.shape[:2]
        target_h, target_w = self.model_size

        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        if (orig_h, orig_w) != (target_h, target_w):
            rgb = cv2.resize(rgb, (target_w, target_h))

        img = rgb.astype(np.float32) / 255.0
        img = (img - self.mean) / self.std
        tensor = torch.from_numpy(img.transpose(2, 0, 1)).unsqueeze(0).to(self.device)
        return tensor

    def cb_image(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge: {e}')
            return

        orig_h, orig_w = bgr.shape[:2]
        tensor = self._preprocess(bgr)

        with torch.no_grad():
            outputs = self.model(tensor)
            logits  = outputs[0]

        # argmax → (0=background, 1=lane, 2=stopline)
        pred = logits.argmax(dim=1)[0].cpu().numpy().astype(np.uint8)

        # 원본 크기로 복원
        if pred.shape != (orig_h, orig_w):
            pred = cv2.resize(pred, (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)

        # class 1(차선)과 class 2(정지선)을 분리 publish.
        # ipm_lane_detection_model이 각각을 별도 point cloud로 변환해
        # PF가 차선 맵과 정지선 맵에 독립적으로 매칭한다.
        lane_mask = (pred == 1).astype(np.uint8) * 255
        stopline_mask = (pred == 2).astype(np.uint8) * 255

        lane_msg = self.bridge.cv2_to_imgmsg(lane_mask, encoding='mono8')
        lane_msg.header = msg.header
        self.pub_mask.publish(lane_msg)

        stopline_msg = self.bridge.cv2_to_imgmsg(stopline_mask, encoding='mono8')
        stopline_msg.header = msg.header
        self.pub_stopline_mask.publish(stopline_msg)


def main():
    import signal
    import threading
    import os

    rclpy.init()
    node = BiSeNetLaneNode()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    # spin을 별도 스레드에서 실행: 메인 스레드가 signal을 즉시 처리할 수 있게 함
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    def _shutdown(sig, frame):
        executor.shutdown(timeout_sec=1.0)
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
        os._exit(0)

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    spin_thread.join()


if __name__ == '__main__':
    main()
