#!/usr/bin/env python3
import json
import threading
import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped


class LocalizationSerialNode(Node):
    def __init__(self):
        super().__init__('localization_serial_node')

        self._serial_port = self.declare_parameter('serial_port', '/dev/ttyUSB0').value
        self._baud_rate = self.declare_parameter('baud_rate', 115200).value
        self._quality_threshold = self.declare_parameter('quality_threshold', 30).value
        self._gps_topic = self.declare_parameter('gps_topic', '/gps').value
        self._frame_id = self.declare_parameter('frame_id', 'map').value

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._pub = self.create_publisher(PoseWithCovarianceStamped, self._gps_topic, qos)

        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _open_serial(self):
        try:
            ser = serial.Serial(self._serial_port, self._baud_rate, timeout=1.0)
            self.get_logger().info(
                f'Opened {self._serial_port} at {self._baud_rate} baud'
            )
            return ser
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open {self._serial_port}: {e}')
            return None

    def _read_loop(self):
        ser = self._open_serial()
        if ser is None:
            return

        while rclpy.ok():
            try:
                raw = ser.readline()
                stamp = self.get_clock().now()  # 수신 직후 타임스탬프
                if not raw:
                    continue
                line = raw.decode('utf-8', errors='ignore').strip()
                if line:
                    self._process_line(line, stamp)
            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                break
            except Exception as e:
                self.get_logger().warn(f'Unexpected error: {e}')

        ser.close()

    def _process_line(self, line: str, stamp):
        try:
            data = json.loads(line)
        except json.JSONDecodeError:
            return

        x = data.get('x')
        y = data.get('y')
        quality = int(data.get('quality', 0))

        if x is None or y is None:
            return

        if quality < self._quality_threshold:
            return

        # quality 100 → sigma 0.05m, quality 0 → sigma 0.40m
        sigma = 0.05 + (1.0 - quality / 100.0) * 0.35
        cov = sigma ** 2

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self._frame_id
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = cov   # x 분산
        msg.pose.covariance[7] = cov   # y 분산
        msg.pose.covariance[35] = 0.1  # yaw 분산 (장치가 제공 안 함)

        self._pub.publish(msg)
        self.get_logger().debug(
            f'x={x:.3f} y={y:.3f} quality={quality} sigma={sigma:.3f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationSerialNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
