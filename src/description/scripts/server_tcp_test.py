#!/usr/bin/env python3
import json
import math
import socket

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


def quat_to_yaw_deg_clockwise(qx, qy, qz, qw) -> float:
    # ROS yaw(rad): CCW-positive
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw_rad = math.atan2(siny_cosp, cosy_cosp)

    yaw_deg_ccw = math.degrees(yaw_rad)
    yaw_deg_cw = -yaw_deg_ccw  # make clockwise-positive (doc-style)
    return yaw_deg_cw % 360.0


class TopicToTCP(Node):
    def __init__(self):
        super().__init__("topic_to_tcp_simple")

        # Params
        self.declare_parameter("pose_topic", "/global_pose")
        self.declare_parameter("server_host", "192.168.86.60")  # Gihoon PC
        self.declare_parameter("server_port", 5000)

        self.pose_topic = self.get_parameter("pose_topic").value
        self.host = self.get_parameter("server_host").value
        self.port = int(self.get_parameter("server_port").value)

        self.last_pose = None
        self.sock = None

        self.create_subscription(PoseStamped, self.pose_topic, self.cb_pose, 10)
        self.create_timer(1.0, self.tick)  # 1 Hz

        self.get_logger().info(
            f"Sub: {self.pose_topic} | TCP: {self.host}:{self.port} | 1Hz"
        )

    def cb_pose(self, msg: PoseStamped):
        self.last_pose = msg

    def connect_if_needed(self) -> bool:
        if self.sock:
            return True
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(3.0)
            s.connect((self.host, self.port))
            s.settimeout(None)
            self.sock = s
            self.get_logger().info("TCP connected")
            return True
        except Exception as e:
            self.get_logger().warn(f"TCP connect failed: {e}")
            self.sock = None
            return False

    def send_jsonl(self, obj: dict):
        # Send compact one-line JSON without newline delimiter.
        payload = json.dumps(obj, ensure_ascii=False, separators=(",", ":"))
        try:
            self.get_logger().info(f"TCP SEND: {payload}")
            self.sock.sendall(payload.encode("utf-8"))
        except Exception as e:
            self.get_logger().warn(f"TCP send failed: {e} | payload={payload}")
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def tick(self):
        if self.last_pose is None:
            return
        if not self.connect_if_needed():
            return

        x = float(self.last_pose.pose.position.x)
        y = float(self.last_pose.pose.position.y)
        q = self.last_pose.pose.orientation
        yaw_deg = quat_to_yaw_deg_clockwise(q.x, q.y, q.z, q.w)

        # 1) devicePos
        self.send_jsonl({
            "reqORinfo": "info",
            "type": "devicePos",
            "value1": x,
            "value2": y
        })

        # 2) deviceRot
        self.send_jsonl({
            "reqORinfo": "info",
            "type": "deviceRot",
            "value1": round(yaw_deg, 3)
        })


def main():
    rclpy.init()
    node = TopicToTCP()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.sock:
            try:
                node.sock.close()
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()