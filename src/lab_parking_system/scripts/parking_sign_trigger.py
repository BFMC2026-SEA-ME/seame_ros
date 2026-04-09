#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class ParkingSignTrigger(Node):
    def __init__(self) -> None:
        super().__init__("parking_sign_trigger")

        self.declare_parameter("input_topic", "/parking/sign")
        self.declare_parameter("output_topic", "/parking/sign_detected")

        self.input_topic = str(self.get_parameter("input_topic").value)
        self.output_topic = str(self.get_parameter("output_topic").value)

        self._pub = self.create_publisher(Bool, self.output_topic, 10)
        self._sub = self.create_subscription(Bool, self.input_topic, self._on_sign, 10)

        self.get_logger().info(
            f"parking_sign_trigger started: {self.input_topic} -> {self.output_topic} (true-only)"
        )

    def _on_sign(self, msg: Bool) -> None:
        if msg.data:
            self._pub.publish(Bool(data=True))


def main() -> None:
    rclpy.init()
    node = ParkingSignTrigger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
