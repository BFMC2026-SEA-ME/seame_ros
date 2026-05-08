#!/usr/bin/env python3
"""
/lane_points_base 포인트 클라우드를 한 번 수신해서 x, y 분포를 출력.
차량을 차선 중앙에 세우고 실행하면 cam_y 바이어스 진단에 사용할 수 있다.

Usage:
  python3 decode_lane_points.py
"""
import struct
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class LanePointsDecoder(Node):
    def __init__(self):
        super().__init__('lane_points_decoder')
        self.sub = self.create_subscription(
            PointCloud2,
            '/lane_points_base',
            self._cb,
            10,
        )
        self.get_logger().info('Waiting for /lane_points_base ...')

    def _cb(self, msg: PointCloud2):
        raw = list(msg.data)
        n = len(raw) // msg.point_step

        y_vals, pos_y, neg_y = [], [], []
        print(f'\n총 {n}개 포인트  (frame: {msg.header.frame_id})\n')
        for i in range(n):
            o = i * msg.point_step
            x = struct.unpack_from('<f', bytes(raw[o:o + 4]))[0]
            y = struct.unpack_from('<f', bytes(raw[o + 4:o + 8]))[0]
            y_vals.append(y)
            if y > 0.02:
                pos_y.append(y)
            elif y < -0.02:
                neg_y.append(y)
            print(f'[{i:3d}] x={x:.3f}  y={y:+.4f}')

        print('\n--- 요약 ---')
        print(f'전체 y 평균    : {sum(y_vals) / len(y_vals):+.4f} m')
        if pos_y:
            print(f'좌측(+y) {len(pos_y):3d}개  평균 y = {sum(pos_y) / len(pos_y):+.4f} m')
        else:
            print('좌측(+y): 없음')
        if neg_y:
            print(f'우측(-y) {len(neg_y):3d}개  평균 y = {sum(neg_y) / len(neg_y):+.4f} m')
        else:
            print('우측(-y): 없음')
        if pos_y and neg_y:
            midpoint = (sum(pos_y) / len(pos_y) + sum(neg_y) / len(neg_y)) / 2
            print(f'좌우 중점      : {midpoint:+.4f} m  (0에 가까울수록 cam_y 정상)')

        raise SystemExit


def main():
    rclpy.init()
    node = LanePointsDecoder()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
