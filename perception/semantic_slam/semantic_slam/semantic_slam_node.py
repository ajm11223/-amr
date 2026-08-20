#!/usr/bin/env python3
"""semantic_slam — STUB 노드 (연결성 검증용).

입력: /scan_static (sensor_msgs/LaserScan)
출력: /map (nav_msgs/OccupancyGrid)

주의: 실제 SLAM 백본은 slam_toolbox(2D)가 담당한다. 이 stub은
연결성 검증 및 semantic layer 확장 지점을 표시하기 위한 자리표시자.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid


class SemanticSlamNode(Node):
    def __init__(self):
        super().__init__('semantic_slam_node')
        self.create_subscription(LaserScan, '/scan_static', self._on_scan, 10)
        self.pub = self.create_publisher(OccupancyGrid, '/map', 10)
        self.timer = self.create_timer(2.0, self._tick)
        self.get_logger().info('semantic_slam_node (STUB) started')

    def _on_scan(self, msg): pass

    def _tick(self):
        out = OccupancyGrid()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SemanticSlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
