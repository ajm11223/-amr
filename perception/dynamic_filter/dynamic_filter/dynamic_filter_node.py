#!/usr/bin/env python3
"""dynamic_filter — STUB 노드 (연결성 검증용).

입력: /scan (sensor_msgs/LaserScan), /tracks (amr_interfaces/TrackedObjectArray)
출력: /scan_static (sensor_msgs/LaserScan)  # 동적 물체 제거 후

TODO(구현): 동적 트랙 영역의 scan 포인트 제거 -> slam_toolbox 입력으로 사용.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from amr_interfaces.msg import TrackedObjectArray


class DynamicFilterNode(Node):
    def __init__(self):
        super().__init__('dynamic_filter_node')
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.create_subscription(TrackedObjectArray, '/tracks', self._on_tracks, 10)
        self.pub = self.create_publisher(LaserScan, '/scan_static', 10)
        self.get_logger().info('dynamic_filter_node (STUB) started')

    def _on_tracks(self, msg): pass

    def _on_scan(self, msg):
        # STUB: 통과(passthrough). 실제 구현에서 동적 포인트 제거.
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
