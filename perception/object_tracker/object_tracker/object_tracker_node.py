#!/usr/bin/env python3
"""object_tracker — STUB 노드 (연결성 검증용).

입력: /detections (amr_interfaces/DetectedObjectArray)
출력: /tracks (amr_interfaces/TrackedObjectArray)

TODO(구현): 데이터 연관(association) + 트랙 관리 -> ID/속도 추정.
"""
import rclpy
from rclpy.node import Node
from amr_interfaces.msg import DetectedObjectArray, TrackedObjectArray


class ObjectTrackerNode(Node):
    def __init__(self):
        super().__init__('object_tracker_node')
        self.create_subscription(DetectedObjectArray, '/detections', self._on_det, 10)
        self.pub = self.create_publisher(TrackedObjectArray, '/tracks', 10)
        self.timer = self.create_timer(1.0, self._tick)
        self.get_logger().info('object_tracker_node (STUB) started')

    def _on_det(self, msg): pass

    def _tick(self):
        out = TrackedObjectArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
