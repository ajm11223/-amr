#!/usr/bin/env python3
"""motion_predictor — STUB 노드 (연결성 검증용).

입력: /tracks (amr_interfaces/TrackedObjectArray)
출력: /predictions (amr_interfaces/ObjectPredictionArray)

TODO(구현): EKF 기반 미래 궤적 예측(time_offsets별 pose).
"""
import rclpy
from rclpy.node import Node
from amr_interfaces.msg import TrackedObjectArray, ObjectPredictionArray


class MotionPredictorNode(Node):
    def __init__(self):
        super().__init__('motion_predictor_node')
        self.create_subscription(TrackedObjectArray, '/tracks', self._on_tracks, 10)
        self.pub = self.create_publisher(ObjectPredictionArray, '/predictions', 10)
        self.timer = self.create_timer(1.0, self._tick)
        self.get_logger().info('motion_predictor_node (STUB) started')

    def _on_tracks(self, msg): pass

    def _tick(self):
        out = ObjectPredictionArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MotionPredictorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
