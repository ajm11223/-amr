#!/usr/bin/env python3
"""detection_markers — /detections 를 RViz 마커로 시각화.

sensor_fusion의 /detections(DetectedObjectArray)를 구독해
visualization_msgs/MarkerArray(/detection_markers)로 발행한다.
RViz에서 Add -> MarkerArray -> Topic=/detection_markers 로 3D 검출 결과를 본다.

색상(source별):
  0 CAMERA_ONLY   파랑   (가까운 물체, depth 기반)
  1 LIDAR_REFINED 초록   (먼 물체, 라이다 거리)
  2 FUSED         주황   (중간, 혼합)
각 물체 = 구(위치) + 텍스트(클래스/거리).
"""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from amr_interfaces.msg import DetectedObjectArray

COLORS = {
    0: (0.20, 0.55, 0.95),   # CAMERA_ONLY - 파랑
    1: (0.30, 0.80, 0.35),   # LIDAR_REFINED - 초록
    2: (0.95, 0.60, 0.15),   # FUSED - 주황
}


class DetectionMarkers(Node):
    def __init__(self):
        super().__init__('detection_markers')
        self.sphere_size = self.declare_parameter('sphere_size', 0.3).value
        self.lifetime = self.declare_parameter('marker_lifetime', 0.5).value
        self.sub = self.create_subscription(
            DetectedObjectArray, '/detections', self._on_det, 10)
        self.pub = self.create_publisher(MarkerArray, '/detection_markers', 10)
        self.get_logger().info('detection_markers 시작: /detections -> /detection_markers')

    def _on_det(self, msg: DetectedObjectArray):
        arr = MarkerArray()
        # 이전 마커 전부 삭제(잔상 방지)
        clear = Marker()
        clear.header = msg.header
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for i, obj in enumerate(msg.objects):
            r, g, b = COLORS.get(obj.source, (0.7, 0.7, 0.7))

            # 위치 구
            m = Marker()
            m.header = msg.header
            m.ns = 'objects'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = obj.position
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = float(self.sphere_size)
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.85
            m.lifetime = rclpy.duration.Duration(seconds=self.lifetime).to_msg()
            arr.markers.append(m)

            # 라벨 텍스트
            t = Marker()
            t.header = msg.header
            t.ns = 'labels'
            t.id = i
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = obj.position.x
            t.pose.position.y = obj.position.y
            t.pose.position.z = obj.position.z + 0.35
            t.pose.orientation.w = 1.0
            t.scale.z = 0.2
            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 1.0, 1.0, 1.0
            name = obj.class_name if obj.class_name else str(obj.class_id)
            t.text = f'{name} {obj.distance:.1f}m'
            t.lifetime = rclpy.duration.Duration(seconds=self.lifetime).to_msg()
            arr.markers.append(t)

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = DetectionMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
