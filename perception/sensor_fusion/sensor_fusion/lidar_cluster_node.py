#!/usr/bin/env python3
"""lidar_cluster — 2D LaserScan 객체 클러스터링 (Adaptive Breakpoint Detector).

파이프라인:
  /scan (base_link 기준 병합 스캔)
    -> 유효점 추출 -> 극좌표->직교 변환
    -> ABD 분할(인접 점 거리 > D_max 면 끊음)
    -> 360° wraparound 병합
    -> min_points / max_width 필터
    -> cluster centroid -> DetectedObjectArray(/lidar_clusters)

목적:
  기존 sensor_fusion 의 LidarRefiner 는 "카메라가 준 방위각의 scan 거리를 조회"하는
  방식이라 라이다가 객체를 독립 검출하지 못했다(= Camera X + LiDAR O 불가).
  이 노드는 라이다 단독으로 (x_L, y_L) 을 만들어 그 제약을 없앤다.

알고리즘 — Adaptive Breakpoint Detector (Borges & Aldon 2004):
  D_max = r_{n-1} * sin(Δφ) / sin(λ - Δφ) + k*σ_r
  인접 두 점의 유클리드 거리가 D_max 를 넘으면 다른 물체로 판단해 끊는다.

  고정 임계값(DBSCAN 의 eps 등)을 쓰지 않는 이유: 점 간격이 거리에 비례해 벌어지므로
  (0.5° 스캔 기준 1m→8.7mm, 4m→34.9mm) 고정값은 원거리 객체를 조각낸다.
  위 식의 첫 항이 r 에 비례하므로 임계값이 자동으로 따라 커진다.

  σ_r 은 RPLIDAR S2 거리 정확도(±30mm) = FUSION_PLAN 의 σ_L 과 같은 값.
  → C단계 실측으로 σ_L 을 갱신하면 클러스터링 임계값도 같이 갱신된다.

  λ 는 최악의 표면 입사각 가정. 작을수록 관대(잘 안 끊김), 클수록 엄격.
  논문 기본 10° 는 선분 추출용이라 객체 분리에는 관대함(4m에서 301mm).
  기본값 20° → 4m에서 195mm (점간격 35mm 대비 충분, 객체 분리에 적당).

  λ 별 D_max (Δφ=0.5°, k=3, σ_r=0.03):
    r(m)  점간격    λ=10°   λ=20°   λ=30°
    1     8.7mm    0.143   0.116   0.108
    2     17.5mm   0.196   0.142   0.125
    4     34.9mm   0.301   0.195   0.161
    6     52.4mm   0.407   0.247   0.196

좌표계 주의:
  /scan 의 frame 은 base_link 가 아니라 **base_scan** 이다(scan_merge.yaml target_frame).
  base_scan = base_link 를 +z 0.177797 평행이동한 프레임(회전 없음, URDF base_scan_joint).
  회전이 없으므로 (x,y) 값 자체는 base_link 와 같지만, frame_id 를 그대로 흘리면
  카메라 검출(base_link)과 프레임이 어긋나고, 나중에 라이다 장착에 x/y 오프셋이
  생기면 조용히 깨진다. -> 이 노드가 명시적으로 target_frame(base_link)으로 변환한다.
  변환 후 position.z = 0.178 = 라이다 스캔 평면 높이(카메라와의 높이 편향 근거).

한계(현 구현):
  ABD 는 벽도 breakpoint 마다 조각내므로, max_width 보다 짧은 벽 조각은 객체로 남는다.
  카메라와의 association gating 이 이를 걸러내지만, LiDAR 단독 검출에서는 오검출이 된다.
  실환경 배포 시에는 직선 피팅 등 추가 필터가 필요(현 단계 범위 밖).
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import LaserScan
import tf2_ros
from tf2_geometry_msgs import do_transform_point

from amr_interfaces.msg import DetectedObject, DetectedObjectArray

SOURCE_LIDAR = 1  # DetectedObject.source: 1=LIDAR_REFINED

CLASS_ID_LIDAR = -1
CLASS_NAME_LIDAR = 'lidar_cluster'


class LidarClusterNode(Node):
    def __init__(self):
        super().__init__('lidar_cluster_node')

        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.clusters_topic = self.declare_parameter(
            'clusters_topic', '/lidar_clusters').value
        # 카메라 검출(/detections)과 같은 프레임으로 맞춘다. 빈 문자열이면 변환 안 함.
        self.target_frame = self.declare_parameter('target_frame', 'base_link').value

        # ABD 파라미터
        self.lambda_rad = math.radians(
            float(self.declare_parameter('lambda_deg', 20.0).value))
        self.sigma_r = float(self.declare_parameter('sigma_r', 0.03).value)
        self.sigma_mult = float(self.declare_parameter('sigma_mult', 3.0).value)
        # 인접 점 각도차가 이 배수(스캔 각분해능 기준)를 넘으면 무조건 끊음.
        # 유효점 사이에 무효점(inf/0)이 많이 낀 경우 = 실제로 떨어진 물체.
        self.max_gap_bins = float(
            self.declare_parameter('max_gap_bins', 3.0).value)

        # 클러스터 필터
        self.min_points = int(self.declare_parameter('min_points', 3).value)
        # 이보다 좁으면 노이즈/스펙클로 보고 버림. 근거리에서 min_points=3 은
        # 0.6m 기준 16mm 폭도 통과시키므로 폭 하한이 따로 필요하다.
        self.min_width = float(self.declare_parameter('min_width', 0.05).value)
        # 이보다 넓으면 벽/배경으로 보고 버림(객체가 아님)
        self.max_width = float(self.declare_parameter('max_width', 1.5).value)
        self.min_range = float(self.declare_parameter('min_range', 0.0).value)
        self.max_range = float(self.declare_parameter('max_range', 10.0).value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(
            DetectedObjectArray, self.clusters_topic, 10)
        self.create_subscription(
            LaserScan, self.scan_topic, self._on_scan, qos_profile_sensor_data)

        self.get_logger().info(
            f'lidar_cluster_node 시작: {self.scan_topic} -> {self.clusters_topic} '
            f'(frame={self.target_frame or "스캔 그대로"}, '
            f'λ={math.degrees(self.lambda_rad):.0f}°, σ_r={self.sigma_r}, '
            f'min_points={self.min_points}, '
            f'width={self.min_width}~{self.max_width}m)')

    # ------------------------------------------------------------------ #

    def _on_scan(self, msg: LaserScan):
        pts = self._valid_points(msg)
        if pts is None:
            self._publish([], msg)
            return
        ang, rng, xy = pts

        labels = self._segment(ang, rng, xy, msg.angle_increment)
        clusters = self._collect(labels, xy)
        self._publish(clusters, msg)

    def _valid_points(self, msg: LaserScan):
        """유효 점만 뽑아 (각도, 거리, xy) 반환. 없으면 None."""
        r = np.asarray(msg.ranges, dtype=np.float64)
        n = r.size
        if n == 0:
            return None
        idx = np.arange(n)
        ang = msg.angle_min + idx * msg.angle_increment

        lo = max(msg.range_min, self.min_range)
        hi = min(msg.range_max, self.max_range)
        ok = np.isfinite(r) & (r >= lo) & (r <= hi)
        if not np.any(ok):
            return None

        ang, r = ang[ok], r[ok]
        xy = np.stack((r * np.cos(ang), r * np.sin(ang)), axis=1)
        return ang, r, xy

    def _segment(self, ang, rng, xy, angle_increment):
        """ABD 분할 -> 각 점의 클러스터 라벨(0..k-1) 반환."""
        n = ang.size
        if n == 1:
            return np.zeros(1, dtype=np.int64)

        # 인접 유효점 사이의 각도차/거리. 무효점을 건너뛴 경우 dphi 가 커진다.
        dphi = np.diff(ang)
        dist = np.linalg.norm(np.diff(xy, axis=0), axis=1)

        # sin(λ - Δφ) 가 0 이하가 되면 식이 무의미 -> 무조건 끊음.
        gap_limit = self.max_gap_bins * abs(angle_increment)
        forced = (dphi >= self.lambda_rad) | (dphi > gap_limit)

        denom = np.sin(self.lambda_rad - dphi)
        with np.errstate(divide='ignore', invalid='ignore'):
            d_max = rng[:-1] * np.sin(dphi) / denom + self.sigma_mult * self.sigma_r
        d_max = np.where(np.isfinite(d_max), d_max, 0.0)

        brk = forced | (dist > d_max)
        labels = np.concatenate(([0], np.cumsum(brk)))

        # 360° wraparound: 마지막 점과 첫 점이 실제로 이어져 있으면 같은 클러스터.
        if labels[-1] != labels[0] and n >= 2:
            dphi_w = (ang[0] + 2.0 * math.pi) - ang[-1]
            if 0.0 < dphi_w < min(self.lambda_rad, gap_limit):
                d_w = float(np.linalg.norm(xy[0] - xy[-1]))
                dmax_w = (rng[-1] * math.sin(dphi_w) / math.sin(self.lambda_rad - dphi_w)
                          + self.sigma_mult * self.sigma_r)
                if d_w <= dmax_w:
                    labels[labels == labels[-1]] = labels[0]
        return labels

    def _collect(self, labels, xy):
        """라벨별 centroid/폭 계산 + 필터. [(cx, cy, width, count), ...] 반환."""
        out = []
        for lab in np.unique(labels):
            m = labels == lab
            cnt = int(np.count_nonzero(m))
            if cnt < self.min_points:
                continue
            pts = xy[m]
            c = pts.mean(axis=0)
            # 폭 = centroid 로부터 최대 거리의 2배(굽은 표면도 반영)
            width = 2.0 * float(np.max(np.linalg.norm(pts - c, axis=1)))
            if width > self.max_width:
                continue  # 벽/배경
            if width < self.min_width:
                continue  # 노이즈/스펙클
            out.append((float(c[0]), float(c[1]), width, cnt))
        return out

    def _lookup_tf(self, msg: LaserScan):
        """스캔 프레임 -> target_frame 변환. 불필요/실패면 None."""
        if not self.target_frame or self.target_frame == msg.header.frame_id:
            return None
        try:
            return self.tf_buffer.lookup_transform(
                self.target_frame, msg.header.frame_id, rclpy.time.Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            self.get_logger().warn(
                f'TF {self.target_frame}<-{msg.header.frame_id} 없음 -> 스캔 프레임 그대로 발행',
                throttle_duration_sec=5.0)
            return None

    def _publish(self, clusters, msg: LaserScan):
        tf = self._lookup_tf(msg)
        out_frame = self.target_frame if tf is not None else msg.header.frame_id

        arr = DetectedObjectArray()
        arr.header.stamp = msg.header.stamp
        arr.header.frame_id = out_frame

        for cx, cy, width, _cnt in clusters:
            z = 0.0
            if tf is not None:
                p = PointStamped()
                p.header = msg.header
                p.point.x, p.point.y, p.point.z = cx, cy, 0.0
                pt = do_transform_point(p, tf).point
                cx, cy, z = pt.x, pt.y, pt.z

            o = DetectedObject()
            o.header.stamp = msg.header.stamp
            o.header.frame_id = out_frame
            o.class_id = CLASS_ID_LIDAR
            o.class_name = CLASS_NAME_LIDAR
            o.confidence = 1.0
            # NOTE: 카메라 검출은 bbox 가 '픽셀'이지만, 라이다 클러스터는 픽셀이 없으므로
            # size_x 에 '미터' 단위 클러스터 폭을 싣는다(벽 필터링·디버깅용).
            # center 는 0 으로 둔다 — 위치는 position 필드가 갖는다.
            o.bbox.size_x = width
            o.bbox.size_y = 0.0
            o.position.x = cx
            o.position.y = cy
            o.position.z = z  # 라이다 스캔 평면 높이(base_link 기준 0.178)
            o.distance = float(math.hypot(cx, cy))
            o.source = SOURCE_LIDAR
            arr.objects.append(o)

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = LidarClusterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
