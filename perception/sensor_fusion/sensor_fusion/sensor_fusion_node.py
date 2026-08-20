#!/usr/bin/env python3
"""sensor_fusion — RGB-D 중심 검출 + 라이다 거리보정(거리별 late fusion).

파이프라인:
  color + aligned_depth 시간동기화(message_filters)
    -> YOLO(OpenVINO) 2D 검출            [YoloOpenVINODetector]
    -> bbox 중심 depth 샘플 -> camera_info(K)로 3D 역투영(camera optical frame)
    -> TF로 target_frame(base_link) 변환
    -> [Phase 3] LidarRefiner: 물체 방위각의 /scan 거리로 보정
         가까움(<near) 카메라 / 중간 혼합 / 멀리(>far) 라이다
    -> DetectedObjectArray(/detections) 발행

거리별 융합 이유:
  깊이 카메라는 방위각(각도)은 항상 정확하나 거리는 멀수록 오차가 큼(∝거리²).
  2D 라이다는 평면내에서 거리가 매우 정확(원거리도). 방향=카메라, 거리=상황별 선택.

전제:
  realsense align_depth.enable:=true (depth가 color에 픽셀정렬).
  robot_state_publisher가 base_link<-camera optical TF 발행.
  /scan 은 base_link 기준 단일 스캔(dual_scan_merger 출력).
"""
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import message_filters
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo, LaserScan
from geometry_msgs.msg import PointStamped
import tf2_ros
from tf2_geometry_msgs import do_transform_point

from amr_interfaces.msg import DetectedObject, DetectedObjectArray

SOURCE_CAMERA_ONLY = 0
SOURCE_LIDAR_REFINED = 1
SOURCE_FUSED = 2


class LidarRefiner:
    """거리별 late fusion — 카메라 3D 위치의 '거리'를 라이다로 보정.

    입력 /scan 은 base_link 기준 단일 스캔(dual_scan_merger 출력).
    카메라가 준 방위각(각도)은 신뢰하고, 그 방위각의 라이다 거리를 참조해
    가까움=카메라 / 중간=혼합 / 멀리=라이다 로 물체까지의 '거리'를 결정한다.

    파라미터:
      near_thresh : 이 거리 이내는 카메라만(3D 정확). 기본 4.0 m
      far_thresh  : 이 거리 이상은 라이다만. 기본 6.0 m
      gate        : |라이다거리-카메라거리| 가 이보다 크면 라이다가 다른 물체(벽 등)
                    로 보고 무시. 기본 1.5 m
    """

    def __init__(self, node: Node, scan_topic, near_thresh, far_thresh, gate,
                 window_deg=2.0):
        self.node = node
        self.near = near_thresh
        self.far = far_thresh
        self.gate = gate
        self.window = math.radians(window_deg)
        self.scan = None
        node.create_subscription(
            LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, msg):
        self.scan = msg

    def _range_at(self, bearing):
        """base_link 기준 방위각(rad)의 라이다 거리(m). 유효 없으면 None."""
        s = self.scan
        if s is None:
            return None
        if bearing < s.angle_min or bearing > s.angle_max:
            return None
        n = len(s.ranges)
        half = max(1, int(round(self.window / s.angle_increment)))
        c = int(round((bearing - s.angle_min) / s.angle_increment))
        best = None
        for i in range(c - half, c + half + 1):
            if 0 <= i < n:
                r = s.ranges[i]
                if math.isfinite(r) and s.range_min <= r <= s.range_max:
                    best = r if best is None else min(best, r)
        return best

    def refine(self, x, y, z):
        """카메라 base_link 위치(x,y,z) -> (위치, source, 거리) 보정.

        방위각/고도각은 유지하고 반경(거리)만 near/far 규칙으로 조정.
        """
        r_cam = math.hypot(x, y)
        if r_cam < 1e-3:
            return (x, y, z), SOURCE_CAMERA_ONLY, r_cam
        bearing = math.atan2(y, x)
        r_lidar = self._range_at(bearing)

        # 가까움 or 라이다 정보 없음 -> 카메라 그대로(3D 정확)
        if r_cam <= self.near or r_lidar is None:
            return (x, y, z), SOURCE_CAMERA_ONLY, r_cam
        # 라이다가 다른 물체(벽 등)를 본 경우 -> 신뢰 안 함
        if abs(r_lidar - r_cam) > self.gate:
            return (x, y, z), SOURCE_CAMERA_ONLY, r_cam

        # 혼합 가중치 w: near에서 0(카메라), far에서 1(라이다)
        w = (r_cam - self.near) / max(1e-6, self.far - self.near)
        w = min(1.0, max(0.0, w))
        r_final = (1.0 - w) * r_cam + w * r_lidar
        scale = r_final / r_cam  # 방위각·고도각 유지한 채 거리만 교체
        src = SOURCE_LIDAR_REFINED if w >= 0.999 else SOURCE_FUSED
        return (x * scale, y * scale, z * scale), src, r_final


class YoloOpenVINODetector:
    """YOLO 검출기 - OpenVINO IR(.xml/.bin) 직접 추론.

    NUC(Intel Core Ultra, NVIDIA 없음)에서 실행하려면 모델을 OpenVINO로 export:
      python3 scripts/export_yolo_openvino.py   (-> yolo11n_openvino_model/)
      그리고 파라미터 yolo_model_path 를 그 폴더로 지정.

    OpenVINO 런타임이나 모델 폴더가 없으면 안전하게 STUB(빈 검출)로 동작.
    detect(bgr) -> [{class_id, class_name, confidence, cx, cy, w, h}] (픽셀).
    """

    def __init__(self, node: Node, model_path, conf, imgsz, class_filter,
                 device='AUTO', iou=0.45):
        self.node = node
        self.conf = float(conf)
        self.imgsz = int(imgsz)
        self.iou = float(iou)
        self.class_filter = set(int(c) for c in class_filter) if class_filter else None
        self.compiled = None
        self.input_layer = None
        self.output_layer = None
        self.input_h = self.imgsz
        self.input_w = self.imgsz
        self.names = {}

        try:
            import openvino as ov
        except ImportError:
            node.get_logger().warn(
                'openvino 미설치 -> YOLO STUB(빈 검출). '
                'NUC에서 OpenVINO 런타임 설치 후 사용.')
            return

        xml_path = self._resolve_model_xml(model_path)
        if xml_path is None:
            node.get_logger().warn(
                f'YOLO OpenVINO 모델 없음({model_path}) -> STUB. '
                'scripts/export_yolo_openvino.py 로 생성하세요.')
            return

        try:
            core = ov.Core()
            model = core.read_model(str(xml_path))
            shape = list(model.inputs[0].shape)
            self._set_input_size_from_shape(shape)
            self.compiled = core.compile_model(model, device)
            self.input_layer = self.compiled.input(0)
            self.output_layer = self.compiled.output(0)
            self.names = self._load_names(xml_path)
            node.get_logger().info(
                f'YOLO(OpenVINO) 로드 완료: {xml_path} '
                f'({device}, input={self.input_w}x{self.input_h})')
        except Exception as e:
            if device != 'CPU':
                self._compile_cpu_fallback(ov, xml_path, e)
            else:
                node.get_logger().error(f'YOLO OpenVINO 로드 실패 -> STUB: {e}')
                self.compiled = None

    def _compile_cpu_fallback(self, ov, xml_path, first_error):
        try:
            core = ov.Core()
            model = core.read_model(str(xml_path))
            shape = list(model.inputs[0].shape)
            self._set_input_size_from_shape(shape)
            self.compiled = core.compile_model(model, 'CPU')
            self.input_layer = self.compiled.input(0)
            self.output_layer = self.compiled.output(0)
            self.names = self._load_names(xml_path)
            self.node.get_logger().warn(
                f'OpenVINO {first_error} -> CPU로 재시도 성공: {xml_path}')
        except Exception as e:
            self.node.get_logger().error(
                f'YOLO OpenVINO 로드 실패 -> STUB: {first_error}; CPU fallback도 실패: {e}')
            self.compiled = None

    def _set_input_size_from_shape(self, shape):
        if len(shape) != 4:
            return
        h_dim, w_dim = shape[2], shape[3]
        if not getattr(h_dim, 'is_static', True) or not getattr(w_dim, 'is_static', True):
            return
        try:
            self.input_h = int(h_dim)
            self.input_w = int(w_dim)
        except TypeError:
            pass

    @staticmethod
    def _resolve_model_xml(model_path):
        if not model_path:
            return None
        path = Path(str(model_path)).expanduser()
        if path.is_file() and path.suffix == '.xml':
            return path
        if path.is_dir():
            preferred = path / 'yolo11n.xml'
            if preferred.exists():
                return preferred
            xmls = sorted(path.glob('*.xml'))
            if xmls:
                return xmls[0]
        return None

    def _load_names(self, xml_path):
        metadata = xml_path.with_name('metadata.yaml')
        if not metadata.exists():
            return {}
        try:
            import yaml
            data = yaml.safe_load(metadata.read_text()) or {}
            names = data.get('names', {}) or {}
            return {int(k): str(v) for k, v in names.items()}
        except Exception as e:
            self.node.get_logger().warn(f'YOLO metadata 읽기 실패({metadata}): {e}')
            return {}

    def detect(self, bgr):
        if self.compiled is None:
            return []

        blob, scale, pad_x, pad_y = self._preprocess(bgr)
        raw = self.compiled([blob])[self.output_layer]
        pred = self._normalize_output(raw)
        if pred is None or pred.shape[1] < 5:
            return []

        boxes = pred[:, :4]
        scores = pred[:, 4:]
        class_ids = np.argmax(scores, axis=1)
        confs = scores[np.arange(scores.shape[0]), class_ids]

        keep = confs >= self.conf
        if self.class_filter is not None:
            keep &= np.isin(class_ids, list(self.class_filter))
        if not np.any(keep):
            return []

        boxes = boxes[keep]
        confs = confs[keep]
        class_ids = class_ids[keep]
        boxes_xyxy = self._xywh_to_xyxy_original(boxes, scale, pad_x, pad_y, bgr.shape)
        keep_idx = self._classwise_nms(boxes_xyxy, confs, class_ids)

        dets = []
        for i in keep_idx:
            x1, y1, x2, y2 = boxes_xyxy[i]
            w = x2 - x1
            h = y2 - y1
            cls = int(class_ids[i])
            dets.append({
                'class_id': cls,
                'class_name': str(self.names.get(cls, cls)),
                'confidence': float(confs[i]),
                'cx': float(x1 + w / 2.0),
                'cy': float(y1 + h / 2.0),
                'w': float(w),
                'h': float(h),
            })
        return dets

    def _preprocess(self, bgr):
        h, w = bgr.shape[:2]
        scale = min(self.input_w / w, self.input_h / h)
        new_w = int(round(w * scale))
        new_h = int(round(h * scale))
        resized = cv2.resize(bgr, (new_w, new_h), interpolation=cv2.INTER_LINEAR)

        canvas = np.full((self.input_h, self.input_w, 3), 114, dtype=np.uint8)
        pad_x = (self.input_w - new_w) // 2
        pad_y = (self.input_h - new_h) // 2
        canvas[pad_y:pad_y + new_h, pad_x:pad_x + new_w] = resized

        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        blob = rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        return blob, scale, pad_x, pad_y

    @staticmethod
    def _normalize_output(raw):
        pred = np.asarray(raw)
        if pred.ndim == 3:
            pred = pred[0]
        if pred.ndim != 2:
            return None
        # YOLOv8/11 OpenVINO export without NMS is usually [84, 8400].
        if pred.shape[0] < pred.shape[1] and pred.shape[0] <= 256:
            pred = pred.T
        return pred

    @staticmethod
    def _xywh_to_xyxy_original(boxes, scale, pad_x, pad_y, image_shape):
        h, w = image_shape[:2]
        x, y, bw, bh = boxes.T
        x1 = (x - bw / 2.0 - pad_x) / scale
        y1 = (y - bh / 2.0 - pad_y) / scale
        x2 = (x + bw / 2.0 - pad_x) / scale
        y2 = (y + bh / 2.0 - pad_y) / scale
        out = np.stack((x1, y1, x2, y2), axis=1)
        out[:, [0, 2]] = np.clip(out[:, [0, 2]], 0, w - 1)
        out[:, [1, 3]] = np.clip(out[:, [1, 3]], 0, h - 1)
        return out

    def _classwise_nms(self, boxes, scores, class_ids):
        keep = []
        for cls in np.unique(class_ids):
            idxs = np.where(class_ids == cls)[0]
            keep.extend(idxs[self._nms(boxes[idxs], scores[idxs])].tolist())
        keep.sort(key=lambda i: float(scores[i]), reverse=True)
        return keep

    def _nms(self, boxes, scores):
        if boxes.size == 0:
            return np.empty((0,), dtype=np.int64)
        x1, y1, x2, y2 = boxes.T
        areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
        order = scores.argsort()[::-1]
        keep = []
        while order.size > 0:
            i = order[0]
            keep.append(i)
            if order.size == 1:
                break
            rest = order[1:]
            xx1 = np.maximum(x1[i], x1[rest])
            yy1 = np.maximum(y1[i], y1[rest])
            xx2 = np.minimum(x2[i], x2[rest])
            yy2 = np.minimum(y2[i], y2[rest])
            inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
            union = areas[i] + areas[rest] - inter
            iou = np.divide(inter, union, out=np.zeros_like(inter), where=union > 0)
            order = rest[iou <= self.iou]
        return np.asarray(keep, dtype=np.int64)

class SensorFusionNode(Node):
    def __init__(self):
        super().__init__('sensor_fusion_node')

        self.color_topic = self.declare_parameter(
            'color_topic', '/camera/color/image_raw').value
        self.depth_topic = self.declare_parameter(
            'depth_topic', '/camera/aligned_depth_to_color/image_raw').value
        self.info_topic = self.declare_parameter(
            'camera_info_topic', '/camera/color/camera_info').value
        self.target_frame = self.declare_parameter('target_frame', 'base_link').value
        self.detections_topic = self.declare_parameter(
            'detections_topic', '/detections').value
        self.depth_scale = self.declare_parameter('depth_scale', 0.001).value  # mm->m
        self.sync_slop = self.declare_parameter('sync_slop', 0.05).value
        self.sample_win = int(self.declare_parameter('depth_sample_window', 5).value)
        # 검증용: YOLO 없이 영상 중앙에 가짜 박스 1개 주입(파이프라인 테스트)
        self.debug_center_box = bool(
            self.declare_parameter('debug_center_box', False).value)
        # Phase 3: 라이다 거리보정(거리별 late fusion)
        self.use_lidar_refine = bool(
            self.declare_parameter('use_lidar_refine', True).value)
        scan_topic = self.declare_parameter('scan_topic', '/scan').value
        near_thresh = self.declare_parameter('lidar_near_thresh', 4.0).value
        far_thresh = self.declare_parameter('lidar_far_thresh', 6.0).value
        lidar_gate = self.declare_parameter('lidar_gate', 1.5).value
        # YOLO(OpenVINO)
        yolo_model = self.declare_parameter('yolo_model_path', 'yolo11n_openvino_model').value
        yolo_conf = self.declare_parameter('yolo_conf', 0.4).value
        yolo_imgsz = int(self.declare_parameter('yolo_imgsz', 640).value)
        yolo_iou = float(self.declare_parameter('yolo_iou', 0.45).value)
        openvino_device = self.declare_parameter('openvino_device', 'AUTO').value
        yolo_classes = list(self.declare_parameter('yolo_classes', []).value)

        self.bridge = CvBridge()
        self.detector = YoloOpenVINODetector(
            self, yolo_model, yolo_conf, yolo_imgsz, yolo_classes,
            openvino_device, yolo_iou)
        self.K = None  # 카메라 내부행렬 (3x3)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.refiner = (LidarRefiner(self, scan_topic, near_thresh, far_thresh, lidar_gate)
                        if self.use_lidar_refine else None)

        self.create_subscription(
            CameraInfo, self.info_topic, self._on_info, qos_profile_sensor_data)

        color_sub = message_filters.Subscriber(
            self, Image, self.color_topic, qos_profile=qos_profile_sensor_data)
        depth_sub = message_filters.Subscriber(
            self, Image, self.depth_topic, qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [color_sub, depth_sub], queue_size=10, slop=self.sync_slop)
        self.sync.registerCallback(self._on_pair)

        self.pub = self.create_publisher(DetectedObjectArray, self.detections_topic, 10)
        self.get_logger().info(
            f'sensor_fusion_node 시작: color={self.color_topic}, '
            f'depth={self.depth_topic} -> {self.detections_topic}')

    def _on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def _on_pair(self, color_msg: Image, depth_msg: Image):
        if self.K is None:
            self.get_logger().warn('camera_info 대기 중...', throttle_duration_sec=5.0)
            return

        bgr = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg)  # 16UC1(mm) 등 원본 인코딩

        dets = self.detector.detect(bgr)
        if self.debug_center_box and not dets:
            h, w = bgr.shape[:2]
            dets = [{'class_id': -1, 'class_name': 'debug', 'confidence': 1.0,
                     'cx': w / 2.0, 'cy': h / 2.0, 'w': 40.0, 'h': 40.0}]

        out = DetectedObjectArray()
        # 위치는 target_frame(base_link) 기준이므로 헤더도 그 프레임으로.
        out.header.stamp = depth_msg.header.stamp
        out.header.frame_id = self.target_frame

        for d in dets:
            z = self._sample_depth(depth, d['cx'], d['cy'])
            if z is None:
                continue  # 유효 depth 없음(0.6m 이내 등)
            obj = self._build_object(d, z, depth_msg.header)
            if obj is not None:
                out.objects.append(obj)

        self.pub.publish(out)

    def _sample_depth(self, depth, cx, cy):
        """bbox 중심 주변 창의 유효 depth 중앙값(m). 유효값 없으면 None."""
        h, w = depth.shape[:2]
        u, v = int(round(cx)), int(round(cy))
        if not (0 <= u < w and 0 <= v < h):
            return None
        r = self.sample_win
        patch = depth[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1].astype(np.float64)
        patch = patch[patch > 0]  # 0 = 무효
        if patch.size == 0:
            return None
        return float(np.median(patch)) * self.depth_scale

    def _deproject(self, u, v, z):
        """픽셀(u,v)+깊이 z -> optical frame 3D (x우, y하, z전방)."""
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx0, cy0 = self.K[0, 2], self.K[1, 2]
        x = (u - cx0) * z / fx
        y = (v - cy0) * z / fy
        return x, y, z

    def _build_object(self, d, z, header):
        x, y, zc = self._deproject(d['cx'], d['cy'], z)

        pt = PointStamped()
        pt.header = header
        pt.point.x, pt.point.y, pt.point.z = x, y, zc
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, header.frame_id, rclpy.time.Time())
            pt_t = do_transform_point(pt, tf)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            self.get_logger().warn(
                f'TF {self.target_frame}<-{header.frame_id} 없음',
                throttle_duration_sec=5.0)
            return None

        obj = DetectedObject()
        obj.header.stamp = header.stamp          # 카메라 stamp 유지
        obj.header.frame_id = self.target_frame  # 위치는 base_link 기준
        obj.class_id = int(d['class_id'])
        obj.class_name = str(d.get('class_name', ''))
        obj.confidence = float(d.get('confidence', 0.0))
        obj.bbox.center.position.x = float(d['cx'])
        obj.bbox.center.position.y = float(d['cy'])
        obj.bbox.size_x = float(d['w'])
        obj.bbox.size_y = float(d['h'])

        px, py, pz = pt_t.point.x, pt_t.point.y, pt_t.point.z
        if self.refiner is not None:
            (px, py, pz), source, dist = self.refiner.refine(px, py, pz)
        else:
            source, dist = SOURCE_CAMERA_ONLY, math.hypot(px, py)

        obj.position.x, obj.position.y, obj.position.z = px, py, pz
        obj.distance = float(dist)   # base_link 기준 수평거리(m)
        obj.source = source
        return obj


def main(args=None):
    rclpy.init(args=args)
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
