#!/usr/bin/env python3
"""C단계 측정 전 — 타깃 후보가 측정에 쓸 만한지 확인.

물체를 놓고 10초 돌려보면 세 가지를 판정한다:
  - 카메라 검출률 90% 이상인가
  - 클래스가 한 가지로 안정적인가 (프레임마다 바뀌면 측정 중 검출이 끊긴다)
  - 라이다 클러스터 폭 변동이 15% 이내인가 (경계가 불안정한 물체 걸러냄)

사용:
    python3 check_target.py --distance 2.0 --duration 10
    python3 check_target.py                 # 가장 가까운 검출 기준

결과는 매번 check_target_results.csv 에 한 줄씩 append 된다(거리별 곡선용).
"""
import argparse, csv, math, os, sys, time
from collections import Counter
import statistics as st

try:
    import rclpy
    from rclpy.node import Node
    from amr_interfaces.msg import DetectedObjectArray
except ModuleNotFoundError as e:
    missing = e.name or str(e)
    print(f'필요한 ROS2 패키지를 찾지 못했습니다: {missing}', file=sys.stderr)
    print('먼저 아래 명령으로 워크스페이스를 source 하세요:', file=sys.stderr)
    print('  source ~/2026amr_ws/install/setup.bash', file=sys.stderr)
    sys.exit(1)


CSV = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'check_target_results.csv')
# 고정 컬럼. 검출이 없는 실행도 빈 칸으로 기록해야 P_det(d) 곡선에 구멍이 안 생긴다.
FIELDS = ['ts', 'label', 'distance', 'bearing_deg', 'roi', 'duration',
          'cam_frames', 'cam_hit_pct', 'lid_frames', 'lid_hit_pct', 'n_cam', 'n_lid',
          'conf_mean', 'conf_min', 'conf_sd', 'top_class', 'top_class_pct',
          'cam_r_mean', 'cam_r_sd', 'lid_w_mean', 'lid_w_sd', 'lid_r_mean', 'lid_r_sd',
          'ok']


def stat(v, f, nd):
    """표본이 모자라면 빈 칸. stdev 는 2개 이상일 때만."""
    if not v or (f is st.stdev and len(v) < 2):
        return None
    return round(f(v), nd)


def write_row(row):
    new = not os.path.exists(CSV)
    with open(CSV, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--duration', type=float, default=10.0)
    p.add_argument('--distance', type=float, default=None,
                   help='주면 그 위치 근처만 본다(m). 없으면 가장 가까운 검출')
    p.add_argument('--bearing', type=float, default=0.0, help='deg, 좌가 +')
    p.add_argument('--roi', type=float, default=0.8)
    p.add_argument('--label', default='target', help='CSV 에 남길 조건 이름')
    a = p.parse_args()

    nom = None
    if a.distance is not None:
        th = math.radians(a.bearing)
        nom = (a.distance * math.cos(th), a.distance * math.sin(th))

    rclpy.init(); n = Node('check_target')
    cls = Counter(); cam_tot = cam_hit = 0
    confs = []; cam_r = []
    lid_tot = lid_hit = 0; widths = []; lid_r = []
    last_cam = [None]          # --distance 없을 때 라이다 선택 기준

    def near(o):
        if nom is None:
            return True
        return math.hypot(o.position.x - nom[0], o.position.y - nom[1]) <= a.roi

    def on_cam(m):
        nonlocal cam_tot, cam_hit
        cam_tot += 1
        objs = [o for o in m.objects if near(o)]
        if not objs:
            return
        cam_hit += 1
        o = min(objs, key=lambda o: o.distance) if nom is None else \
            min(objs, key=lambda o: math.hypot(o.position.x-nom[0], o.position.y-nom[1]))
        cls[o.class_name] += 1; confs.append(o.confidence); cam_r.append(o.distance)
        last_cam[0] = (o.position.x, o.position.y)

    def on_lid(m):
        nonlocal lid_tot, lid_hit
        lid_tot += 1
        # 기준점: --distance 가 있으면 공칭 위치, 없으면 직전 카메라 검출 위치.
        # (여기서는 bias 가 아니라 안정성만 보므로 카메라 기준 선택이 무방)
        ref = nom if nom is not None else last_cam[0]
        if ref is None:
            return
        objs = [o for o in m.objects
                if math.hypot(o.position.x-ref[0], o.position.y-ref[1]) <= a.roi]
        if not objs:
            return
        lid_hit += 1
        o = min(objs, key=lambda o: math.hypot(o.position.x-ref[0], o.position.y-ref[1]))
        widths.append(o.bbox.size_x); lid_r.append(o.distance)

    n.create_subscription(DetectedObjectArray, '/detections', on_cam, 50)
    n.create_subscription(DetectedObjectArray, '/lidar_clusters', on_lid, 50)

    where = f'{a.distance}m/{a.bearing}° 근처' if nom else '가장 가까운 검출'
    print(f'{a.duration:.0f}초 확인 중... ({where})')
    t0 = time.time()
    while time.time() - t0 < a.duration:
        rclpy.spin_once(n, timeout_sec=0.1)

    print()
    print(f'  카메라 검출률 {100*cam_hit/max(1,cam_tot):5.1f}%   '
          f'라이다 포착률 {100*lid_hit/max(1,lid_tot):5.1f}%')
    if cls:
        print('  클래스 분포: ', end='')
        for k, v in cls.most_common():
            print(f'{k} {100*v/sum(cls.values()):.0f}%  ', end='')
        print()
        print(f'  confidence  평균 {st.mean(confs):.2f}  최소 {min(confs):.2f}')
        print(f'  카메라 거리 평균 {st.mean(cam_r):.3f} m'
              + (f'  σ={st.stdev(cam_r):.4f}' if len(cam_r) > 1 else ''))
    else:
        print('  ✗ 카메라 검출 없음')
    if widths:
        print(f'  라이다 폭   평균 {st.mean(widths):.3f} m'
              + (f'  σ={st.stdev(widths):.4f}' if len(widths) > 1 else ''))
        print(f'  라이다 거리 평균 {st.mean(lid_r):.3f} m'
              + (f'  σ={st.stdev(lid_r):.4f}' if len(lid_r) > 1 else ''))
    else:
        print('  ✗ 라이다 클러스터 없음')

    print()
    ok = True
    if cam_hit / max(1, cam_tot) < 0.9:
        print('  ⚠ 카메라 검출률 90% 미만 — 조명/각도/거리 조정'); ok = False
    if cls and cls.most_common(1)[0][1] / sum(cls.values()) < 0.9:
        print('  ⚠ 클래스가 흔들림 — 측정 중 검출이 끊길 수 있음'); ok = False
    if len(widths) > 1 and st.mean(widths) > 0 and st.stdev(widths)/st.mean(widths) > 0.15:
        print('  ⚠ 클러스터 폭 변동 15% 초과 — 경계가 불안정한 물체'); ok = False
    if ok and cls and widths:
        print('  ✓ 측정에 적합')

    top = cls.most_common(1)[0] if cls else None
    write_row({
        'ts': time.strftime('%Y-%m-%d %H:%M:%S'),
        'label': a.label, 'distance': a.distance, 'bearing_deg': a.bearing,
        'roi': a.roi, 'duration': a.duration,
        'cam_frames': cam_tot, 'cam_hit_pct': round(100*cam_hit/max(1, cam_tot), 1),
        'lid_frames': lid_tot, 'lid_hit_pct': round(100*lid_hit/max(1, lid_tot), 1),
        'n_cam': len(cam_r), 'n_lid': len(lid_r),
        'conf_mean': stat(confs, st.mean, 4), 'conf_min': round(min(confs), 4) if confs else None,
        'conf_sd': stat(confs, st.stdev, 4),
        'top_class': top[0] if top else None,
        'top_class_pct': round(100*top[1]/sum(cls.values()), 1) if top else None,
        'cam_r_mean': stat(cam_r, st.mean, 4), 'cam_r_sd': stat(cam_r, st.stdev, 4),
        'lid_w_mean': stat(widths, st.mean, 4), 'lid_w_sd': stat(widths, st.stdev, 4),
        'lid_r_mean': stat(lid_r, st.mean, 4), 'lid_r_sd': stat(lid_r, st.stdev, 4),
        'ok': int(bool(ok and cls and widths)),
    })
    print(f'\n  기록: {CSV}')
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
