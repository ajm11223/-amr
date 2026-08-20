#!/usr/bin/env python3
"""C단계 측정 — 카메라/라이다 각각의 σ(d) 와 센서간 bias 를 실측.

핵심 설계: 두 센서의 타깃을 **서로를 참조하지 않고 독립적으로** 선택한다.
  선택 기준 = 사용자가 아는 공칭 위치(--distance, --bearing)로부터의 거리.
  상대 센서 위치 기준으로 고르면(= 최근접 매칭) "가장 덜 어긋난 것"을 고르는 셈이라
  측정하려는 bias 가 측정 방법에 의해 지워진다(순환논리).
  따라서 d_CL 은 필터 조건이 아니라 **측정 결과**로 출력한다(→ d_gate 결정 근거).
  σ 도 각 센서의 전체 표본에서 계산해 gate 에 의한 꼬리 잘림이 없다.

전제(중요): 타깃 주변 반경 --roi 안에 다른 물체가 없어야 한다.
  그래야 공칭 위치 기준 선택이 곧 올바른 association 이 된다.
  → association 을 알고리즘이 아니라 실험 설계로 보장하는 것.

사용법 (스택 실행 중):
    python3 measure_c.py --distance 2.0 --duration 30 --label suitcase
    python3 measure_c.py --distance 2.0 --bearing -30 --duration 30 --label suitcase_L30
"""
import argparse
import csv
import math
import os
import statistics as st
import time

import rclpy
from rclpy.node import Node
from amr_interfaces.msg import DetectedObjectArray

CSV = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'measure_c_results.csv')


def polar(o):
    return math.hypot(o.position.x, o.position.y), math.atan2(o.position.y, o.position.x)


class Collector(Node):
    def __init__(self, a):
        super().__init__('measure_c')
        self.a = a
        th = math.radians(a.bearing)
        self.nom = (a.distance * math.cos(th), a.distance * math.sin(th))

        self.cam = []      # (t, r, th)  — 독립 선택
        self.lid = []
        self.cam_frames = self.lid_frames = 0
        self.cam_hit = self.lid_hit = 0

        self.create_subscription(DetectedObjectArray, '/lidar_clusters', self._on_lidar, 50)
        self.create_subscription(DetectedObjectArray, '/detections', self._on_cam, 50)

    @staticmethod
    def _t(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _pick(self, msg):
        """공칭 위치에 가장 가까운 객체. ROI 밖이면 None."""
        if not msg.objects:
            return None
        best = min(msg.objects,
                   key=lambda o: math.hypot(o.position.x - self.nom[0],
                                            o.position.y - self.nom[1]))
        if math.hypot(best.position.x - self.nom[0],
                      best.position.y - self.nom[1]) > self.a.roi:
            return None
        return best

    def _on_cam(self, msg):
        self.cam_frames += 1
        o = self._pick(msg)
        if o is not None:
            self.cam_hit += 1
            r, th = polar(o)
            self.cam.append((self._t(msg), r, th))

    def _on_lidar(self, msg):
        self.lid_frames += 1
        o = self._pick(msg)
        if o is not None:
            self.lid_hit += 1
            r, th = polar(o)
            self.lid.append((self._t(msg), r, th))


def pair(cam, lid, max_dt):
    """시간 최근접 짝짓기. bias 계산용."""
    out = []
    for tc, rc, thc in cam:
        if not lid:
            break
        tl, rl, thl = min(lid, key=lambda s: abs(s[0] - tc))
        if abs(tl - tc) <= max_dt:
            out.append((rc, thc, rl, thl, abs(tl - tc)))
    return out


def summarize(a, c):
    nc, nl = len(c.cam), len(c.lid)
    print()
    print('=' * 66)
    print(f'  {a.label}   공칭 {a.distance} m / {a.bearing}°   ROI {a.roi} m')
    print('=' * 66)
    print(f'  타깃 포착률   카메라 {100*c.cam_hit/max(1,c.cam_frames):5.1f}% ({nc}샘플)   '
          f'라이다 {100*c.lid_hit/max(1,c.lid_frames):5.1f}% ({nl}샘플)')

    if nc < 10 or nl < 10:
        print('  ✗ 샘플 부족(<10). 타깃 배치·거리·ROI 확인 필요.')
        return None
    if c.cam_hit / max(1, c.cam_frames) < 0.7 or c.lid_hit / max(1, c.lid_frames) < 0.7:
        print('  ⚠ 포착률 70% 미만 — 결과 신뢰도 낮음. 주변 정리 후 재측정 권장.')

    rC = [s[1] for s in c.cam]; thC = [s[2] for s in c.cam]
    rL = [s[1] for s in c.lid]; thL = [s[2] for s in c.lid]

    o = {'label': a.label, 'nominal_d': a.distance, 'bearing_deg': a.bearing,
         'n_cam': nc, 'n_lid': nl,
         'cam_hit_pct': round(100*c.cam_hit/max(1, c.cam_frames), 1),
         'lid_hit_pct': round(100*c.lid_hit/max(1, c.lid_frames), 1),
         'cam_r_mean': st.mean(rC), 'cam_sigma_r': st.stdev(rC),
         'cam_th_mean': st.mean(thC), 'cam_sigma_th': st.stdev(thC),
         'lid_r_mean': st.mean(rL), 'lid_sigma_r': st.stdev(rL),
         'lid_th_mean': st.mean(thL), 'lid_sigma_th': st.stdev(thL)}

    print()
    print(f'  {"":10}{"평균 r(m)":>11}{"σ_r(m)":>10}{"σ_θ(rad)":>12}{"σ_θ·r 횡(m)":>13}')
    for tag, rm, sr, sth in (('카메라', o['cam_r_mean'], o['cam_sigma_r'], o['cam_sigma_th']),
                             ('라이다', o['lid_r_mean'], o['lid_sigma_r'], o['lid_sigma_th'])):
        print(f'  {tag:10}{rm:11.3f}{sr:10.4f}{sth:12.5f}{sth*rm:13.4f}')

    pr = pair(c.cam, c.lid, a.max_dt)
    if pr:
        br = st.mean([p[0]-p[2] for p in pr])
        bt = st.mean([p[1]-p[3] for p in pr])
        dcl = [math.hypot(p[0]*math.cos(p[1]) - p[2]*math.cos(p[3]),
                          p[0]*math.sin(p[1]) - p[2]*math.sin(p[3])) for p in pr]
        dts = [p[4] for p in pr]
        o.update({'n_pair': len(pr), 'bias_r': br, 'bias_th': bt,
                  'd_CL_mean': st.mean(dcl), 'd_CL_max': max(dcl),
                  'dt_mean': st.mean(dts), 'dt_max': max(dts)})
        print()
        print(f'  편향   bias_r = {br:+.4f} m    bias_θ = {math.degrees(bt):+.2f}° '
              f'(횡 {bt*o["cam_r_mean"]:+.4f} m)')
        print(f'  d_CL   평균 {st.mean(dcl):.3f} m,  최대 {max(dcl):.3f} m   '
              f'← d_gate 는 최대값보다 크게')
        print(f'  동기   Δt 평균 {st.mean(dts)*1000:.1f} ms, 최대 {max(dts)*1000:.1f} ms  ({len(pr)}쌍)')

    print()
    print('  → 이 거리의 역분산 가중치:')
    for nm, sc, sl in (('반경', o['cam_sigma_r'], o['lid_sigma_r']),
                       ('방위', o['cam_sigma_th'], o['lid_sigma_th'])):
        if sc > 0 and sl > 0:
            wc = (1/sc**2) / ((1/sc**2) + (1/sl**2))
            print(f'       {nm}  w_cam={wc:.4f}   w_lidar={1-wc:.4f}')
    return o


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--distance', type=float, required=True, help='타깃 공칭 거리 (m)')
    p.add_argument('--bearing', type=float, default=0.0, help='타깃 공칭 방위 (deg, 좌가 +)')
    p.add_argument('--duration', type=float, default=30.0)
    p.add_argument('--label', default='target')
    p.add_argument('--roi', type=float, default=0.6,
                   help='공칭 위치 기준 탐색 반경(m). 주변에 다른 물체가 없어야 함')
    p.add_argument('--max-dt', type=float, default=0.1, help='bias 짝짓기 허용 시간차 (s)')
    a = p.parse_args()

    rclpy.init()
    c = Collector(a)
    print(f'{a.duration:.0f}초 수집: {a.label} @ {a.distance}m / {a.bearing}°')
    t0 = time.time()
    while time.time() - t0 < a.duration:
        rclpy.spin_once(c, timeout_sec=0.1)

    o = summarize(a, c)
    if o:
        new = not os.path.exists(CSV)
        with open(CSV, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(o.keys()))
            if new:
                w.writeheader()
            w.writerow(o)
        print(f'\n  기록: {CSV}')
    c.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
