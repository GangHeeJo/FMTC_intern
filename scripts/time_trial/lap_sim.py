#!/usr/bin/env python3
"""lap_sim: 규정집 도면대로 그린 트랙을 한 바퀴(또는 두 바퀴) 도는 차선 추종 시뮬레이터(교재 22장).

12장 lane_sim.py의 카메라 모형·lane_trace 방식 3·판단 노드·cmd_mux·펌웨어 조향·자전거 모형을 그대로 쓰고,
카메라에 보이는 바닥만 data/track.png(규정집 도면에서 make_track.py로 만든 그림)에서 읽는다.
그래서 실제 경기장의 커브 반지름, 점선, 출발선·정지선·횡단보도가 영상에 그대로 나온다.

사용(워크스페이스를 source한 터미널):
    python3 lap_sim.py --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml --v 0.21
    python3 lap_sim.py --params front_1019.yaml --v 0.35 --laps 2 --csv lap.csv
    python3 lap_sim.py --params front_1019.yaml --v 0.47 --set b_rad_v3=0.003 --frame-at 40 --frame f.png

결과: 한 바퀴 시간, 차로 가운데에서 가장 멀리 간 거리, 바퀴가 선을 밟은 횟수(규정 b3: 지속되면 2초당 1회),
두 바퀴가 선을 완전히 넘은 이탈(b1), 2 m 구간마다 가장 크게 벗어난 곳.
가정(12장과 같음): 차 반폭 0.24 m를 바퀴 바깥 끝으로 봄. 속도는 일정(--v). 바닥 밝기·조명은 고르다.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lane_tuning'))
import lane_sim as ls   # noqa: E402

HALF_W = 0.24                 # 차 반폭(바퀴 바깥 끝으로 봄)
LINE_IN = 0.425 - 0.025       # 차로 가운데 → 선 안쪽 끝
LINE_OUT = 0.425 + 0.025      # 차로 가운데 → 선 바깥 끝
COLORS = np.array([(129, 183, 170), (108, 110, 112), (188, 190, 187)], np.float32)   # 바깥(잔디), 바닥, 흰 선


class DrawingTrack:
    """track.png(위에서 본 그림)와 2차선 가운데 선. lane_sim.run()이 쓰는 pose_at·sd·length를 같은 뜻으로 제공"""

    def __init__(self, folder=os.path.join(HERE, 'data')):
        with open(os.path.join(folder, 'track.json'), encoding='utf-8') as f:
            info = json.load(f)
        self.img = np.array(Image.open(os.path.join(folder, 'track.png')))
        self.x0, self.y1, self.res = info['x0'], info['y1'], info['res']
        self.C = np.array(info['center'])
        seg = np.hypot(*np.diff(np.vstack([self.C, self.C[:1]]), axis=0).T)
        self.s = np.r_[0.0, np.cumsum(seg)][:-1]
        self.length = float(np.sum(seg))
        T = np.roll(self.C, -1, axis=0) - np.roll(self.C, 1, axis=0)
        self.T = T / np.linalg.norm(T, axis=1)[:, None]

    def pose_at(self, s):
        """가운데 선 위 s(m)의 (x, y, 방향)"""
        i = int(np.searchsorted(self.s, s % self.length, side='right') - 1)
        return float(self.C[i, 0]), float(self.C[i, 1]), math.atan2(self.T[i, 1], self.T[i, 0])

    def sd(self, X, Y):
        """점들의 (가운데 선을 따라 간 거리 s, 가운데에서 왼쪽 + 거리 d). 차 한 점만 넣는다"""
        out_s, out_d = np.zeros(np.shape(X)), np.zeros(np.shape(X))
        for k, (x, y) in enumerate(zip(np.ravel(X), np.ravel(Y))):
            i = int(np.argmin((self.C[:, 0] - x) ** 2 + (self.C[:, 1] - y) ** 2))
            dx, dy = x - self.C[i, 0], y - self.C[i, 1]
            out_s.flat[k] = self.s[i] + dx * self.T[i, 0] + dy * self.T[i, 1]
            out_d.flat[k] = -dx * self.T[i, 1] + dy * self.T[i, 0]
        return out_s, out_d

    def classes(self, X, Y):
        col = np.clip(((X - self.x0) / self.res).astype(np.int32), 0, self.img.shape[1] - 1)
        row = np.clip(((self.y1 - Y) / self.res).astype(np.int32), 0, self.img.shape[0] - 1)
        return self.img[row, col]


def render(track, pose, grid, rng, noise=3.0):
    """lane_sim.render와 같은 영상(640×480 BGR)을 도면 그림에서"""
    gx, gy = grid
    x, y, h = pose
    X = x + gx * math.cos(h) - gy * math.sin(h)
    Y = y + gx * math.sin(h) + gy * math.cos(h)
    img = COLORS[track.classes(X, Y)]
    img = img + rng.normal(0.0, noise, img.shape).astype(np.float32)
    img[330:] = (205, 205, 210)                                      # 보닛
    return np.clip(img, 0, 255).astype(np.uint8)


def analyse(rows, track, v, laps, lead=0.06):
    """rows(lane_sim.run의 기록) → 결과 사전과 구간 표"""
    t = np.array([q[0] for q in rows])
    s = np.unwrap(np.array([q[1] for q in rows]) / track.length * 2 * math.pi) * track.length / (2 * math.pi)
    s = s - s[0]
    d = np.array([q[2] for q in rows])
    det = np.array([q[3] is not None for q in rows])
    over = np.abs(d) + HALF_W > LINE_IN          # 바퀴가 선을 밟음(차선 침범)
    out = np.abs(d) - HALF_W > LINE_OUT          # 두 바퀴가 선을 완전히 넘음(이탈)
    # 침범 횟수: 밟기 시작할 때 1회, 계속 밟으면 2초마다 1회 더(규정집 5.1 주)
    count, t_on = 0, None
    for ti, o in zip(t, over):
        if o and t_on is None:
            t_on, count = ti, count + 1
        elif o and ti - t_on >= 2.0:
            t_on, count = ti, count + 1
        elif not o:
            t_on = None
    # 앞바퀴가 출발선을 다시 지나는 때: 출발 때 앞바퀴는 출발선 lead m 뒤(--back − 축간 거리)
    lap_t = [float(np.interp(k * track.length + lead, s, t)) for k in range(1, laps + 1) if s[-1] >= k * track.length + lead]
    res = {'한 바퀴(m)': track.length, '속도(m/s)': v,
           '바퀴 시간(s)': [round(a - b, 1) for a, b in zip(lap_t, [0.0] + lap_t)],
           '간 거리(m)': float(s[-1]), '검출(%)': float(100 * det.mean()),
           '가운데에서 최대(cm)': float(100 * np.max(np.abs(d))), '평균(cm)': float(100 * np.mean(np.abs(d))),
           '침범(회)': count, '이탈': bool(out.any())}
    zones = []
    for z0 in np.arange(0.0, min(s[-1], track.length), 2.0):
        m = (s >= z0) & (s < z0 + 2.0)
        if m.any():
            k = int(np.argmax(np.abs(d) * m))
            zones.append((z0, float(100 * d[k]), bool(over[m].any())))
    return res, zones, s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--params', default='')
    ap.add_argument('--set', action='append', default=[], help='파라미터 바꾸기 name=value')
    ap.add_argument('--v', type=float, default=0.21, help='실제 속도(m/s)')
    ap.add_argument('--laps', type=int, default=1)
    ap.add_argument('--fps', type=float, default=30.0)
    ap.add_argument('--delay', type=float, default=0.0)
    ap.add_argument('--offset', type=float, default=0.0, help='출발 때 차로 가운데에서 왼쪽으로 비킨 거리(m)')
    ap.add_argument('--back', type=float, default=0.6, help='출발 때 가운데 선 위 출발선보다 뒤에 둔 거리(m)')
    ap.add_argument('--csv', default='')
    ap.add_argument('--frame', default='')
    ap.add_argument('--frame-at', type=float, default=0.0)
    ap.add_argument('--zones', action='store_true', help='2 m 구간 표도 보여 줌')
    a = ap.parse_args()

    p = ls.load_params(a.params, a.set)
    track = DrawingTrack()
    start = track.length - a.back
    base_pose = track.pose_at
    track.pose_at = lambda s, _b=base_pose: _b(s + start)       # run()은 pose_at(0)에서 출발
    ls.render = render
    t_end = (a.laps * track.length + a.back) / a.v
    rows, saved = ls.run(p, track, offset=a.offset, v=a.v, t_end=t_end, fps=a.fps, delay=a.delay,
                         frame_at=a.frame_at if a.frame else None)
    res, zones, s = analyse(rows, track, a.v, a.laps, lead=a.back - ls.WHEELBASE)
    for k, v in res.items():
        print(f'  {k:12s} {v:.2f}' if isinstance(v, float) else f'  {k:12s} {v}')
    if a.zones:
        print('  구간(m)  | 가장 벗어난 곳(cm, + 왼쪽) | 밟음')
        for z0, dz, o in zones:
            print(f'  {z0:4.0f}~{z0 + 2:<4.0f} | {dz:+7.1f}                  | {"예" if o else ""}')
    if a.csv:
        with open(a.csv, 'w') as f:
            f.write('t,s,d,steer,x_value,sides\n')
            for q, sq in zip(rows, s):
                f.write(f'{q[0]:.3f},{sq:.3f},{q[2]:.4f},{"" if q[3] is None else round(q[3], 4)},'
                        f'{"" if q[4] is None else round(q[4], 1)},{q[6]}\n')
    if a.frame and saved is not None:
        import cv2
        cv2.imwrite(a.frame, saved)


if __name__ == '__main__':
    main()
