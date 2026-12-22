#!/usr/bin/env python3
"""bag_lane_replay: bag의 차선 카메라 영상에 lane_trace 방식 3을 '설정만 바꿔' 다시 돌려 비교한다(교재 20장).

lane_tuning/bag_param_sweep.py의 방식 3판이다. 설정 파일(front_1019.yaml 등)의 lane_masking_node 값을
그대로 읽고, --set으로 하나씩 바꾼 결과를 같은 영상에서 나란히 보여 준다. 차는 움직이지 않으므로
'같은 장면에서 판단이 어떻게 달라지는가'만 본다(바뀐 조향으로 차가 어디로 갔을지는 lane_sim·실차로).

    python3 bag_lane_replay.py ~/bags/bag_full_200907 --params front_1019.yaml
    python3 bag_lane_replay.py BAG --params front_1019.yaml --set b_rad_v3=0.002 --set b_rad_v3=0.006 --from 6 --to 14
    python3 bag_lane_replay.py BAG --params front_1019.yaml --frame 9.5 --save f.png      # 그 시각의 검출 그림

출력: 검출%(선을 찾은 영상), 최대%(조향이 steer_max_v3의 95 % 이상), 변화(이웃 영상 사이 조향 변화 평균, °),
      중앙 x(y=300 차로 중앙의 평균, px)
"""
import argparse
import glob
import os
import sqlite3
import sys

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lane_tuning'))
import lane_sim as ls                     # noqa: E402  load_params, detect(방식 3 호출)
import lane_trace.lane_trace as lt         # noqa: E402


def load_frames(bag, lo, hi, topic='/cam_lane/image_raw'):
    con = sqlite3.connect(sorted(glob.glob(os.path.join(bag, '*.db3')))[0])
    cur = con.cursor()
    topics = {i: (n, t) for i, n, t in cur.execute('select id, name, type from topics')}
    ids = [i for i, (n, _) in topics.items() if n == topic]
    if not ids:
        raise SystemExit(f'{bag}에 {topic}이 없음(영상 없이 녹화한 bag)')
    t0 = cur.execute('select min(timestamp) from messages').fetchone()[0]
    frames = []
    for ts, blob in cur.execute('select timestamp, data from messages where topic_id=? order by timestamp', (ids[0],)):
        t = (ts - t0) / 1e9
        if not (lo <= t <= hi):
            continue
        m = deserialize_message(blob, get_message(topics[ids[0]][1]))
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        if m.encoding == 'rgb8':
            a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
        if a.shape[:2] != (480, 640):                 # lane_trace처럼 640x480으로 늘림
            a = cv2.resize(a, (640, 480), interpolation=cv2.INTER_LINEAR)
        frames.append((t, a))
    return frames


def replay(frames, p):
    lt._v3_track.clear()                              # 선 추적 상태를 처음부터
    steer, xs = [], []
    for _, img in frames:
        _, _, s = ls.detect(img, p)
        steer.append(None if s is None else float(s))
        xv = lt.last_metrics.get('x_value')
        if s is not None and xv is not None:
            xs.append(float(xv))
    return steer, xs


def stats(steer, xs, smax):
    det = [s for s in steer if s is not None]
    if not det:
        return '  0%', '   -', '   -', '   -'
    d = np.degrees(np.abs(np.diff(det))) if len(det) > 1 else np.array([0.0])
    sat = 100.0 * np.mean(np.abs(det) >= 0.95 * smax)
    return (f'{100 * len(det) // len(steer):3d}%', f'{sat:4.1f}%', f'{d.mean():5.2f}', f'{np.mean(xs):5.1f}' if xs else '   -')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--params', required=True, help='lane_masking_node 값이 든 설정 파일')
    ap.add_argument('--set', action='append', default=[], help='이름=값 (여러 번 주면 하나씩 따로 비교)')
    ap.add_argument('--from', dest='lo', type=float, default=0.0)
    ap.add_argument('--to', dest='hi', type=float, default=1e9)
    ap.add_argument('--frame', type=float, help='이 시각의 영상 하나에 검출 그림을 그림')
    ap.add_argument('--save', default='replay_frame.png')
    a = ap.parse_args()
    frames = load_frames(os.path.expanduser(a.bag), a.lo, a.hi)
    print(f'영상 {len(frames)}장 ({frames[0][0]:.1f}~{frames[-1][0]:.1f} s), 설정 {os.path.basename(a.params)}')
    if a.frame is not None:
        p = ls.load_params(a.params, a.set)
        k = int(np.argmin([abs(t - a.frame) for t, _ in frames]))
        replay(frames[:k], p)                         # 그 시각까지의 추적 상태를 만든 뒤
        overlay, _, s = ls.detect(frames[k][1], p)
        cv2.imwrite(a.save, overlay)
        print(f'{frames[k][0]:.2f} s 영상: 조향 {"없음" if s is None else f"{np.degrees(s):+.1f}°"} → {a.save}')
        return
    print('  설정                     | 검출% | 최대% | 변화(°) | 중앙 x')
    for label, sets in [('그대로', [])] + [(kv, [kv]) for kv in a.set]:
        p = ls.load_params(a.params, sets)
        st, xs = replay(frames, p)
        r = stats(st, xs, float(p['steer_max_v3']))
        print(f'  {label:24s} | {r[0]:>5s} | {r[1]:>5s} | {r[2]:>7s} | {r[3]:>6s}')


if __name__ == '__main__':
    main()
