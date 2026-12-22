#!/usr/bin/env python3
"""net_replay: 녹화한 영상에 학습된 조향 모델(steer_net과 같은 계산)을 돌려, 차 없이 모델이 무엇을 내는지 본다.

    python3 net_replay.py ~/bags/bag_net_1                       # rosbag2 폴더(/cam_lane/image_raw가 든 것)
    python3 net_replay.py ~/frames                               # 영상 파일(jpg·png)이 든 폴더, 이름 순서대로
    python3 net_replay.py BAG --from 10 --to 40 --csv out.csv    # 구간만, 장마다 한 줄씩 저장
    python3 net_replay.py BAG --no-lane-assist                   # 모델 조향만

출력: 분류(왼쪽·가운데·오른쪽) 비율, 조향값의 분포, 차선 보정이 들어간 비율, 모델 계산 시간.
bag에 /cmd_lane이 함께 녹화되어 있으면(lane_trace나 steer_net으로 달린 기록) 그 조향과 방향이 같은 비율도 보여 준다.
차는 움직이지 않으므로 '같은 장면에서 모델이 무엇을 내는가'만 본다. 그 조향으로 차가 어디로 갔을지는 실차로 본다.
bag 읽기는 bag_lane_replay.py와 같은 방법(sqlite3 + rclpy)이라 워크스페이스를 source한 터미널에서 실행한다.
영상 폴더만 볼 때는 ROS가 없어도 된다.
"""
import argparse
import glob
import os
import sqlite3
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..', '..', 'steer_net'))
sys.path.insert(0, PKG)
from steer_net.lane_assist import GUIDE_ANGLE, GUIDE_X, lane_measure                 # noqa: E402
from steer_net.model_runner import SteerModel                                        # noqa: E402
from steer_net.steer_logic import (CLASS_NAMES, LaneAverage, SteerFilter,            # noqa: E402
                                   class_from_prob, fuse, to_model_image)

IMAGE_EXT = ('.jpg', '.jpeg', '.png', '.bmp')


def frames_from_folder(folder):
    """영상 파일 폴더 → [(순번을 시각처럼 쓴 값, BGR 영상)]. 30장을 1초로 본다"""
    names = sorted(n for n in os.listdir(folder) if n.lower().endswith(IMAGE_EXT))
    frames = []
    for k, name in enumerate(names):
        img = cv2.imread(os.path.join(folder, name))
        if img is None:
            raise SystemExit(f'읽을 수 없는 영상: {name}')
        frames.append((k / 30.0, img))
    return frames


def frames_from_bag(bag, topic, lo, hi):
    """rosbag2(sqlite3) → ([(시각, BGR 영상)], [(시각, /cmd_lane의 angular.z)])"""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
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
        if not lo <= t <= hi:
            continue
        m = deserialize_message(blob, get_message(topics[ids[0]][1]))
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        if m.encoding == 'rgb8':
            a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
        frames.append((t, a))
    recorded = []
    lane_ids = [i for i, (n, _) in topics.items() if n == '/cmd_lane']
    if lane_ids:
        typ = get_message(topics[lane_ids[0]][1])
        for ts, blob in cur.execute('select timestamp, data from messages where topic_id=? order by timestamp',
                                    (lane_ids[0],)):
            recorded.append(((ts - t0) / 1e9, float(deserialize_message(blob, typ).angular.z)))
    return frames, recorded


def replay(frames, model, lane_assist=True):
    """steer_net의 타이머와 같은 순서로 계산한다.
    장마다 (시각, 확률 3개, 분류, 모델 조향, 보정, 최종 조향, 계산 ms, 차선의 x, 차선의 각)"""
    steer_filter, lane_average = SteerFilter(), LaneAverage()
    rows = []
    for t, img in frames:
        image = to_model_image(img)
        t0 = time.perf_counter()
        prob = model.predict(image)
        ms = (time.perf_counter() - t0) * 1000.0
        cls = class_from_prob(prob)
        net = steer_filter.push(cls)
        lane = lane_measure(image) if lane_assist else (0.0, 0, -1.0, -1.0)
        corr = lane_average.push(lane[0]) if lane_assist else 0
        final = None if net is None else fuse(net, corr)
        rows.append((t, prob, cls, net, corr, final, ms, lane[2], lane[3]))
    return rows


def summarize(rows, recorded=()):
    n = len(rows)
    lines = [f'영상 {n}장 ({rows[0][0]:.1f}~{rows[-1][0]:.1f}초)']
    counts = {c: sum(1 for r in rows if r[2] == c) for c in CLASS_NAMES}
    lines.append('분류: ' + ', '.join(f'{CLASS_NAMES[c]} {counts[c]}장({100.0 * counts[c] / n:.0f} %)' for c in CLASS_NAMES))
    low = sum(1 for r in rows if max(r[1]) < 0.6)
    lines.append(f'확률이 0.6에 못 미친 영상(모델이 망설인 장면): {low}장({100.0 * low / n:.0f} %)')
    finals = [r[5] for r in rows if r[5] is not None]
    if finals:
        f = np.array(finals)
        lines.append(f'최종 조향(−16…+16, + = 왼쪽): 평균 {f.mean():+.1f}, 범위 {f.min():+d}~{f.max():+d}, '
                     f'한쪽 끝(±16) {100.0 * np.mean(np.abs(f) >= 16):.0f} %, 직진(0) {100.0 * np.mean(f == 0):.0f} %')
        changes = np.abs(np.diff(f))
        lines.append(f'이웃 영상 사이 조향 변화: 평균 {changes.mean():.2f}, 최대 {changes.max():.0f}')
    corr_used = sum(1 for r in rows if r[3] == 0 and r[4] != 0)
    lines.append(f'차선 보정이 들어간 영상(모델 직진 + 보정 ≠ 0): {corr_used}장({100.0 * corr_used / n:.0f} %)')
    seen = [(r[7], r[8]) for r in rows if r[7] >= 0]
    if seen:
        xs, angles = np.array(seen).T
        lines.append(f'오른쪽 차선을 찾은 영상: {len(seen)}장({100.0 * len(seen) / n:.0f} %), x(y=300) 중앙값 {np.median(xs):.0f}'
                     f'(기준 {GUIDE_X}), 각 중앙값 {np.median(angles):.2f} rad(기준 {GUIDE_ANGLE})')
    else:
        lines.append('오른쪽 차선을 찾은 영상: 0장')
    ms = np.array([r[6] for r in rows[3:]] or [r[6] for r in rows])
    lines.append(f'모델 계산: 중앙값 {np.median(ms):.0f} ms, 가장 긴 것 {ms.max():.0f} ms (영상 간격 33 ms)')
    if recorded:
        rt = np.array([t for t, _ in recorded])
        rz = np.array([z for _, z in recorded])
        same = both = 0
        for r in rows:
            if r[5] is None or r[5] == 0:
                continue
            z = rz[int(np.argmin(np.abs(rt - r[0])))]
            if abs(z) < 50:
                continue
            both += 1
            same += (z > 0) == (r[5] > 0)
        if both:
            lines.append(f'녹화된 /cmd_lane과 방향이 같은 영상: {same}/{both}장({100.0 * same / both:.0f} %) '
                         f'— 둘 다 조향이 있는 영상만 셈')
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('source', help='rosbag2 폴더 또는 영상 파일 폴더')
    ap.add_argument('--topic', default='/cam_lane/image_raw')
    ap.add_argument('--from', dest='lo', type=float, default=0.0)
    ap.add_argument('--to', dest='hi', type=float, default=1e9)
    ap.add_argument('--model', default=os.path.join(PKG, 'model', 'best_ss.onnx'))
    ap.add_argument('--backend', default='auto', choices=('auto', 'onnxruntime', 'opencv'))
    ap.add_argument('--threads', type=int, default=2)
    ap.add_argument('--no-lane-assist', action='store_true')
    ap.add_argument('--csv', default='')
    a = ap.parse_args()

    recorded = []
    if glob.glob(os.path.join(a.source, '*.db3')):
        frames, recorded = frames_from_bag(a.source, a.topic, a.lo, a.hi)
    else:
        frames = [(t, img) for t, img in frames_from_folder(a.source) if a.lo <= t <= a.hi]
    if not frames:
        raise SystemExit('영상이 없음')
    h, w = frames[0][1].shape[:2]
    model = SteerModel(a.model, backend=a.backend, threads=a.threads)
    print(f'{a.source}: {w}×{h}' + ('' if (w, h) == (640, 480) else ' → 640×480으로 늘려 넣음') + f', 계산 엔진 {model.backend}')
    rows = replay(frames, model, lane_assist=not a.no_lane_assist)
    for line in summarize(rows, recorded):
        print(' ', line)
    if a.csv:
        with open(a.csv, 'w', encoding='utf-8') as f:
            f.write('t,p_left,p_middle,p_right,class,net_steer,lane_corr,steer,infer_ms,lane_x,lane_angle\n')
            for t, prob, cls, net, corr, final, ms, lane_x, lane_angle in rows:
                f.write(f'{t:.3f},{prob[0]:.4f},{prob[1]:.4f},{prob[2]:.4f},{cls},'
                        f'{"" if net is None else net},{corr},{"" if final is None else final},{ms:.1f},'
                        f'{lane_x:.0f},{lane_angle:.3f}\n')
        print(f'  장마다 한 줄씩: {a.csv}')


if __name__ == '__main__':
    main()
