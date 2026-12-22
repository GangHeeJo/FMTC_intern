#!/usr/bin/env python3
"""bag_events: rosbag 하나에서 '무슨 일이 언제 있었는지'를 시간 순서로 뽑는다(교재 20장).

    python3 bag_events.py ~/bags/bag_obs_1739                 # 사건 목록
    python3 bag_events.py ~/bags/bag_obs_1739 --gaps          # 토픽별 빠르기·가장 긴 간격·크기
    python3 bag_events.py ~/bags/bag_obs_1739 --from 8 --to 20 --level INFO
    python3 bag_events.py ~/bags/bag_obs_1739 --zone 1.3 1.6 0.4   # 스캔마다 앞 구역 안 점 수(14장)

사건이 되는 것:
  · /rosout의 노드 로그(기본 WARN 이상, 같은 줄이 1초 안에 이어지면 첫 줄과 횟수만)
  · 참·거짓·모드 토픽이 바뀐 순간(/drive_mode, /lane_change_flag, /lane_changing, /crosswalk_active,
    /light_stop, /light_green, /cross_stop)
  · 명령 토픽(/cmd_obs, /cmd_park)이 오기 시작하거나 그친 순간
  · 늘 와야 하는 토픽이 0.5초 넘게 끊긴 구간(/cmd_lane, /cmd_auto, /cam_lane/image_raw, /scan)
시각은 bag의 첫 메시지부터 잰 초(녹화기가 받은 시각).
"""
import argparse
import glob
import os
import sqlite3

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
FLAGS = ('/drive_mode', '/lane_change_flag', '/lane_changing', '/crosswalk_active',
         '/light_stop', '/light_green', '/cross_stop')
SPARSE = ('/cmd_obs', '/cmd_park')
STEADY = ('/cmd_lane', '/cmd_auto', '/cam_lane/image_raw', '/scan')
MODE_NAMES = {0: '수동', 1: '자동', 2: '정지'}


def open_bag(path):
    files = sorted(glob.glob(os.path.join(path, '*.db3')))
    if not files:
        raise SystemExit(f'{path}: .db3 파일이 없음(압축한 bag이면 먼저 ros2 bag decompress)')
    con = sqlite3.connect(files[0])
    cur = con.cursor()
    topics = {i: (n, t) for i, n, t in cur.execute('select id, name, type from topics')}
    t0 = cur.execute('select min(timestamp) from messages').fetchone()[0]
    return cur, topics, t0


def gaps(cur, topics, t0):
    print('  토픽                       | 개수 | 평균 Hz | 가장 긴 간격(s), 시각 | 크기(MB)')
    t_end = cur.execute('select max(timestamp) from messages').fetchone()[0]
    dur = (t_end - t0) / 1e9
    for tid, (name, _typ) in sorted(topics.items(), key=lambda kv: kv[1][0]):
        rows = cur.execute('select timestamp, length(data) from messages where topic_id=? order by timestamp',
                           (tid,)).fetchall()
        if not rows:
            print(f'  {name:26s} |    0 |    -    |          -            |   -')
            continue
        ts = [r[0] / 1e9 for r in rows]
        size = sum(r[1] for r in rows) / 1e6
        gmax, gat = 0.0, 0.0
        for a, b in zip(ts, ts[1:]):
            if b - a > gmax:
                gmax, gat = b - a, a - t0 / 1e9
        hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0
        print(f'  {name:26s} | {len(ts):4d} | {hz:7.1f} | {gmax:6.2f} @ {gat:6.1f}       | {size:7.1f}')
    print(f'  길이 {dur:.1f} s')


def zone(cur, topics, t0, lo, hi, near, far, half):
    """/scan마다 obs_evade 앞 구역(차 앞 = −x, 오른쪽 = +y, 0.1~5.0 m) 안 점 수. 0인 스캔은 건너뜀"""
    import numpy as np
    ids = [i for i, (n, _) in topics.items() if n == '/scan']
    if not ids:
        raise SystemExit('bag에 /scan이 없음')
    typ = get_message(topics[ids[0]][1])
    print(f'  구역: 앞 {near}~{far} m, 좌우 ±{half} m (점이 있는 스캔만)')
    for ts, blob in cur.execute('select timestamp, data from messages where topic_id=? order by timestamp', (ids[0],)):
        t = (ts - t0) / 1e9
        if not (lo <= t <= hi):
            continue
        m = deserialize_message(blob, typ)
        r = np.array(m.ranges)
        a = np.linspace(m.angle_min, m.angle_max, len(r))
        ok = (r > 0.1) & (r < 5.0)
        ahead, right = -r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        n = int(np.sum((ahead > near) & (ahead < far) & (np.abs(right) < half)))
        if n:
            print(f'  {t:7.2f} s  구역 안 {n:3d}점')


def events(cur, topics, t0, lo, hi, level):
    want = {n for n, _ in topics.values()}
    ev = []
    last_val, last_t, active, last_log = {}, {}, {}, None
    for tid, ts, blob in cur.execute('select topic_id, timestamp, data from messages order by timestamp'):
        name, typ = topics[tid]
        t = (ts - t0) / 1e9
        if name == '/rosout':
            m = deserialize_message(blob, get_message(typ))
            if m.level < level:
                continue
            key = (m.name, m.msg)
            if last_log and last_log[0] == key and t - last_log[3] < 1.0:   # 1초 안에 이어지는 같은 줄은 묶음
                last_log[1] += 1
                last_log[3] = t
                continue
            if last_log and last_log[1] > 1:
                ev.append((last_log[2], f'      (위 줄 {last_log[1]}번, {last_log[3] - last_log[2]:.1f} s 동안)'))
            ev.append((t, f'[{LEVELS.get(m.level, m.level)}] {m.name}: {m.msg}'))
            last_log = [key, 1, t, t]
            continue
        if name in FLAGS:
            v = deserialize_message(blob, get_message(typ)).data
            v = int(v) if name == '/drive_mode' else bool(v)
            if last_val.get(name) != v:
                shown = MODE_NAMES.get(v, v) if name == '/drive_mode' else v
                ev.append((t, f'{name} = {shown}'))
                last_val[name] = v
        elif name in SPARSE or name in STEADY:
            prev = last_t.get(name)
            if name in SPARSE and (prev is None or t - prev > 0.3):
                ev.append((t, f'{name} 오기 시작'))
            if name in STEADY and prev is not None and t - prev > 0.5:
                ev.append((prev, f'{name} {t - prev:.2f} s 끊김(→ {t:.1f} s)'))
            last_t[name] = t
    if last_log and last_log[1] > 1:
        ev.append((last_log[2], f'      (위 줄 {last_log[1]}번, {last_log[3] - last_log[2]:.1f} s 동안)'))
    for name in SPARSE:
        if name in last_t:
            ev.append((last_t[name], f'{name} 마지막'))
    missing = [n for n in STEADY + FLAGS if n not in want]
    for t, s in sorted(ev, key=lambda e: e[0]):
        if lo <= t <= hi:
            print(f'  {t:7.2f} s  {s}')
    if missing:
        print('  (bag에 없는 토픽:', ', '.join(missing) + ')')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--gaps', action='store_true', help='토픽별 빠르기·간격·크기')
    ap.add_argument('--from', dest='lo', type=float, default=0.0)
    ap.add_argument('--to', dest='hi', type=float, default=1e9)
    ap.add_argument('--level', default='WARN', choices=('DEBUG', 'INFO', 'WARN', 'ERROR'))
    ap.add_argument('--zone', nargs=3, type=float, metavar=('NEAR', 'FAR', 'HALF'),
                    help='스캔마다 앞 구역 안 점 수(경기 설정이면 1.3 1.6 0.4)')
    a = ap.parse_args()
    cur, topics, t0 = open_bag(os.path.expanduser(a.bag))
    if a.gaps:
        gaps(cur, topics, t0)
    elif a.zone:
        zone(cur, topics, t0, a.lo, a.hi, *a.zone)
    else:
        events(cur, topics, t0, a.lo, a.hi, {v: k for k, v in LEVELS.items()}[a.level])


if __name__ == '__main__':
    main()
