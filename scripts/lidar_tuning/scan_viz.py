#!/usr/bin/env python3
"""scan_viz: obs_evade 감지 시험을 ros2 bag으로 기록한 것을 그림 한 장이나 움직이는 영상으로 보여 준다(교재 14장).

obs_evade와 기록 파일은 고치지 않는다. bag의 /scan으로 라이다 점과 감지 구역의 점 수를 다시 세고(obs_evade의
scan_callback과 같은 셈), /rosout에 남은 obs_evade 로그로 실제 감지 순간과 상태 바뀜을 표시한다.

기록(14.8절 5단계를 하는 동안, 다른 터미널에서):
    ros2 bag record -o ev5 /scan /rosout /drive_mode
그림·영상:
    python3 scan_viz.py ev5 --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml --png ev5.png
    python3 scan_viz.py ev5 --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml --mp4 ev5.mp4
"""
import argparse
import os

import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib import animation                     # noqa: E402
from matplotlib.patches import Rectangle             # noqa: E402

INK, MUTED, CAR = '#1f2328', '#5b6168', '#2b6cb0'
ZONE, HIT, ALERT = '#d97706', '#c2410c', '#c8322f'
STATE_COL = {'LANE2': '#e5e7eb', 'LANE1': '#dbeafe', 'TO_LANE1': '#fde68a', 'TO_LANE2': '#fde68a', 'DECIDING': '#f3f4f6'}
LIDAR_TO_REAR = 1.03          # 라이다는 차 앞 끝, 차체는 그 뒤로 약 1 m(14장). 그림의 차 윤곽은 어림
CAR_HALF_W = 0.24

plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


def read_params(path):
    """obs_evade 부분의 감지 설정(없으면 obs_evade 기본값)"""
    p = {}
    if path:
        with open(os.path.expanduser(path), encoding='utf-8') as f:
            p = (yaml.safe_load(f).get('obs_evade') or {}).get('ros__parameters') or {}
    return dict(near=p.get('roi_near', 1.0), far=p.get('roi_far', 1.15), half=p.get('roi_half_width', 0.4),
                min_points=p.get('min_points', 30), min_scans=p.get('min_scans', 6), start_lane=p.get('start_lane', 2))


def read_bag(path):
    """bag에서 /scan, obs_evade의 /rosout, /drive_mode를 읽는다. 시각은 bag에 기록된 받은 시각(초)"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    with open(os.path.join(path, 'metadata.yaml'), encoding='utf-8') as f:
        storage = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    scans, logs, modes = [], [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic not in ('/scan', '/rosout', '/drive_mode'):
            continue
        m = deserialize_message(data, get_message(types[topic]))
        ts = t * 1e-9
        if topic == '/scan':
            scans.append((ts, m.angle_min, m.angle_increment, np.array(m.ranges, dtype=float)))
        elif topic == '/rosout' and m.name == 'obs_evade':
            logs.append((ts, m.level, m.msg))
        elif topic == '/drive_mode':
            modes.append((ts, int(m.data)))
    if not scans:
        raise SystemExit('bag에 /scan이 없다')
    t0 = scans[0][0]
    return ([(a - t0, b, c, d) for a, b, c, d in scans], [(a - t0, b, c) for a, b, c in logs],
            [(a - t0, b) for a, b in modes])


def to_car(angle_min, inc, ranges):
    """obs_evade scan_callback과 같은 변환: 0.1~5 m만 쓰고, 차 앞 = 라이다 −x, 차 오른쪽 = 라이다 +y"""
    a = angle_min + inc * np.arange(len(ranges))
    ok = (ranges > 0.1) & (ranges < 5.0)
    x, y = ranges[ok] * np.cos(a[ok]), ranges[ok] * np.sin(a[ok])
    return -x, y


class Run:
    def __init__(self, bag, p):
        self.p = p
        scans, self.logs, self.modes = read_bag(bag)
        self.t = np.array([s[0] for s in scans])
        self.pts = [to_car(s[1], s[2], s[3]) for s in scans]
        self.count = np.array([int(np.sum(self.in_zone(a, r))) for a, r in self.pts])
        run = 0
        self.run = []                                  # 기준 넘은 스캔이 몇 번 연달아 왔는가(obs_evade의 obstacle_count)
        for c in self.count:
            run = run + 1 if c >= p['min_points'] else 0
            self.run.append(run)
        self.run = np.array(self.run)
        lane = {0: 'DECIDING', 1: 'LANE1', 2: 'LANE2'}[int(p['start_lane'])]
        self.states = [(-1e9, lane)] + [(t, m.split('-> ')[1].strip()) for t, _, m in self.logs if m.startswith('State -> ')]
        self.detect = [t for t, _, m in self.logs if m.startswith('Obstacle Detected')]

    def in_zone(self, ahead, right):
        p = self.p
        return (ahead > p['near']) & (ahead < p['far']) & (np.abs(right) < p['half'])

    def state_at(self, t):
        return [s for ts, s in self.states if ts <= t][-1]

    def logs_until(self, t, n=3):
        return [f'{lt:5.2f} s  {m}' for lt, _, m in self.logs if lt <= t][-n:]


def draw_top(ax, run, k, title=True):
    p = run.p
    ahead, right = run.pts[k]
    z = run.in_zone(ahead, right)
    full = run.count[k] >= p['min_points']
    for rr in (1, 2, 3):
        th = np.linspace(0, 2 * np.pi, 200)
        ax.plot(rr * np.sin(th), rr * np.cos(th), color='#e5e7eb', lw=0.6, zorder=0)
        ax.text(0.03, rr + 0.03, f'{rr} m', fontsize=6.5, color=MUTED)
    ax.add_patch(Rectangle((-CAR_HALF_W, -LIDAR_TO_REAR), 2 * CAR_HALF_W, LIDAR_TO_REAR, fc='#dbeafe', ec=CAR, lw=1.0, zorder=1))
    ax.plot(0, 0, 's', ms=5, color=CAR, zorder=3)
    ax.add_patch(Rectangle((-p['half'], p['near']), 2 * p['half'], p['far'] - p['near'],
                           fc=ZONE if full else 'none', alpha=0.22 if full else 1, ec=ZONE, lw=1.4, zorder=2))
    ax.scatter(right[~z], ahead[~z], s=4, color=MUTED, zorder=3, lw=0)
    ax.scatter(right[z], ahead[z], s=9, color=HIT, zorder=4, lw=0)
    ax.set_xlim(-1.6, 1.6)
    ax.set_ylim(-1.2, 3.2)
    ax.set_aspect('equal')
    ax.set_xlabel('오른쪽(m)', fontsize=8)
    ax.set_ylabel('앞(m)', fontsize=8)
    ax.tick_params(labelsize=7)
    if title:
        ax.set_title(f't = {run.t[k]:.2f} s   구역 안 {run.count[k]}점   연속 {min(run.run[k], p["min_scans"])}/{p["min_scans"]}회\n'
                     f'상태 {run.state_at(run.t[k])}', fontsize=8.5, color=INK)


def draw_count(ax, run, upto=None):
    p = run.p
    n = len(run.t) if upto is None else upto
    t_end = run.t[-1]
    for (ts, s), (te, _) in zip(run.states, run.states[1:] + [(1e9, '')]):
        a, b = max(ts, 0), min(te, t_end)
        if upto is not None:
            b = min(b, run.t[n - 1])
        if b > a:
            ax.axvspan(a, b, color=STATE_COL.get(s, '#f3f4f6'), lw=0, zorder=0)
            ax.text((a + b) / 2, 1.02, s, transform=ax.get_xaxis_transform(), fontsize=7.5, ha='center', color=INK)
    ax.step(run.t[:n], run.count[:n], where='post', color=INK, lw=1.3)
    ax.axhline(p['min_points'], color=ALERT, lw=1.0, ls=(0, (4, 3)))
    ax.text(0.05, p['min_points'] + 1, f'min_points {p["min_points"]}', fontsize=7.5, color=ALERT)
    for i in range(n):
        if run.run[i] >= 1:
            ax.plot(run.t[i], run.count[i], 'o', ms=3.5, color=ZONE if run.run[i] < p['min_scans'] else ALERT, zorder=4)
    for td in run.detect:
        if upto is None or td <= run.t[n - 1]:
            ax.axvline(td, color=ALERT, lw=1.2)
            ax.text(td, 0.9, ' Obstacle Detected!', transform=ax.get_xaxis_transform(), fontsize=7.5, color=ALERT)
    ax.set_xlim(0, t_end)
    ax.set_ylim(0, max(60, int(run.count.max()) + 8))
    ax.set_xlabel('시간(s, bag 첫 스캔부터)', fontsize=8)
    ax.set_ylabel('구역 안 점 수', fontsize=8)
    ax.tick_params(labelsize=7)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)


def save_png(run, path):
    p = run.p
    first = int(np.argmax(run.count > 0)) if run.count.max() > 0 else 0
    det = int(np.argmax(run.run >= p['min_scans'])) if run.run.max() >= p['min_scans'] else len(run.t) - 1
    before = max(first - 5, 0)
    fig = plt.figure(figsize=(7.4, 6.4))
    gs = fig.add_gridspec(2, 3, height_ratios=[1.45, 1], hspace=0.30, wspace=0.28)
    for c, (k, name) in enumerate([(before, '구역에 닿기 전'), (first, '구역에 처음 닿음'), (det, f'연속 {p["min_scans"]}회 → 감지')]):
        ax = fig.add_subplot(gs[0, c])
        draw_top(ax, run, k, title=False)
        ax.set_title(f'{run.t[k]:.2f} s  {name}\n구역 안 {run.count[k]}점, 연속 {min(run.run[k], p["min_scans"])}회',
                     fontsize=8, color=INK)
        if c:
            ax.set_ylabel('')
    ax = fig.add_subplot(gs[1, :])
    draw_count(ax, run)
    fig.suptitle(f'감지 구역: 앞 {p["near"]}~{p["far"]} m, 좌우 ±{p["half"]} m · 주황 점: 구역 안 · '
                 f'{p["min_points"]}점 이상인 스캔이 {p["min_scans"]}번 연달아 오면 감지', fontsize=8.5, color=INK, y=0.995)
    fig.savefig(path, dpi=200, bbox_inches='tight')
    print('그림:', path)


def save_mp4(run, path):
    dt = float(np.median(np.diff(run.t)))
    fps = max(1, int(round(1.0 / dt)))
    fig = plt.figure(figsize=(9.6, 5.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.5], height_ratios=[1.6, 1], hspace=0.35, wspace=0.18)
    a_top, a_cnt, a_log = fig.add_subplot(gs[:, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])

    def frame(k):
        for a in (a_top, a_cnt, a_log):
            a.clear()
        draw_top(a_top, run, k)
        draw_count(a_cnt, run, upto=k + 1)
        a_cnt.axvline(run.t[k], color=CAR, lw=0.8)
        a_log.axis('off')
        a_log.text(0, 1, 'obs_evade 로그(/rosout)', fontsize=8, color=MUTED, va='top', transform=a_log.transAxes)
        for i, line in enumerate(run.logs_until(run.t[k])):
            a_log.text(0, 0.78 - i * 0.22, line[:70], fontsize=8, family='monospace', va='top',
                       color=ALERT if 'Detected' in line or 'State' in line else INK, transform=a_log.transAxes)
        return []

    anim = animation.FuncAnimation(fig, frame, frames=range(len(run.t)), blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=2000))
    print('영상:', path, f'({len(run.t)}장, {len(run.t) / fps:.0f}초, 실제 빠르기)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='ros2 bag record로 남긴 폴더(/scan, /rosout, /drive_mode)')
    ap.add_argument('--params', default='', help='obs_evade에 준 것과 같은 파라미터 파일')
    ap.add_argument('--png', default='')
    ap.add_argument('--mp4', default='')
    a = ap.parse_args()
    run = Run(a.bag, read_params(a.params))
    p = run.p
    print(f'구역 앞 {p["near"]}~{p["far"]} m, 좌우 ±{p["half"]} m, 기준 {p["min_points"]}점 × 연속 {p["min_scans"]}회, '
          f'스캔 {len(run.t)}개({run.t[-1]:.1f} s)')
    k = np.flatnonzero(run.run >= p['min_scans'])
    if k.size:
        print(f'  다시 센 감지 순간: {run.t[k[0]]:.2f} s (구역 안 {run.count[k[0]]}점)')
    for t, _, m in run.logs:
        print(f'  {t:6.2f} s  {m[:90]}')
    if a.png:
        save_png(run, a.png)
    if a.mp4:
        save_mp4(run, a.mp4)


if __name__ == '__main__':
    main()
