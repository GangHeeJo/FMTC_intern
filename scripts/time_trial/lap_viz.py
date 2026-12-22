#!/usr/bin/env python3
"""lap_viz: lap_sim.py --csv 기록을 경기장 그림 위에 그린다(그림 한 장 또는 움직이는 영상).

lap_sim.py는 고치지 않는다. lap_sim.py가 남긴 기록(t, s, d, ...)과 같은 폴더의 data/track.json·track.png만 읽는다.

사용:
    python3 lap_sim.py --params front_1019.yaml --v 0.21 --laps 2 --csv lap021.csv
    python3 lap_viz.py lap021.csv --png lap021.png
    python3 lap_viz.py lap021.csv --mp4 lap021.mp4 --speedup 8
    python3 lap_viz.py lap021.csv lap030.csv --png compare.png      # 기록 둘을 나란히

그림에 쓰는 판정은 lap_sim.py의 analyse()와 같다(차 반폭 0.24 m, 선 안쪽 끝 0.40 m → |d| > 0.16 m면 침범,
밟기 시작할 때 1회, 계속 밟으면 2초마다 1회 더).
바퀴 시간은 CSV 기록(t 1 ms, s 1 mm 단위)으로 다시 셈하므로 lap_sim.py가 찍은 값과 소수 첫째 자리가 다를 수 있다.
"""
import argparse
import json
import math
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib import animation                       # noqa: E402
from matplotlib.collections import LineCollection      # noqa: E402
from matplotlib.patches import Polygon                 # noqa: E402
from PIL import Image                                  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
HALF_W = 0.24                       # lap_sim.py와 같은 값
LINE_IN = 0.425 - 0.025
LIMIT = LINE_IN - HALF_W            # 0.16 m: 이보다 크게 벗어나면 바퀴가 선을 밟음
LEAD = 0.6 - 0.54                   # 출발 때 앞바퀴는 출발선 0.06 m 뒤(--back 0.6, 축간 거리 0.54)
BACK = 0.6
CAR_LEN, CAR_W = 1.03, 0.48

GRASS, FLOOR, LINE = '#cfe3dc', '#8d9093', '#f5f5f2'
INK, MUTED = '#1f2328', '#5b6168'
ALERT = '#c8322f'                   # 침범 표시(색과 함께 ▲ 기호·번호로도 구별)

plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


class Track:
    """data/track.json의 가운데 선과 track.png(0 잔디, 1 바닥, 2 흰 선)"""

    def __init__(self, folder):
        with open(os.path.join(folder, 'track.json'), encoding='utf-8') as f:
            info = json.load(f)
        self.cls = np.array(Image.open(os.path.join(folder, 'track.png')))
        self.x0, self.y1, self.res = info['x0'], info['y1'], info['res']
        self.C = np.array(info['center'])
        seg = np.hypot(*np.diff(np.vstack([self.C, self.C[:1]]), axis=0).T)
        self.s = np.r_[0.0, np.cumsum(seg)][:-1]
        self.length = float(np.sum(seg))
        T = np.roll(self.C, -1, axis=0) - np.roll(self.C, 1, axis=0)
        self.T = T / np.linalg.norm(T, axis=1)[:, None]
        self.start_line = info['start_line']

    def extent(self):
        h, w = self.cls.shape
        return [self.x0, self.x0 + w * self.res, self.y1 - h * self.res, self.y1]

    def rgb(self):
        pal = np.array([matplotlib.colors.to_rgb(c) for c in (GRASS, FLOOR, LINE)])
        return pal[self.cls]

    def xy(self, s, d):
        """가운데 선 위 거리 s(m), 왼쪽 + 거리 d(m) → 바닥 좌표 x, y"""
        i = np.searchsorted(self.s, np.mod(s, self.length), side='right') - 1
        tx, ty = self.T[i, 0], self.T[i, 1]
        return self.C[i, 0] - d * ty, self.C[i, 1] + d * tx


class Run:
    """lap_sim.py --csv 기록 하나"""

    def __init__(self, path, track):
        a = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
        self.name = os.path.splitext(os.path.basename(path))[0]
        self.t, self.s, self.d = a['t'].astype(float), a['s'].astype(float), a['d'].astype(float)
        self.det = np.array([str(v) != 'nan' and str(v) != '' for v in a['steer']])
        self.x, self.y = track.xy(track.length - BACK + self.s, self.d)
        self.v = self.s[-1] / self.t[-1]
        self.over = np.abs(self.d) > LIMIT
        self.events = self._count()
        laps = int(self.s[-1] // track.length)
        self.lap_t = [float(np.interp(k * track.length + LEAD, self.s, self.t)) for k in range(1, laps + 1)
                      if self.s[-1] >= k * track.length + LEAD]

    def _count(self):
        """lap_sim.py analyse()와 같은 셈. 센 순간의 번호 목록"""
        idx, t_on = [], None
        for k, (ti, o) in enumerate(zip(self.t, self.over)):
            if o and t_on is None:
                t_on = ti
                idx.append(k)
            elif o and ti - t_on >= 2.0:
                t_on = ti
                idx.append(k)
            elif not o:
                t_on = None
        return idx

    def heading(self, k):
        j0, j1 = max(k - 3, 0), min(k + 3, len(self.x) - 1)
        return math.atan2(self.y[j1] - self.y[j0], self.x[j1] - self.x[j0])


def path_lines(run):
    pts = np.column_stack([run.x, run.y]).reshape(-1, 1, 2)
    return np.concatenate([pts[:-1], pts[1:]], axis=1)


def draw_top(ax, track, run, upto=None, norm=None):
    """경기장 위에 차가 간 길. 색은 가운데에서 벗어난 거리"""
    ax.imshow(track.rgb(), extent=track.extent(), origin='upper', interpolation='nearest')
    n = len(run.x) if upto is None else upto
    lc = LineCollection(path_lines(run)[:max(n - 1, 0)], cmap='YlOrRd', norm=norm, linewidths=2.2)
    lc.set_array(100 * np.abs(run.d[:max(n - 1, 0)]))
    ax.add_collection(lc)
    sl = track.start_line
    ax.plot(sl['x'], sl['y'], color=INK, lw=3, solid_capstyle='butt')
    ax.annotate('출발·결승선', (sl['x'][1], sl['y'][1]), xytext=(8, 4), textcoords='offset points',
                fontsize=8, color=INK)
    groups = []                                   # 1 m 안에 모인 침범은 한 표시에 번호를 함께 씀
    for j, k in enumerate(e for e in run.events if e < n):
        for g in groups:
            if math.hypot(run.x[k] - run.x[g[0]], run.y[k] - run.y[g[0]]) < 1.0:
                g[1].append(j + 1)
                break
        else:
            groups.append((k, [j + 1]))
    for k, nums in groups:
        ax.plot(run.x[k], run.y[k], marker='^', ms=8, color=ALERT, mec='white', mew=0.8, zorder=5)
        ax.annotate('·'.join(map(str, nums)), (run.x[k], run.y[k]), xytext=(7, -3), textcoords='offset points',
                    fontsize=8, color=ALERT, fontweight='bold')
    k = min(int(1.5 / max(run.s[1] - run.s[0], 1e-3)), len(run.x) - 2)   # 출발 1.5 m 뒤에 진행 방향 화살표
    ax.annotate('', xy=(run.x[k + 15], run.y[k + 15]), xytext=(run.x[k], run.y[k]),
                arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.2, mutation_scale=12))
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)
    return lc


def draw_offset(ax, track, run, upto=None, ylabel=True):
    """거리에 따른 가운데에서 벗어난 거리. ±16 cm를 넘으면 바퀴가 선을 밟음"""
    n = len(run.s) if upto is None else upto
    ax.axhspan(100 * LIMIT, 25, color=ALERT, alpha=0.08, lw=0)
    ax.axhspan(-25, -100 * LIMIT, color=ALERT, alpha=0.08, lw=0)
    for y in (100 * LIMIT, -100 * LIMIT):
        ax.axhline(y, color=ALERT, lw=0.8, ls=(0, (4, 3)))
    ax.text(0.5, 100 * LIMIT + 1.2, '바퀴가 선을 밟음(±16 cm)', fontsize=8, color=ALERT)
    ax.axhline(0, color=MUTED, lw=0.6)
    ax.plot(run.s[:n], 100 * run.d[:n], color=INK, lw=1.0)
    for k in (e for e in run.events if e < n):
        ax.plot(run.s[k], 100 * run.d[k], marker='^', ms=6, color=ALERT, mec='white', mew=0.6)
    lost = ~run.det[:n]
    if lost.any():
        ax.plot(run.s[:n][lost], np.full(lost.sum(), -23.0), '|', color=MUTED, ms=5)
        ax.text(0.5, -21.5, '| 표시: 차선을 찾지 못한 순간', fontsize=7, color=MUTED, ha='left', va='bottom')
    for k in range(1, int(run.s[-1] // track.length) + 1):
        ax.axvline(k * track.length, color=MUTED, lw=0.6, ls=':')
    ax.set_xlim(0, run.s[-1])
    ax.set_ylim(-25, 25)
    ax.set_xlabel('출발부터 간 거리(m)', fontsize=9)
    if ylabel:
        ax.set_ylabel('가운데에서(cm, + 왼쪽)', fontsize=9)
    ax.tick_params(labelsize=8)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)


def summary(run):
    laps = ', '.join(f'{b - a:.2f}' for a, b in zip([0.0] + run.lap_t, run.lap_t))
    return (f'속도 {run.v:.2f} m/s · 바퀴 시간 {laps} s · 가장 멀리 {100 * np.max(np.abs(run.d)):.1f} cm · '
            f'침범 {len(run.events)}회')


def save_png(track, runs, path):
    norm = matplotlib.colors.Normalize(0, 20)
    n = len(runs)
    fig = plt.figure(figsize=(6.3 * n, 9.6))
    gs = fig.add_gridspec(2, n, height_ratios=[3.2, 1], hspace=0.18, wspace=0.12)
    for c, run in enumerate(runs):
        ax = fig.add_subplot(gs[0, c])
        lc = draw_top(ax, track, run, norm=norm)
        ax.set_title(summary(run), fontsize=9, color=INK)
        draw_offset(fig.add_subplot(gs[1, c]), track, run, ylabel=(c == 0))
    cb = fig.colorbar(lc, ax=fig.axes[0::2], orientation='horizontal', fraction=0.03, pad=0.01, aspect=50)
    cb.set_label('가운데에서 벗어난 거리(cm). ▲ 침범으로 센 곳(번호는 순서)', fontsize=8)
    cb.ax.tick_params(labelsize=7)
    fig.savefig(path, dpi=200, bbox_inches='tight')
    print('그림:', path)


def save_mp4(track, run, path, speedup=8.0, fps=15):
    """차가 경기장을 도는 영상. speedup배 빠르게"""
    norm = matplotlib.colors.Normalize(0, 20)
    step = max(1, int(round(speedup / fps / np.median(np.diff(run.t)))))
    frames = list(range(1, len(run.t), step)) + [len(run.t) - 1]
    fig = plt.figure(figsize=(6.4, 8.4))
    gs = fig.add_gridspec(2, 1, height_ratios=[3.2, 1], hspace=0.15)
    ax, ax2 = fig.add_subplot(gs[0]), fig.add_subplot(gs[1])

    def car_poly(k):
        th = run.heading(k)
        c, s = math.cos(th), math.sin(th)
        pts = [(-0.22, -CAR_W / 2), (CAR_LEN - 0.22, -CAR_W / 2), (CAR_LEN - 0.22, CAR_W / 2), (-0.22, CAR_W / 2)]
        return [(run.x[k] + c * px - s * py, run.y[k] + s * px + c * py) for px, py in pts]

    def frame(k):
        ax.clear()
        ax2.clear()
        draw_top(ax, track, run, upto=k + 1, norm=norm)
        ax.add_patch(Polygon(car_poly(k), closed=True, fc='#2b6cb0', ec='white', lw=1.0, zorder=6))
        lap = int(run.s[k] // track.length) + 1
        hit = sum(1 for e in run.events if e <= k)
        ax.set_title(f't = {run.t[k]:6.1f} s   {lap}바퀴째   가운데에서 {100 * run.d[k]:+5.1f} cm   침범 {hit}회',
                     fontsize=9, color=INK)
        draw_offset(ax2, track, run, upto=k + 1)
        ax2.axvline(run.s[k], color='#2b6cb0', lw=1.0)
        ax2.set_xlim(0, run.s[-1])
        return []

    anim = animation.FuncAnimation(fig, frame, frames=frames, blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=1800))
    print('영상:', path, f'({len(frames)}장, {len(frames) / fps:.0f}초)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='+', help='lap_sim.py --csv로 남긴 기록(둘이면 나란히 그림)')
    ap.add_argument('--data', default=os.path.join(HERE, 'data'))
    ap.add_argument('--png', default='')
    ap.add_argument('--mp4', default='')
    ap.add_argument('--speedup', type=float, default=8.0)
    a = ap.parse_args()
    track = Track(a.data)
    runs = [Run(p, track) for p in a.csv]
    for r in runs:
        print(f'  {r.name}: {summary(r)}')
    if a.png:
        save_png(track, runs, a.png)
    if a.mp4:
        save_mp4(track, runs[0], a.mp4, a.speedup)


if __name__ == '__main__':
    main()
