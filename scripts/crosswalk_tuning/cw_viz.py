#!/usr/bin/env python3
"""cw_viz: crosswalk_sim.py run --csv 기록을 그림 한 장이나 움직이는 영상으로 보여 준다(교재 16장).

crosswalk_sim.py는 고치지 않는다. 같은 폴더의 crosswalk_sim.py에서 장면 치수와 카메라 그리기(render)를
가져다 쓰고, 차의 위치·속도·/stop_line_y·신호는 CSV 기록의 값만 쓴다. 영상의 카메라 화면은 기록된 거리에서
다시 그린 것이고, 화면에 그은 노란 선(/stop_line_y)은 기록의 값이다.

사용(crosswalk_sim.py와 같은 폴더):
    python3 crosswalk_sim.py run --green-after 3 --csv run.csv          # decision_auto를 먼저 켜 둔다(16장)
    python3 cw_viz.py run.csv --png run.png
    python3 cw_viz.py run.csv --mp4 run.mp4
    python3 cw_viz.py run.csv --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml --png run.png
"""
import argparse
import math
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib import animation                     # noqa: E402
from matplotlib.patches import Rectangle             # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import crosswalk_sim as cs                           # noqa: E402
import lane_sim as ls                                # noqa: E402  (crosswalk_sim이 경로를 넣어 둠)

CAR_LEN, CAR_W, REAR_OVER = 1.03, 0.48, 0.22         # 뒷바퀴 축 → 앞 범퍼 0.81 m(cs.FRONT)
FLOOR, GRASS, LINE = '#6e7072', '#aab7b1', '#f2f2ee'
INK, MUTED, CAR = '#1f2328', '#5b6168', '#2b6cb0'
RED, GREEN, TRIG = '#c8322f', '#2f855a', '#d97706'

plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


def read_param(path, name, default):
    """파라미터 파일에서 decision_auto의 값 하나만 읽는다(없으면 기본값)"""
    if not path:
        return default
    with open(os.path.expanduser(path), encoding='utf-8') as f:
        txt = f.read()
    block = txt.split('decision_auto:', 1)[-1]
    m = re.search(rf'^\s*{name}:\s*([-0-9.]+)', block, flags=re.M)
    return float(m.group(1)) if m else default


class Run:
    """crosswalk_sim.py run --csv 기록 하나"""

    def __init__(self, path):
        a = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
        self.t, self.dist = a['t'].astype(float), a['dist'].astype(float)
        self.v, self.y = a['v'].astype(float), a['stop_line_y'].astype(float)
        self.red = np.array([str(x) == 'True' for x in a['red']])
        self.green = np.array([str(x) == 'True' for x in a['green']])

    def events(self, th):
        """crosswalk_sim.py가 찍는 사건과 같은 셈 + 정지 기준(y ≥ th)에 닿은 때"""
        ev = []
        seen = np.flatnonzero(self.y >= 0)
        if seen.size:
            ev.append((seen[0], '정지선 보임'))
        hit = np.flatnonzero(self.y >= th)
        if hit.size:
            ev.append((hit[0], f'y ≥ {th:.0f}'))
        stop = np.flatnonzero((self.v < 1e-3) & (self.t > 0.5))
        if stop.size:
            ev.append((stop[0], '멈춤'))
        g = np.flatnonzero(self.green)
        if g.size:
            ev.append((g[0], '초록불'))
            go = np.flatnonzero((self.v > 0.05) & (np.arange(len(self.t)) > g[0]))
            if go.size:
                ev.append((go[0], '출발'))
        cr = np.flatnonzero(self.dist < -cs.STOP_W)
        if cr.size:
            ev.append((cr[0], '정지선 지남'))
        return ev


def trigger_dist(th):
    """화면 y = th 줄(가운데)이 바닥에서 뒷바퀴 축 앞 몇 m인지(카메라 모형)"""
    return float(cs.GX[int(round(th)), ls.W_IMG // 2])


def draw_road(ax, x_lo, x_hi):
    """위에서 본 길(실제 축척). 가로축은 정지선 기준(+ 정지선 너머), 세로축은 차로 가운데에서 왼쪽"""
    ax.set_facecolor(GRASS)
    ax.add_patch(Rectangle((x_lo, cs.ROAD_MIN), x_hi - x_lo, cs.ROAD_MAX - cs.ROAD_MIN, fc=FLOOR, lw=0))
    for d in (-ls.LANE_HALF, 3 * ls.LANE_HALF):
        ax.add_patch(Rectangle((x_lo, d - ls.LINE_HALF), x_hi - x_lo, 2 * ls.LINE_HALF, fc=LINE, lw=0))
    x = math.floor(x_lo)
    while x < 0:
        ax.add_patch(Rectangle((x, ls.LANE_HALF - ls.LINE_HALF), min(ls.DASH_ON, -x), 2 * ls.LINE_HALF, fc=LINE, lw=0))
        x += ls.DASH_PERIOD
    ax.add_patch(Rectangle((0, cs.ROAD_MIN), cs.STOP_W, cs.ROAD_MAX - cs.ROAD_MIN, fc=LINE, lw=0))
    x0 = cs.STOP_W + cs.GAP
    for i in range(cs.N_STRIPE):
        lo = -ls.LANE_HALF + 0.1 + (cs.STRIPE_W + cs.STRIPE_GAP) * i
        ax.add_patch(Rectangle((x0, lo), cs.STRIPE_L, cs.STRIPE_W, fc=LINE, lw=0))
    ax.text(-0.03, cs.ROAD_MAX + 0.05, '정지선', fontsize=8, color=INK, ha='right')
    ax.text(x0 + 0.1, cs.ROAD_MAX + 0.05, '횡단보도', fontsize=8, color=INK)
    ax.set_xlim(x_lo, x_hi)
    ax.set_ylim(cs.ROAD_MIN - 0.45, cs.ROAD_MAX + 0.35)
    ax.set_aspect('equal')
    ax.set_yticks([])
    ax.tick_params(labelsize=8)
    ax.set_xlabel('정지선에서(m, − 정지선 앞)', fontsize=8)


def draw_car(ax, dist, filled=True, label=''):
    """뒷바퀴 축이 정지선 앞 dist m에 있는 차(차로 가운데)"""
    xr = -dist
    ax.add_patch(Rectangle((xr - REAR_OVER, -CAR_W / 2), CAR_LEN, CAR_W, fc=CAR if filled else 'none',
                           ec=CAR if filled else 'white', lw=1.2, alpha=0.9, zorder=4))
    if label:
        ax.text(xr - REAR_OVER + CAR_LEN / 2, -CAR_W / 2 - 0.12, label, fontsize=7, color=INK, ha='center', va='top')


def draw_trigger(ax, dist, th):
    """정지 기준 줄(화면 y = th)이 바닥에 닿는 자리. 정지선이 이 자리에 오면 판단 노드가 멈춤 명령을 낸다"""
    x = -dist + trigger_dist(th)
    ax.plot([x, x], [-ls.LANE_HALF, ls.LANE_HALF], color=TRIG, lw=1.6, ls=(0, (3, 2)), zorder=5)


def draw_light(ax, red, green, x, y):
    c = RED if red else (GREEN if green else MUTED)
    ax.add_patch(Rectangle((x - 0.09, y - 0.05), 0.18, 0.30, fc='#222', ec='none', zorder=6))
    ax.plot(x, y + 0.17, 'o', ms=7, color=RED if red else '#552222', zorder=7)
    ax.plot(x, y + 0.05, 'o', ms=7, color=GREEN if green else '#224422', zorder=7)
    ax.text(x + 0.14, y + 0.10, '빨강' if red else ('초록' if green else '없음'), fontsize=8, color=c, va='center')


def draw_camera(ax, run, k, th, near):
    img = cs.render(run.dist[k], k=k)[:, :, ::-1]
    ax.imshow(img)
    ax.axhline(th, color=TRIG, lw=1.2, ls=(0, (4, 3)))
    ax.text(4, th - 6, f'기준 {th:.0f}', fontsize=7, color=TRIG)
    ax.axhline(near, color='white', lw=0.6, ls=':', alpha=0.8)
    if run.y[k] >= 0:
        ax.axhline(run.y[k], color='#f6c343', lw=1.6)
        ax.text(ls.W_IMG - 4, run.y[k] + 16, f'y {run.y[k]:.0f}', fontsize=7, color='#f6c343', ha='right', va='top')
    else:
        ax.text(ls.W_IMG - 4, 20, '/stop_line_y −1(못 찾음)', fontsize=7, color='white', ha='right')
    ax.set_xticks([])
    ax.set_yticks([])


def draw_series(ax_y, ax_v, run, th, near, upto=None):
    n = len(run.t) if upto is None else upto
    t = run.t
    for ax in (ax_y, ax_v):
        for flag, col in ((run.red[:n], RED), (run.green[:n], GREEN)):    # 지금까지의 신호만 배경으로
            edges = np.flatnonzero(np.diff(np.r_[0, flag.astype(int), 0]))
            for a, b in zip(edges[::2], edges[1::2]):
                ax.axvspan(t[a], t[min(b, n - 1)], color=col, alpha=0.07, lw=0)
        ax.set_xlim(0, t[-1])
        ax.tick_params(labelsize=8)
        for sp in ('top', 'right'):
            ax.spines[sp].set_visible(False)
    yv = np.where(run.y[:n] >= 0, run.y[:n], np.nan)
    ax_y.plot(t[:n], yv, color=INK, lw=1.4)
    ax_y.axhline(th, color=TRIG, lw=1.0, ls=(0, (4, 3)))
    ax_y.text(0.1, th + 4, f'정지 기준 {th:.0f}', fontsize=7.5, color=TRIG, va='bottom')
    ax_y.set_ylim(480, 60)
    ax_y.set_ylabel('/stop_line_y(화면 y)', fontsize=8.5)
    ax_v.plot(t[:n], run.v[:n], color=CAR, lw=1.6)
    ax_v.set_ylim(-0.02, 0.55)
    ax_v.set_ylabel('속도(m/s)', fontsize=8.5)
    ax_v.set_xlabel('시간(s). 배경: 빨간불·초록불', fontsize=8.5)


def save_png(run, th, near, path):
    ev = run.events(th)
    fig = plt.figure(figsize=(7.4, 9.0))
    gs = fig.add_gridspec(4, 3, height_ratios=[1.0, 0.62, 0.7, 0.6], hspace=0.5, wspace=0.05)
    a_top = fig.add_subplot(gs[0, :])
    draw_road(a_top, -3.4, 1.6)
    k_hit = next((k for k, nme in ev if nme.startswith('y ≥')), None)
    k_stop = next((k for k, nme in ev if nme == '멈춤'), None)
    if k_stop is not None:
        draw_car(a_top, run.dist[k_stop], filled=True)
    if k_hit is not None:
        draw_car(a_top, run.dist[k_hit], filled=False)
        draw_trigger(a_top, run.dist[k_hit], th)
        a_top.text(-run.dist[k_hit] - REAR_OVER - 0.05, 0.0, f'{run.t[k_hit]:.2f} s 흰 테두리\n{run.t[k_stop]:.2f} s 파란 차(멈춤)'
                   if k_stop is not None else f'{run.t[k_hit]:.2f} s', fontsize=7, color='white', ha='right', va='center')
        a_top.annotate(f'{run.t[k_hit]:.2f} s 정지선이 기준 줄에 닿음 → 멈춤 명령',
                       (-run.dist[k_hit] + trigger_dist(th), ls.LANE_HALF), xytext=(-150, 22),
                       textcoords='offset points', fontsize=7.5, color=TRIG,
                       arrowprops=dict(arrowstyle='-', color=TRIG, lw=0.8))
    if k_stop is not None:
        front = run.dist[k_stop] - cs.FRONT
        a_top.annotate('', xy=(0, -0.62), xytext=(-front, -0.62),
                       arrowprops=dict(arrowstyle='<->', color=INK, lw=0.9, shrinkA=0, shrinkB=0))
        a_top.text(-front - 0.05, -0.62, f'멈춘 뒤 앞 범퍼 → 정지선 {front:.2f} m', fontsize=7.5, color=INK, ha='right', va='center')
        over = trigger_dist(th) - run.dist[k_stop]
        a_top.text(-front - 0.05, -0.80, f'멈춤 명령 뒤 {over:.2f} m 더 감(명령 지연 + 감속)', fontsize=7.5, color=INK,
                   ha='right', va='center')
    a_top.set_title('위에서 본 길(실제 축척). 칠한 차: 멈춘 자리, 주황 점선: 정지 기준 줄이 바닥에 닿는 자리',
                    fontsize=8.5, color=INK)
    pick = [(k, n) for k, n in ev if n in ('정지선 보임', ) or n.startswith('y ≥') or n == '멈춤'][:3]
    for c, (k, name) in enumerate(pick):
        ax = fig.add_subplot(gs[1, c])
        draw_camera(ax, run, k, th, near)
        ax.set_title(f'{run.t[k]:.2f} s  {name}' + (' (노랑: /stop_line_y)' if c == 0 else ''), fontsize=8, color=INK)
    a_y = fig.add_subplot(gs[2, :])
    a_v = fig.add_subplot(gs[3, :], sharex=a_y)
    draw_series(a_y, a_v, run, th, near)
    for k, name in ev:
        for ax in (a_y, a_v):
            ax.axvline(run.t[k], color=MUTED, lw=0.6, ls=':')
        a_v.text(run.t[k], 0.53, name, fontsize=7, color=INK, rotation=90, ha='right', va='top')
    fig.savefig(path, dpi=200, bbox_inches='tight')
    print('그림:', path)


def save_mp4(run, th, near, path, fps=15):
    dt = float(np.median(np.diff(run.t)))
    step = max(1, int(round(1.0 / fps / dt)))
    frames = list(range(0, len(run.t), step))
    fig = plt.figure(figsize=(9.6, 6.6))
    gs = fig.add_gridspec(3, 2, height_ratios=[1.25, 0.8, 0.8], width_ratios=[1, 1.35], hspace=0.38, wspace=0.12)
    a_cam, a_top = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
    a_y, a_v = fig.add_subplot(gs[1, :]), fig.add_subplot(gs[2, :])

    def frame(k):
        for a in (a_cam, a_top, a_y, a_v):
            a.clear()
        draw_camera(a_cam, run, k, th, near)
        a_cam.set_title(f'차가 본 화면   t = {run.t[k]:5.2f} s', fontsize=9, color=INK)
        draw_road(a_top, -3.4, 1.6)
        draw_car(a_top, run.dist[k])
        draw_trigger(a_top, run.dist[k], th)
        draw_light(a_top, run.red[k], run.green[k], 0.75, cs.ROAD_MIN - 0.37)
        a_top.set_title(f'위에서 본 길   앞 범퍼 → 정지선 {run.dist[k] - cs.FRONT:+.2f} m   {run.v[k]:.2f} m/s',
                        fontsize=9, color=INK)
        draw_series(a_y, a_v, run, th, near, upto=k + 1)
        for a in (a_y, a_v):
            a.axvline(run.t[k], color=CAR, lw=0.8)
        return []

    anim = animation.FuncAnimation(fig, frame, frames=frames, blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=2000))
    print('영상:', path, f'({len(frames)}장, {len(frames) / fps:.0f}초, 실제 빠르기)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', help='crosswalk_sim.py run --csv로 남긴 기록')
    ap.add_argument('--params', default='', help='decision_auto에 준 파라미터 파일(stop_line_y를 읽음)')
    ap.add_argument('--png', default='')
    ap.add_argument('--mp4', default='')
    a = ap.parse_args()
    th = read_param(a.params, 'stop_line_y', 285.0)
    near = read_param(a.params, 'stop_line_near_y', 260.0)
    run = Run(a.csv)
    print(f'정지 기준 y {th:.0f} = 뒷바퀴 축 앞 {trigger_dist(th):.3f} m(앞 범퍼 앞 {trigger_dist(th) - cs.FRONT:.3f} m)')
    for k, name in run.events(th):
        print(f'  {run.t[k]:6.2f} s  {name:8}  정지선까지 {run.dist[k]:6.3f} m  {run.v[k]:.2f} m/s  y {run.y[k]:.0f}')
    if a.png:
        save_png(run, th, near, a.png)
    if a.mp4:
        save_mp4(run, th, near, a.mp4)


if __name__ == '__main__':
    main()
