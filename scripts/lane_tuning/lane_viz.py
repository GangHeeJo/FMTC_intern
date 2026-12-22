#!/usr/bin/env python3
"""lane_viz: lane_sim.py run --csv 기록을 그림 한 장이나 움직이는 영상으로 보여 준다(교재 12장).

lane_sim.py는 고치지 않는다. 같은 폴더의 lane_sim.py에서 트랙·카메라 그리기·파라미터 읽기를 가져다 쓰고,
차의 움직임과 조향은 CSV 기록의 값만 쓴다. 영상의 카메라 화면은 기록된 자리에서 다시 그린 것이고(잡음은 새로 뽑음),
화면 위 표시점(검출한 차로 중앙, 기준 자리)은 기록의 값이다.

사용(lane_sim.py와 같은 터미널, 같은 --params·--track):
    python3 lane_sim.py run --params front_1019.yaml --offset 0.10 --time 12 --csv step10.csv
    python3 lane_viz.py step10.csv --params front_1019.yaml --png step10.png
    python3 lane_viz.py step10.csv --params front_1019.yaml --mp4 step10.mp4
    python3 lane_viz.py b002.csv b004.csv b006.csv --label "b 0.002" "b 0.004" "b 0.006" --params front_1019.yaml --png sweep.png
"""
import argparse
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib import animation                     # noqa: E402
from matplotlib.patches import Polygon, Rectangle    # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lane_sim as ls                                # noqa: E402

AXLE_TO_MID = 0.27            # lane_sim.py가 d를 재는 점: 뒷바퀴 축에서 앞으로 0.27 m(앞뒤 바퀴 축 사이)
CAR_LEN, CAR_W, REAR_OVER = 1.03, 0.48, 0.22
HALF_W = 0.24
BAND = 3.0                    # lane_sim.py settle_time()의 ±3 cm

FLOOR, GRASS, LINE = '#6e7072', '#aab7b1', '#f2f2ee'
INK, MUTED = '#1f2328', '#5b6168'
CAR = '#2b6cb0'
TARGET = '#2f855a'
SERIES = ['#2b6cb0', '#d97706', '#7c3aed', '#0f766e']   # 기록 여러 개를 겹칠 때의 순서

plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


class Run:
    """lane_sim.py run --csv 기록 하나와 거기서 다시 구한 차의 자세"""

    def __init__(self, path, track, label=''):
        a = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
        self.label = label or os.path.splitext(os.path.basename(path))[0]
        self.t, self.s, self.d = (a[k].astype(float) for k in ('t', 's', 'd_cm'))
        self.d = self.d / 100.0
        self.steer = a['steer_rad'].astype(float)                 # 빈칸(선을 못 찾음) = nan
        self.wheel = a['wheel_nom_deg'].astype(float)
        self.x_c, self.x_look = a['x_c'].astype(float), a['x_look'].astype(float)
        P = np.array([track.pose_at(float(si)) for si in self.s])  # 가운데 선 위 (x, y, 방향)
        self.px = P[:, 0] - self.d * np.sin(P[:, 2])               # 왼쪽 + 이므로 법선은 (−sin, cos)
        self.py = P[:, 1] + self.d * np.cos(P[:, 2])
        gx, gy = np.gradient(self.px), np.gradient(self.py)
        self.h = np.unwrap(np.arctan2(gy, gx))
        self.ax = self.px - AXLE_TO_MID * np.cos(self.h)          # 뒷바퀴 축 가운데(카메라 그리기 기준)
        self.ay = self.py - AXLE_TO_MID * np.sin(self.h)

    def command_deg(self):
        """카메라 한 장마다 계산한 조향을 펌웨어 목표각(명목 °, + 왼쪽)으로: STN = −steer×2500, 목표 = STN×30/1000.
        중계(decision_auto 10 Hz, cmd_mux 20 Hz)로 늦어지는 것은 넣지 않은 값이다."""
        stn = np.clip(np.round(-np.nan_to_num(self.steer) * 2500.0), -1000, 1000)
        stn[np.abs(stn) < 50] = 0                                  # serial_sender 데드존
        return stn * 30.0 / 1000.0


def settle(run, target_cm):
    """lane_sim.py settle_time()과 같은 셈"""
    out = None
    for ti, di in zip(run.t, run.d * 100.0):
        if abs(di - target_cm) <= BAND:
            out = ti if out is None else out
        else:
            out = None
    return out


def car_corners(x, y, h):
    c, s = math.cos(h), math.sin(h)
    pts = [(-REAR_OVER, -CAR_W / 2), (CAR_LEN - REAR_OVER, -CAR_W / 2),
           (CAR_LEN - REAR_OVER, CAR_W / 2), (-REAR_OVER, CAR_W / 2)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def draw_lane(ax, track, target_cm, x_end):
    """위에서 본 차로(실제 축척). 오른쪽 실선 d=−0.425, 점선 d=+0.425, 왼쪽 차로 바깥 실선 d=+1.275"""
    s = np.linspace(-1.0, min(track.length, x_end + 1.5), 400)
    P = np.array([track.pose_at(float(v)) for v in s])

    def offset(d):
        return P[:, 0] - d * np.sin(P[:, 2]), P[:, 1] + d * np.cos(P[:, 2])

    ax.set_facecolor(GRASS)
    xo, yo = offset(-ls.LANE_HALF - 0.05)
    xi, yi = offset(3 * ls.LANE_HALF + 0.05)
    ax.fill(np.r_[xo, xi[::-1]], np.r_[yo, yi[::-1]], color=FLOOR, lw=0)
    for d in (-ls.LANE_HALF, 3 * ls.LANE_HALF):
        ax.plot(*offset(d), color=LINE, lw=2.0)
    ax.plot(*offset(ls.LANE_HALF), color=LINE, lw=2.0, ls=(0, (6, 6)))
    tx, ty = offset(target_cm / 100.0)
    ax.plot(tx, ty, color=TARGET, lw=1.0, ls=(0, (4, 3)))
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])


def draw_d(ax, runs, target_cm, upto=None, mark_settle=True):
    ax.axhspan(target_cm - BAND, target_cm + BAND, color=TARGET, alpha=0.12, lw=0)
    ax.axhline(target_cm, color=TARGET, lw=1.0, ls=(0, (4, 3)))
    ax.axhline(0, color=MUTED, lw=0.6)
    for i, r in enumerate(runs):
        n = len(r.t) if upto is None else upto
        ax.plot(r.t[:n], 100 * r.d[:n], color=SERIES[i % len(SERIES)], lw=1.6, label=r.label)
        st = settle(r, target_cm) if mark_settle and upto is None else None
        if st is not None:
            ax.plot(st, 100 * np.interp(st, r.t, r.d), 'o', ms=5, color=SERIES[i % len(SERIES)], mec='white')
            if len(runs) == 1:
                ax.annotate(f'{st:.1f}초부터 ±3 cm 안', (st, 100 * np.interp(st, r.t, r.d)), xytext=(8, 10),
                            textcoords='offset points', fontsize=8, color=INK)
    ax.text(0.15, target_cm + BAND + 0.3, f'목표 자리 {target_cm:+.1f} cm, 띠는 ±3 cm', fontsize=8, color=TARGET, va='bottom')
    ax.set_ylabel('차로 가운데에서(cm, + 왼쪽)', fontsize=9)
    ax.set_xlim(0, max(r.t[-1] for r in runs))
    ax.tick_params(labelsize=8)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    if len(runs) > 1:
        ax.legend(fontsize=8, frameon=False, loc='upper right')


def draw_wheel(ax, run, upto=None):
    n = len(run.t) if upto is None else upto
    ax.step(run.t[:n], run.command_deg()[:n], where='post', color=MUTED, lw=1.0, label='조향 명령(목표각)')
    ax.plot(run.t[:n], run.wheel[:n], color=CAR, lw=1.6, label='바퀴(명목각)')
    ax.axhline(0, color=MUTED, lw=0.6)
    ax.set_ylabel('조향(°, + 왼쪽)', fontsize=9)
    ax.set_xlabel('시간(s)', fontsize=9)
    ax.set_xlim(0, run.t[-1])
    ax.legend(fontsize=7.5, frameon=False, loc='lower right')
    ax.tick_params(labelsize=8)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)


def camera(track, run, k, p, rng, grid):
    """기록된 자리에서 본 카메라 화면(RGB)과 lane_trace가 그리는 것과 같은 표시"""
    img = ls.render(track, (run.ax[k], run.ay[k], run.h[k]), grid, rng)[:, :, ::-1].copy()
    return img


def draw_camera(ax, track, run, k, p, rng, grid):
    ax.imshow(camera(track, run, k, p, rng, grid))
    y_eval, y_look = int(p['y_eval_v3']), int(p['y_look_v3'])
    gx, gvp, vpy = float(p['guide_x_v3']), float(p['guide_vp_v3']), float(p['vp_y_v3'])
    x_look0 = gx + (gvp - gx) * (y_eval - y_look) / (y_eval - vpy)
    ax.axhline(y_eval, color='white', lw=0.6, alpha=0.6)
    ax.axhline(y_look, color='white', lw=0.6, alpha=0.6)
    ax.plot(gx, y_eval, 'o', ms=9, mfc='none', mec='white', mew=1.8)
    ax.plot(x_look0, y_look, 'o', ms=9, mfc='none', mec='white', mew=1.8)
    if not math.isnan(run.x_c[k]):
        ax.plot(run.x_c[k], y_eval, 'o', ms=6, color='#f6c343')
    if not math.isnan(run.x_look[k]):
        ax.plot(run.x_look[k], y_look, 'o', ms=6, color='#38d39f')
    ax.set_xlabel('흰 고리 기준 자리, 노랑 y=300·초록 y=200에서 찾은 차로 중앙', fontsize=7, color=INK)
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_xlim(0, ls.W_IMG)
    ax.set_ylim(ls.H_IMG, 0)


def save_png(track, runs, p, path, seed=0):
    target = ls.target_cm(p)
    r = runs[0]
    if len(runs) > 1:                              # 기록 여러 개: 차로 위의 길과 시간에 따른 거리를 겹침
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.2, 6.4), gridspec_kw=dict(height_ratios=[1.1, 1.4]))
        x_end = max(float(np.max(q.px)) for q in runs)
        draw_lane(a1, track, target, x_end)
        for i, q in enumerate(runs):
            a1.plot(q.px, q.py, color=SERIES[i % len(SERIES)], lw=1.8)
        a1.set_xlim(-0.6, x_end + 0.8)
        a1.set_ylim(-0.6, 1.0)
        a1.set_title('위에서 본 차로(실제 축척). 선은 차 가운데가 지나간 길', fontsize=9, color=INK)
        draw_d(a2, runs, target)
        a2.set_xlabel('시간(s)', fontsize=9)
    else:
        fig = plt.figure(figsize=(7.2, 8.0))
        gs = fig.add_gridspec(3, 2, height_ratios=[0.72, 1.1, 0.9], width_ratios=[1.45, 1], hspace=0.32, wspace=0.05)
        a0 = fig.add_subplot(gs[0, :])
        draw_lane(a0, track, target, float(r.px[-1]))
        marks = [k for k in range(len(r.t)) if k == 0 or int(r.t[k] / 4.0) != int(r.t[k - 1] / 4.0)] + [len(r.t) - 1]
        for j, k in enumerate(marks):
            last = j == len(marks) - 1
            a0.add_patch(Polygon(car_corners(r.ax[k], r.ay[k], r.h[k]), closed=True, fc=CAR if last else 'none',
                                 ec=CAR if last else 'white', lw=1.2, alpha=0.85 if last else 0.9, zorder=4))
            a0.plot(r.px[k], r.py[k], 'o', ms=3, color=INK, zorder=6)
            a0.text(r.px[k], r.py[k] - 0.36, f'{r.t[k]:.0f}초', fontsize=7.5, color='white', ha='center', zorder=6)
        a0.plot(r.px, r.py, color='#f6c343', lw=1.4, zorder=5)
        a0.set_xlim(-0.45, float(r.px[-1]) + 0.9)
        a0.set_ylim(-0.58, 0.56)
        a0.set_title('위에서 본 차로(실제 축척). 0·4·8·12초의 차, 노란 선은 차 가운데(●)가 지나간 길, 초록 점선은 목표 자리',
                     fontsize=8.5, color=INK)
        a1 = fig.add_subplot(gs[1, :])
        draw_d(a1, runs, target)
        a1.set_xlabel('시간(s)', fontsize=9)
        a2 = fig.add_subplot(gs[2, 0])
        draw_wheel(a2, r)
        a3 = fig.add_subplot(gs[2, 1])
        draw_camera(a3, track, r, 0, p, np.random.default_rng(seed), ls.ground_grid())
        a3.set_title('0초에 차가 본 화면', fontsize=8, color=INK)
    fig.savefig(path, dpi=200, bbox_inches='tight')
    print('그림:', path)


def save_mp4(track, run, p, path, fps=15, seed=0):
    target = ls.target_cm(p)
    grid = ls.ground_grid()
    rng = np.random.default_rng(seed)
    dt = float(np.median(np.diff(run.t)))
    step = max(1, int(round(1.0 / fps / dt)))
    frames = list(range(0, len(run.t), step))
    fig = plt.figure(figsize=(9.6, 6.4))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.15, 1], width_ratios=[1, 1.15], hspace=0.28, wspace=0.25)
    a_cam, a_top = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
    a_d, a_w = fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])

    def frame(k):
        for a in (a_cam, a_top, a_d, a_w):
            a.clear()
        draw_camera(a_cam, track, run, k, p, rng, grid)
        a_cam.set_title(f'차가 본 화면   t = {run.t[k]:4.1f} s', fontsize=9, color=INK)
        draw_lane(a_top, track, target, float(run.px[-1]))
        a_top.plot(run.px[:k + 1], run.py[:k + 1], color='#f6c343', lw=1.4, zorder=5)
        a_top.add_patch(Polygon(car_corners(run.ax[k], run.ay[k], run.h[k]), closed=True, fc=CAR, ec='white',
                                lw=0.8, zorder=4))
        a_top.set_xlim(-0.5, float(run.px[-1]) + 0.9)
        a_top.set_ylim(-0.58, 0.56)
        a_top.set_title(f'위에서 본 차로   가운데에서 {100 * run.d[k]:+5.1f} cm', fontsize=9, color=INK)
        draw_d(a_d, [run], target, upto=k + 1)
        a_d.set_xlabel('시간(s)', fontsize=9)
        draw_wheel(a_w, run, upto=k + 1)
        for a in (a_d, a_w):
            a.set_xlim(0, run.t[-1])
        a_d.set_ylim(min(-12, target - 6), max(12, 100 * float(np.max(run.d)) + 2))
        a_w.set_ylim(-31, 31)
        return []

    anim = animation.FuncAnimation(fig, frame, frames=frames, blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=2000))
    print('영상:', path, f'({len(frames)}장, {len(frames) / fps:.0f}초, 실제 빠르기)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='+', help='lane_sim.py run --csv로 남긴 기록(여럿이면 겹쳐 그림)')
    ap.add_argument('--label', nargs='*', default=[], help='기록마다 붙일 이름')
    ap.add_argument('--params', default='', help='lane_sim.py에 준 것과 같은 파라미터 파일')
    ap.add_argument('--set', action='append', default=[], help='lane_sim.py에 준 것과 같은 name=value')
    ap.add_argument('--track', default='straight', choices=sorted(ls.TRACKS))
    ap.add_argument('--radius', type=float, default=2.0)
    ap.add_argument('--png', default='')
    ap.add_argument('--mp4', default='')
    a = ap.parse_args()
    track = ls.Track(ls.TRACKS[a.track](a.radius))
    p = ls.load_params(a.params, a.set)
    labels = a.label + [''] * (len(a.csv) - len(a.label))
    runs = [Run(c, track, lb) for c, lb in zip(a.csv, labels)]
    for r in runs:
        st = settle(r, ls.target_cm(p))
        print(f'  {r.label}: 가운데에서 최대 {100 * np.max(np.abs(r.d)):.1f} cm, ±3 cm 안에 들어온 시각 '
              f"{'없음' if st is None else f'{st:.1f}초'}")
    if a.png:
        save_png(track, runs, p, a.png)
    if a.mp4:
        save_mp4(track, runs[0], p, a.mp4)


if __name__ == '__main__':
    main()
