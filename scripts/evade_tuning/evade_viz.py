#!/usr/bin/env python3
"""evade_viz: evade_sim.py의 기록(--csv)을 위에서 본 움직임 영상과 그림으로 보여 준다(교재 17장).

evade_sim.py와 노드는 고치지 않는다. 기록의 차 자리·상태·속도·조향으로 차를 다시 그리고,
  · 라이다 점과 앞·옆 구역의 점 수는 evade_sim과 같은 스캔 계산(scan_ranges)으로 그 자리에서 다시 만들어 센다
    (잡음만 다르므로 점 수는 obs_evade가 센 값과 몇 개 다를 수 있다),
  · 차선 카메라 화면은 lane_sim의 카메라 모형으로 그 자리에서 다시 그린다(장애물은 그리지 않음, evade_sim과 같음),
  · obs_evade 출력을 파일로 남겼으면(--log) 감지·단계 끝·복귀 순간과 그때의 화면 조건을 함께 적는다
    (기록과 로그의 시각은 '상태가 바뀐 순간'으로 맞추므로 0.1초 안팎 어긋날 수 있다).

기록(17.8절. 세 노드 중 obs_evade는 출력을 파일로도 남기게 켠다):
    RCUTILS_LOGGING_BUFFERED_STREAM=0 ros2 run obs_evade obs_evade --ros-args \\
        --params-file ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml 2>&1 | tee oe_one.log
    python3 evade_sim.py one --lidar &
    python3 evade_sim.py one --csv one.csv
한 번의 주행(그림·영상):
    python3 evade_viz.py one.csv --log oe_one.log --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml \\
        --png one.png --mp4 one.mp4
여러 주행 비교(그림 17-3·표 17-5처럼 같은 시각의 차를 나란히):
    python3 evade_viz.py v047.csv v035.csv t035.csv --label "화면 0.47" "화면 0.35" "시간 0.35" \\
        --png cmp.png --mp4 cmp.mp4
작업 공간을 source한 터미널에서 실행한다(evade_sim → lane_sim → lane_trace를 불러 씀).
"""
import argparse
import csv
import math
import os
import re
import sys
import textwrap

import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib import animation, font_manager        # noqa: E402
from matplotlib.collections import LineCollection     # noqa: E402
from matplotlib.patches import Polygon, Rectangle     # noqa: E402

STATES = ('LANE2', 'TO_LANE1', 'LANE1', 'TO_LANE2')
STATE_COL = {'LANE2': '#2f6fdf', 'TO_LANE1': '#e07b1f', 'LANE1': '#1f8a4c', 'TO_LANE2': '#8b45e6'}
STATE_KO = {'LANE2': '2차로 주행(앞 구역을 봄)', 'TO_LANE1': '2→1 차로 바꾸는 중',
            'LANE1': '1차로 주행(앞·오른쪽 옆을 봄)', 'TO_LANE2': '1→2 차로 바꾸는 중'}
INK, MUTED, FAINT = '#1f2328', '#5b6168', '#c9ced4'
ROAD, GRASS, PAINT = '#5f6368', '#a9cdb0', '#f4f4f4'
OBS, ZONE, SIDE, HIT, ALERT = '#c62828', '#f59e0b', '#38bdf8', '#ffd400', '#c62828'
RUN_COL = ['#1f2328', '#0e7490', '#a16207', '#6d28d9']
CIRCLED = '①②③④⑤⑥⑦⑧⑨⑩'
Y_LO, Y_HI = -0.75, 1.6                               # 위에서 본 그림의 옆 범위(m)


def set_font():
    """한글 글꼴(있는 것 중 첫째)"""
    have = {f.name for f in font_manager.fontManager.ttflist}
    for name in ('Noto Sans CJK KR', 'NanumGothic', 'Malgun Gothic', 'Noto Sans CJK JP', 'UnDotum'):
        if name in have:
            plt.rcParams['font.family'] = [name, 'DejaVu Sans']
            break
    plt.rcParams['axes.unicode_minus'] = False


def load_sim(sim_dir):
    """evade_sim(시나리오·차 치수·스캔 계산)을 불러온다. evade_sim이 lane_sim(카메라 모형)을 함께 불러온다"""
    here = os.path.dirname(os.path.abspath(__file__))
    for d in [sim_dir, here, os.path.expanduser('~/s1_ws/src/S1/scripts/evade_tuning')]:
        if d and os.path.exists(os.path.join(d, 'evade_sim.py')):
            sys.path.insert(0, os.path.abspath(d))
            import evade_sim
            return evade_sim
    sys.exit('evade_sim.py를 찾지 못함: --sim-dir로 scripts/evade_tuning 폴더를 알려 준다')


def read_params(path):
    """obs_evade 부분의 구역 설정(없으면 obs_evade 기본값)"""
    p = {}
    if path:
        with open(os.path.expanduser(path), encoding='utf-8') as f:
            p = (yaml.safe_load(f).get('obs_evade') or {}).get('ros__parameters') or {}
    return dict(near=p.get('roi_near', 1.0), far=p.get('roi_far', 1.15), half=p.get('roi_half_width', 0.4),
                min_points=p.get('min_points', 30), min_scans=p.get('min_scans', 6),
                rearm=p.get('rearm_delay_s', 2.0),
                side_ahead=p.get('side_ahead', 0.8), side_behind=p.get('side_behind', 0.2),
                side_lat_min=p.get('side_lat_min', 0.2), side_lat_max=p.get('side_lat_max', 1.0),
                side_min_points=p.get('side_min_points', 10), side_clear=p.get('side_clear_scans', 5))


LOG_RE = re.compile(r'(\d{9,}\.\d+)\D.*?\[obs_evade\]:\s*(.*)')


def read_log(path):
    """obs_evade 출력에서 (시각, 내용)"""
    out = []
    with open(os.path.expanduser(path), encoding='utf-8', errors='replace') as f:
        for line in f:
            m = LOG_RE.search(line)
            if m:
                out.append((float(m.group(1)), m.group(2).strip()))
    return out


class Run:
    """evade_sim 기록 한 개: 차의 자리, 다시 만든 스캔과 구역 점 수, obs_evade 로그"""

    def __init__(self, path, es, scenario, p, log=None, label=None):
        with open(path, newline='') as f:
            rows = list(csv.DictReader(f))
        if not rows:
            sys.exit(f'{path}: 기록이 비어 있음')
        self.es, self.p, self.label = es, p, label or os.path.splitext(os.path.basename(path))[0]
        self.obs = es.SCENARIOS[scenario]['obs']
        col = lambda k: np.array([float(r[k]) for r in rows])            # noqa: E731
        self.t, self.x, self.y = col('t'), col('X'), col('Y')
        self.h = np.radians(col('heading_deg'))
        self.speed, self.stn = col('speed'), col('stn')
        self.ymin, self.ymax = col('car_ymin'), col('car_ymax')
        self.state = [r['state'] for r in rows]
        self.mode = None
        moving = np.nonzero(self.speed > 0)[0]
        self.t_go = self.t[moving[0]] if len(moving) else self.t[0]     # 처음 움직인 시각(비교 영상의 0초)
        self.clearance()
        if self.hit_t is not None:                     # evade_sim은 부딪쳐도 멈추지 않으므로 그 뒤는 그리지 않음
            keep = np.searchsorted(self.t, self.hit_t, 'right') + 1
            for k in ('t', 'x', 'y', 'h', 'speed', 'stn', 'ymin', 'ymax'):
                setattr(self, k, getattr(self, k)[:keep])
            self.state = self.state[:keep]
            hit = self.hit_t
            self.clearance()
            self.hit_t = hit
        self.make_scans()
        self.events = self.align(read_log(log)) if log else []

    # ------------------------------------------------------------ 자리
    def pose(self, t):
        return (float(np.interp(t, self.t, self.x)), float(np.interp(t, self.t, self.y)),
                float(np.interp(t, self.t, self.h)))

    def idx(self, t):
        return int(np.clip(np.searchsorted(self.t, t, 'right') - 1, 0, len(self.t) - 1))

    def state_at(self, t):
        return self.state[self.idx(t)]

    def transitions(self):
        return [(self.t[i], s) for i, s in enumerate(self.state) if i == 0 or s != self.state[i - 1]]

    def clearance(self):
        """장애물과 차체 사이 가장 짧은 거리(evade_sim과 같은 계산, 0.02초 간격으로 다시 셈)"""
        es = self.es
        tt = np.append(np.arange(self.t[0], self.t[-1], 0.02), self.t[-1])
        c = [min(es.box_dist(es.car_corners(*self.pose(t)), ox, oy) for ox, oy in self.obs) for t in tt]
        self.ct, self.clear = tt, np.array(c)
        self.clear_min = np.minimum.accumulate(self.clear)
        hit = np.nonzero(self.clear <= 0)[0]
        self.hit_t = tt[hit[0]] if len(hit) else None

    # ------------------------------------------------------------ 스캔
    def car_to_world(self, x, y, h, ahead, right):
        """차 기준(라이다에서 앞·오른쪽) → 길 좌표"""
        lx, ly = x + self.es.LIDAR_X * math.cos(h), y + self.es.LIDAR_X * math.sin(h)
        left = -np.asarray(right)
        ahead = np.asarray(ahead)
        return lx + ahead * math.cos(h) - left * math.sin(h), ly + ahead * math.sin(h) + left * math.cos(h)

    def make_scans(self, seed=2):
        """10 Hz로 그 자리의 스캔을 다시 만들고 obs_evade scan_callback과 같은 식으로 구역 점을 센다"""
        es, p = self.es, self.p
        rng = np.random.default_rng(seed)
        self.st = np.arange(self.t[0], self.t[-1], 0.1)
        self.scan_xy, self.front_mask, self.front_n, self.side_n = [], [], [], []
        self.front_run, self.side_empty = [], []
        run = empty = 0
        starts = np.array([ts for ts, _ in self.transitions()])
        for t in self.st:
            x, y, h = self.pose(t)
            amin, inc, r = es.scan_ranges(x, y, h, self.obs, rng=rng)
            ang = amin + inc * np.arange(len(r))
            ok = (r > 0.1) & (r < 5.0)                              # obs_evade와 같이 0.1~5 m만 씀
            ahead, right = -r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
            front = (ahead > p['near']) & (ahead < p['far']) & (np.abs(right) < p['half'])
            side = ((ahead < p['side_ahead']) & (ahead > -p['side_behind'])
                    & (right > p['side_lat_min']) & (right < p['side_lat_max']))
            s = self.state_at(t)
            since = t - starts[max(np.searchsorted(starts, t, 'right') - 1, 0)]   # 이 상태가 된 뒤 지난 시간
            if s in ('LANE2', 'LANE1') and since >= p['rearm'] and front.sum() >= p['min_points']:
                run += 1
            else:
                run = 0
            empty = (0 if side.sum() >= p['side_min_points'] else empty + 1) if s == 'LANE1' else 0
            self.scan_xy.append(self.car_to_world(x, y, h, ahead, right))
            self.front_mask.append(front | side)
            self.front_n.append(int(front.sum()))
            self.side_n.append(int(side.sum()))
            self.front_run.append(run)
            self.side_empty.append(empty)
        self.front_n, self.side_n = np.array(self.front_n), np.array(self.side_n)
        self.front_run = np.array(self.front_run)
        det = np.nonzero((self.front_run >= p['min_scans'])
                         & np.array([self.state_at(t) == 'LANE2' for t in self.st]))[0]
        self.redetect_t = self.st[det[0]] if len(det) else None

    def scan_k(self, t):
        return int(np.clip(np.searchsorted(self.st, t, 'right') - 1, 0, len(self.st) - 1))

    # ------------------------------------------------------------ 로그
    def align(self, events):
        """로그의 'State -> X'와 기록의 상태 바뀜을 차례로 짝지어 로그 시각을 기록 시각으로 옮긴다"""
        for _, msg in events:
            m = re.search(r'change_mode=(\w+)', msg)
            if m:
                self.mode = m.group(1)
        trans = self.transitions()[1:]
        diffs, j = [], 0
        for lt, msg in events:
            if not msg.startswith('State -> '):
                continue
            s = msg.split('->', 1)[1].strip()
            while j < len(trans) and trans[j][1] != s:
                j += 1
            if j < len(trans):
                diffs.append(trans[j][0] - lt)
                j += 1
        if not diffs:
            print(f'  {self.label}: 로그와 기록의 상태 바뀜을 맞추지 못해 로그를 쓰지 않음')
            return []
        off = float(np.median(diffs))
        return [(lt + off, msg) for lt, msg in events if self.t[0] - 1.0 <= lt + off <= self.t[-1] + 1.0]

    def key_events(self):
        """사진으로 남길 순간: 감지, 단계 끝, 옆이 빔(로그가 없으면 상태 바뀜)"""
        keys = []
        for t, msg in self.events:
            m = re.match(r'(TO_LANE\d) (?:단계|step) (\d)/(\d)', msg)
            why = msg.split(':', 1)[1].strip() if ':' in msg else ''
            if msg.startswith('Obstacle Detected'):
                keys.append((t, '감지', 'Obstacle Detected!'))
            elif m and '끝' in msg:                                     # vision: 단계가 끝난 순간
                keys.append((t, f'{m.group(1)} 단계 {m.group(2)}/{m.group(3)} 끝', why))
            elif m and int(m.group(2)) > 1:                             # timed: 다음 단계가 시작한 순간
                keys.append((t, f'{m.group(1)} 단계 {int(m.group(2)) - 1}/{m.group(3)} 끝(시간)', f'다음: {why}'))
            elif msg.startswith('Right side clear') or msg.startswith('Obstacle not seen'):
                keys.append((t, '옆이 빔 → 복귀', ''))
            elif msg.startswith('State -> LANE') and self.mode == 'timed':
                keys.append((t, msg.replace('State -> ', '상태 → '), '시간표 끝'))
        if not keys:
            keys = [(t, f'상태 → {s}', '') for t, s in self.transitions()[1:]]
        keys = [k for k in keys if k[0] <= self.end_t()]
        if self.hit_t is not None:
            keys.append((self.hit_t, '부딪침', 'evade_sim 차체가 장애물에 닿음'))
        return keys[:8]

    def end_t(self):
        return self.t[-1]


# ================================================================ 그리기 조각
def draw_road(ax, es, x0, x1, ylabels=True):
    """위에서 본 2차로 길(lane_sim과 같은 치수: 차로 0.85 m, 선 0.05 m, 점선 0.5 m 칠·0.5 m 빈칸)"""
    lh, lw = es.ls.LANE_HALF, es.ls.LINE_HALF
    ax.set_facecolor(GRASS)
    ax.add_patch(Rectangle((x0 - 1, -lh - 0.05), x1 - x0 + 2, 4 * lh + 0.1, color=ROAD, lw=0, zorder=0))
    for yc in (-lh, 3 * lh):
        ax.add_patch(Rectangle((x0 - 1, yc - lw), x1 - x0 + 2, 2 * lw, color=PAINT, lw=0, zorder=1))
    for k in range(int(math.floor(x0)) - 1, int(math.ceil(x1)) + 1):
        ax.add_patch(Rectangle((k, lh - lw), es.ls.DASH_ON, 2 * lw, color=PAINT, lw=0, zorder=1))
    ax.set_xlim(x0, x1)
    ax.set_ylim(Y_LO, Y_HI)
    ax.set_aspect('equal')
    if ylabels:
        ax.set_yticks([0.0, es.LANE1_Y], ['2차로', '1차로'])
    else:
        ax.set_yticks([])
    ax.tick_params(labelsize=8, colors=MUTED)
    for s in ax.spines.values():
        s.set_visible(False)


def draw_obstacles(ax, run):
    es = run.es
    for ox, oy in run.obs:
        ax.add_patch(Rectangle((ox, oy - es.OBS_W / 2), es.OBS_L, es.OBS_W, fc=OBS, ec='white', lw=1.0, zorder=3))


def draw_trail(ax, run, t, lw=2.4):
    """지금까지 지나온 길(색 = 상태)"""
    k = np.searchsorted(run.t, t, 'right')
    if k < 2:
        return
    pts = np.column_stack([run.x[:k], run.y[:k]])
    seg = np.stack([pts[:-1], pts[1:]], axis=1)
    cols = [STATE_COL.get(s, MUTED) for s in run.state[1:k]]
    ax.add_collection(LineCollection(seg, colors=cols, linewidths=lw, zorder=4, capstyle='round'))


def car_poly(run, t, **kw):
    x, y, h = run.pose(t)
    return Polygon(run.es.car_corners(x, y, h), closed=True, **kw)


def zone_poly(run, x, y, h, ahead0, ahead1, right0, right1, **kw):
    a = [ahead0, ahead1, ahead1, ahead0]
    r = [right0, right0, right1, right1]
    wx, wy = run.car_to_world(x, y, h, a, r)
    return Polygon(np.column_stack([wx, wy]), closed=True, **kw)


def draw_car_now(ax, run, t, zones=True, points=True):
    """지금의 차·라이다 점·구역"""
    p = run.p
    x, y, h = run.pose(t)
    s = run.state_at(t)
    k = run.scan_k(t)
    if zones:
        if s in ('LANE2', 'LANE1'):   # obs_evade는 이 두 상태에서만 앞 구역을 셈
            on = run.front_n[k] >= p['min_points']
            ax.add_patch(zone_poly(run, x, y, h, p['near'], p['far'], -p['half'], p['half'],
                                   fc=ZONE, alpha=0.55 if on else 0.22, ec=ZONE, lw=1.2 if on else 0.6, zorder=5))
        else:                                             # 차로를 바꾸는 동안은 세지 않음(테두리만)
            ax.add_patch(zone_poly(run, x, y, h, p['near'], p['far'], -p['half'], p['half'],
                                   fc='none', ec=ZONE, lw=0.8, ls='--', zorder=5))
        if s == 'LANE1':
            son = run.side_n[k] >= p['side_min_points']
            ax.add_patch(zone_poly(run, x, y, h, -p['side_behind'], p['side_ahead'], p['side_lat_min'],
                                   p['side_lat_max'], fc=SIDE, alpha=0.5 if son else 0.2, ec=SIDE,
                                   lw=1.2 if son else 0.6, zorder=5))
    if points:
        wx, wy = run.scan_xy[k]
        m = run.front_mask[k]
        ax.scatter(wx[~m], wy[~m], s=4, c=HIT, lw=0, zorder=6)
        ax.scatter(wx[m], wy[m], s=7, c=ALERT, lw=0, zorder=6)
    ax.add_patch(car_poly(run, t, fc='#dbe7ff', ec=INK, lw=1.2, alpha=0.9, zorder=7))
    lx, ly = x + run.es.LIDAR_X * math.cos(h), y + run.es.LIDAR_X * math.sin(h)
    ax.plot([lx], [ly], 'o', ms=4, color=INK, zorder=8)


def obstacle_spans(run):
    """차체가 장애물과 길 방향으로 겹친 시간 구간(옆 위치 그림에 장애물 자리를 칠할 때)"""
    es, spans = run.es, []
    for ox, oy in run.obs:
        on = []
        for x, y, h in zip(run.x, run.y, run.h):
            xs = [c[0] for c in es.car_corners(x, y, h)]
            on.append(max(xs) >= ox and min(xs) <= ox + es.OBS_L)
        on = np.array(on)
        edges = np.flatnonzero(np.diff(np.r_[0, on.astype(int), 0]))
        for a, b in zip(edges[::2], edges[1::2]):
            spans.append((run.t[a], run.t[b - 1], oy))
    return spans


def draw_lateral(ax, run, t, full=False):
    """옆 위치 Y(띠 = 차체가 차지한 폭, 색 = 상태)"""
    es = run.es
    tt = run.t
    upto = tt <= t
    ax.fill_between(tt, run.ymin, run.ymax, color=FAINT, alpha=0.35, lw=0)
    st = np.array(run.state)
    for s in STATES:
        ax.fill_between(tt, run.ymin, run.ymax, where=upto & (st == s), color=STATE_COL[s], alpha=0.55, lw=0)
    for a, b, oy in obstacle_spans(run):
        ax.add_patch(Rectangle((a, oy - es.OBS_W / 2), b - a, es.OBS_W, fc=OBS, alpha=0.35, ec=OBS, lw=0.8,
                               hatch='////', zorder=2))
    for yy in (0.0, es.LANE1_Y):
        ax.axhline(yy, color=MUTED, lw=0.6, ls=':')
    for yy in (es.LINE_R, es.LINE_L):
        ax.axhline(yy, color=ALERT, lw=0.8, ls='--')
    ax.text(tt[0], es.LINE_L + 0.03, '바깥 실선 안쪽', fontsize=7, color=ALERT, va='bottom')
    if not full:
        ax.axvline(t, color=INK, lw=0.8)
    ax.set_xlim(tt[0], tt[-1])
    ax.set_ylim(-0.75, 1.45)
    ax.set_yticks([0.0, es.LANE1_Y], ['2차로', '1차로'])
    ax.set_ylabel('옆 위치', fontsize=8, color=MUTED)
    style(ax)


def draw_controls(ax, run, t, vmax=None, full=False):
    """조향 명령(STN/1000, 왼쪽 +)과 속도(m/s)"""
    ax.plot(run.t, run.stn / 1000.0, color=FAINT, lw=1.0)
    ax.plot(run.t, run.speed, color=FAINT, lw=1.0)
    k = np.searchsorted(run.t, t, 'right')
    ax.plot(run.t[:k], run.stn[:k] / 1000.0, color='#b45309', lw=1.4, label='조향 명령 (STN/1000, 왼쪽 +)')
    ax.plot(run.t[:k], run.speed[:k], color='#0f766e', lw=1.4, label='속도 (m/s)')
    ax.axhline(0, color=MUTED, lw=0.6)
    if not full:
        ax.axvline(t, color=INK, lw=0.8)
    ax.set_xlim(run.t[0], run.t[-1])
    ax.set_ylim(-1.15, 1.15)
    ax.legend(loc='lower left', fontsize=7, frameon=False, ncol=2)
    ax.set_xlabel('시간 (s, evade_sim 시작부터)', fontsize=8, color=MUTED)
    style(ax)


def style(ax):
    ax.tick_params(labelsize=7, colors=MUTED)
    for name in ('top', 'right'):
        ax.spines[name].set_visible(False)
    for name in ('left', 'bottom'):
        ax.spines[name].set_color(FAINT)
    ax.grid(axis='y', color='#eef0f2', lw=0.6)


def camera_image(run, t, rng):
    """lane_sim 카메라 모형으로 그 자리의 차선 카메라 화면(640×480, RGB)"""
    ls = run.es.ls
    img = ls.render(TRACK, run.pose(t), GRID, rng)
    return img[:, :, ::-1]


def view_range(runs):
    x0 = min(min(r.x.min() for r in runs) - 0.6, 0.0 - 0.6)
    x1 = max(max(r.x.max() for r in runs) + 1.4, max(ox + r.es.OBS_L for r in runs for ox, _ in r.obs) + 1.0)
    return x0, x1


def follow(x0, x1, xc, width=10.0):
    """길이 길면 차를 따라가는 창"""
    if x1 - x0 <= width + 2:
        return x0, x1
    a = min(max(xc - 3.0, x0), x1 - width)
    return a, a + width


# ================================================================ 한 번의 주행
def info_lines(run, t):
    p, k = run.p, run.scan_k(t)
    s = run.state_at(t)
    i = run.idx(t)
    lines = [(f'앞 구역 점 {run.front_n[k]}개 (기준 {p["min_points"]})', ALERT if run.front_n[k] >= p['min_points'] else INK),
             (f'   기준 넘은 스캔 연속 {min(run.front_run[k], p["min_scans"])}/{p["min_scans"]}', INK)]
    if s == 'LANE1':
        lines += [(f'옆 구역 점 {run.side_n[k]}개 (기준 {p["side_min_points"]})', INK),
                  (f'   빈 스캔 연속 {min(run.side_empty[k], p["side_clear"])}/{p["side_clear"]} → 복귀', INK)]
    else:
        lines += [('옆 구역: 1차로에서만 봄', MUTED), ('', INK)]
    cm = run.clear_min[min(np.searchsorted(run.ct, t), len(run.ct) - 1)]
    lines += [(f'속도 {run.speed[i]:.2f} m/s   조향 {int(run.stn[i]):+d}', INK),
              (f'장애물과 가장 가까이(지금까지) {cm:.2f} m' if cm > 0 else '장애물에 부딪침', ALERT if cm <= 0 else INK)]
    return lines


def draw_info(ax, run, t):
    ax.axis('off')
    s = run.state_at(t)
    ax.text(0.0, 1.0, f't = {t:5.1f} s', fontsize=13, color=INK, va='top', transform=ax.transAxes)
    ax.text(0.0, 0.86, f' {s} ', fontsize=11, color='white', va='top', transform=ax.transAxes,
            bbox=dict(fc=STATE_COL.get(s, MUTED), ec='none', boxstyle='round,pad=0.25'))
    ax.text(0.40, 0.855, STATE_KO.get(s, ''), fontsize=8.5, color=INK, va='top', transform=ax.transAxes)
    y = 0.72
    for txt, c in info_lines(run, t):
        ax.text(0.0, y, txt, fontsize=8.5, color=c, va='top', transform=ax.transAxes)
        y -= 0.065
    ax.text(0.0, y - 0.01, 'obs_evade 로그' if run.events else 'obs_evade 로그 없음(--log)', fontsize=8,
            color=MUTED, va='top', transform=ax.transAxes)
    y -= 0.075
    shown = [(et, m) for et, m in run.events if et <= t][-5:]
    for et, m in shown:
        for j, part in enumerate(textwrap.wrap(m, 44)[:2]):
            ax.text(0.0, y, (f'{et:5.1f} ' if j == 0 else '      ') + part, fontsize=7, color=INK,
                    va='top', transform=ax.transAxes)
            y -= 0.05


def single_layout():
    fig = plt.figure(figsize=(12.8, 7.2))
    gs = fig.add_gridspec(3, 3, height_ratios=[1.35, 1, 1], width_ratios=[1.0, 1.45, 0.95],
                          left=0.05, right=0.99, top=0.95, bottom=0.07, hspace=0.32, wspace=0.18)
    return fig, dict(top=fig.add_subplot(gs[0, :]), cam=fig.add_subplot(gs[1:, 0]),
                     lat=fig.add_subplot(gs[1, 1]), ctl=fig.add_subplot(gs[2, 1]), info=fig.add_subplot(gs[1:, 2]))


def draw_single_frame(fig, ax, run, t, x0, x1, rng):
    for a in ax.values():
        a.clear()
    es = run.es
    xc = run.pose(t)[0]
    a0, a1 = follow(x0, x1, xc)
    draw_road(ax['top'], es, a0, a1)
    draw_obstacles(ax['top'], run)
    draw_trail(ax['top'], run, t)
    draw_car_now(ax['top'], run, t)
    ax['top'].set_xlabel('길 방향 X (m)', fontsize=8, color=MUTED)
    ax['top'].set_title(f'{run.label} — 위에서 본 차 · 라이다 점(노랑, 구역 안은 빨강) · 앞 구역(주황, 차로를 바꾸는 동안은 '
                        '점선 = 세지 않음) · 옆 구역(하늘, 1차로에서만)', fontsize=9, color=INK, loc='left')
    ax['cam'].imshow(camera_image(run, t, rng))
    ax['cam'].set_xticks([])
    ax['cam'].set_yticks([])
    ax['cam'].set_title('차선 카메라 화면(모형, 장애물은 안 그림)', fontsize=9, color=INK, loc='left')
    draw_lateral(ax['lat'], run, t)
    draw_controls(ax['ctl'], run, t)
    draw_info(ax['info'], run, t)


def save_single_mp4(run, path, fps, speedup):
    fig, ax = single_layout()
    x0, x1 = view_range([run])
    rng = np.random.default_rng(1)
    times = np.arange(run.t[0], run.end_t(), speedup / fps)
    writer = animation.FFMpegWriter(fps=fps, bitrate=2400)
    with writer.saving(fig, path, dpi=100):
        for t in times:
            draw_single_frame(fig, ax, run, t, x0, x1, rng)
            writer.grab_frame()
    plt.close(fig)
    print(f'영상: {path} ({len(times)}장, {len(times) / fps:.0f}초)')


def save_single_png(run, path):
    keys = run.key_events()
    ncam = len(keys)
    ncol = 4
    nrow_cam = max(1, math.ceil(ncam / ncol))
    fig = plt.figure(figsize=(12.0, 3.4 + 2.35 * nrow_cam + 3.2))
    gs = fig.add_gridspec(1 + nrow_cam + 2, ncol, height_ratios=[2.6] + [2.35] * nrow_cam + [1.7, 1.4],
                          left=0.06, right=0.98, top=0.95, bottom=0.05, hspace=0.45, wspace=0.08)
    es = run.es
    x0, x1 = view_range([run])
    top = fig.add_subplot(gs[0, :])
    draw_road(top, es, x0, x1)
    draw_obstacles(top, run)
    for tb in np.arange(run.t[0], run.end_t(), 2.0):                 # 2초마다의 차(그림 17-3처럼)
        top.add_patch(car_poly(run, tb, fc='none', ec='white', lw=0.8, alpha=0.8, zorder=5))
    draw_trail(top, run, run.end_t())
    if run.redetect_t is not None or keys:
        td = keys[0][0] if keys and keys[0][1] == '감지' else (run.redetect_t or run.t[0])
        draw_car_now(top, run, td, points=True)
    if run.hit_t is not None:
        top.add_patch(car_poly(run, run.hit_t, fc=ALERT, ec='white', lw=1.0, alpha=0.6, zorder=8))
    for n, (tk, title, _) in enumerate(keys):
        x, y, h = run.pose(tk)
        fx, fy = x + es.FRONT * math.cos(h), y + es.FRONT * math.sin(h)
        top.plot([fx], [fy], 'o', ms=13, mfc='white', mec=INK, mew=0.8, zorder=9)
        top.text(fx, fy, str(n + 1), fontsize=8, ha='center', va='center', color=INK, zorder=10)
    for s in STATES:
        top.plot([], [], color=STATE_COL[s], lw=3, label=s)
    top.legend(loc='lower right', bbox_to_anchor=(1.0, 1.0), ncol=4, fontsize=8, frameon=False)
    top.set_xlabel('길 방향 X (m)', fontsize=8, color=MUTED)
    cm = run.clear.min()
    top.set_title(f'{run.label}: 장애물과 가장 가까이 {cm:.2f} m' if cm > 0 else f'{run.label}: 장애물에 부딪침',
                  fontsize=11, color=INK if cm > 0 else ALERT, loc='left')
    rng = np.random.default_rng(1)
    for n, (tk, title, why) in enumerate(keys):
        a = fig.add_subplot(gs[1 + n // ncol, n % ncol])
        a.imshow(camera_image(run, tk, rng))
        a.set_xticks([])
        a.set_yticks([])
        for s in a.spines.values():
            s.set_color(STATE_COL.get(run.state_at(tk + 0.05), MUTED))
            s.set_linewidth(2)
        a.set_title(f'{n + 1}  {tk:.1f} s  {title}', fontsize=8.5, color=INK, loc='left')
        if why:
            a.text(0.02, 0.03, textwrap.shorten(why, 40), fontsize=7, color='white', transform=a.transAxes,
                   bbox=dict(fc='#000000aa', ec='none', pad=1.5))
    lat = fig.add_subplot(gs[1 + nrow_cam, :])
    draw_lateral(lat, run, run.end_t(), full=True)
    lat.set_title('옆 위치(띠 = 차체 폭, 빗금 = 차가 장애물 옆을 지나는 동안의 장애물 자리)', fontsize=9, loc='left', color=INK)
    ctl = fig.add_subplot(gs[2 + nrow_cam, :], sharex=lat)
    draw_controls(ctl, run, run.end_t(), full=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f'그림: {path}')


# ================================================================ 여러 주행 비교
def cmp_title(run, t):
    s = run.state_at(t)
    k = min(np.searchsorted(run.ct, t), len(run.ct) - 1)
    cm = run.clear_min[k]
    mode = f' [{run.mode}]' if run.mode else ''
    if cm <= 0:
        return f'{run.label}{mode} — {s} — 장애물에 부딪침', ALERT
    return f'{run.label}{mode} — {s} — 장애물과 가장 가까이 {cm:.2f} m', INK


def cmp_layout(n):
    fig = plt.figure(figsize=(11.0, 2.25 * n + 2.4))
    gs = fig.add_gridspec(n + 1, 1, height_ratios=[1.0] * n + [0.95], left=0.08, right=0.97, top=0.93,
                          bottom=0.07, hspace=0.42)
    return fig, [fig.add_subplot(gs[i, 0]) for i in range(n)], fig.add_subplot(gs[n, 0])


def draw_clear_series(ax, runs, tau, full=False):
    """장애물까지 거리(가로 = 처음 움직인 때부터 시간)"""
    for i, r in enumerate(runs):
        c = RUN_COL[i % len(RUN_COL)]
        x = r.ct - r.t_go
        ax.plot(x, np.maximum(r.clear, -0.05), color=FAINT, lw=1.0)
        k = np.searchsorted(x, tau, 'right')
        ax.plot(x[:k], np.maximum(r.clear[:k], -0.05), color=c, lw=1.6)
        if k:
            ax.text(x[k - 1] + 0.2, max(r.clear[k - 1], -0.05), r.label, fontsize=7.5, color=c, va='center')
        if r.hit_t is not None and r.hit_t <= tau + r.t_go:
            ax.plot([r.hit_t - r.t_go], [0], 'x', ms=8, mew=2, color=ALERT)
    ax.axhline(0, color=ALERT, lw=0.9, ls='--')
    ax.text(0.2, 0.03, '0 = 부딪침', fontsize=7, color=ALERT)
    if not full:
        ax.axvline(tau, color=INK, lw=0.8)
    ax.set_ylim(-0.1, 2.5)
    ax.set_xlim(0, max(r.end_t() - r.t_go for r in runs) + 3.0)
    ax.set_ylabel('장애물까지 (m)', fontsize=8, color=MUTED)
    ax.set_xlabel('시간 (s, 차가 처음 움직인 때부터)', fontsize=8, color=MUTED)
    style(ax)


def draw_cmp_frame(fig, tops, bottom, runs, tau, x0, x1):
    for a in tops + [bottom]:
        a.clear()
    for a, r in zip(tops, runs):
        draw_road(a, r.es, x0, x1)
        draw_obstacles(a, r)
        tt = min(max(tau + r.t_go, r.t[0]), r.end_t())
        draw_trail(a, r, tt)
        draw_car_now(a, r, tt, zones=True, points=False)
        txt, c = cmp_title(r, tt)
        a.set_title(txt, fontsize=9.5, color=c, loc='left')
        if r.hit_t is not None and tt >= r.end_t():
            a.add_patch(car_poly(r, r.hit_t, fc=ALERT, ec='white', lw=1.0, alpha=0.6, zorder=9))
    tops[-1].set_xlabel('길 방향 X (m)', fontsize=8, color=MUTED)
    draw_clear_series(bottom, runs, tau)
    fig.suptitle(f'출발 뒤 {tau:5.1f} s   같은 시각의 차(색 = 상태: 파랑 LANE2, 주황 TO_LANE1, 초록 LANE1, 보라 TO_LANE2)',
                 fontsize=10.5, color=INK, x=0.07, ha='left')


def save_cmp_mp4(runs, path, fps, speedup):
    fig, tops, bottom = cmp_layout(len(runs))
    x0, x1 = view_range(runs)
    times = np.arange(0.0, max(r.end_t() - r.t_go for r in runs) + 1.0, speedup / fps)
    writer = animation.FFMpegWriter(fps=fps, bitrate=2400)
    with writer.saving(fig, path, dpi=100):
        for tau in times:
            draw_cmp_frame(fig, tops, bottom, runs, tau, x0, x1)
            writer.grab_frame()
    plt.close(fig)
    print(f'영상: {path} ({len(times)}장, {len(times) / fps:.0f}초)')


def save_cmp_png(runs, path):
    fig, tops, bottom = cmp_layout(len(runs))
    x0, x1 = view_range(runs)
    for a, r in zip(tops, runs):
        draw_road(a, r.es, x0, x1)
        draw_obstacles(a, r)
        for tb in np.arange(r.t[0], r.end_t(), 2.0):
            a.add_patch(car_poly(r, tb, fc='none', ec='white', lw=0.8, alpha=0.8, zorder=5))
        draw_trail(a, r, r.end_t())
        if r.hit_t is not None:
            a.add_patch(car_poly(r, r.hit_t, fc=ALERT, ec='white', lw=1.0, alpha=0.6, zorder=6))
        txt, c = cmp_title(r, r.end_t())
        a.set_title(txt.replace(f' — {r.state_at(r.end_t())}', ''), fontsize=10, color=c, loc='left')
    tops[-1].set_xlabel('길 방향 X (m)', fontsize=8, color=MUTED)
    draw_clear_series(bottom, runs, max(r.end_t() - r.t_go for r in runs), full=True)
    fig.suptitle('같은 시나리오, 다른 속도·단계 넘기는 방식(흰 사각형 = 2초마다의 차, 빨강 = 부딪친 순간)',
                 fontsize=10.5, color=INK, x=0.07, ha='left')
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f'그림: {path}')


# ================================================================
def summary(run):
    print(f'[{run.label}] 기록 {len(run.t)}줄, {run.t[0]:.2f}~{run.end_t():.2f} s, 처음 움직임 {run.t_go:.2f} s'
          + (f', 단계 넘기는 방식 {run.mode}' if run.mode else ''))
    for t, s in run.transitions():
        print(f'  {t:6.2f} s  → {s}')
    det = [t for t, m in run.events if m.startswith('Obstacle Detected')]
    rd = f'{run.redetect_t:.2f} s' if run.redetect_t is not None else '없음'
    print(f'  앞 구역 다시 센 감지 순간 {rd}' + (f' / obs_evade 로그 {det[0]:.2f} s' if det else ''))
    cm = run.clear.min()
    print('  장애물과 가장 가까이 ' + (f'{cm:.2f} m' if cm > 0 else f'부딪침({run.hit_t:.2f} s, 그 뒤 기록은 그리지 않음)'))


TRACK = GRID = None


def main():
    global TRACK, GRID
    ap = argparse.ArgumentParser(description='evade_sim 기록을 위에서 본 영상·그림으로 보여 줌')
    ap.add_argument('csv', nargs='+', help='evade_sim.py --csv로 남긴 기록(여럿이면 비교)')
    ap.add_argument('--scenario', default='one', help='evade_sim 시나리오 이름(기록할 때와 같게)')
    ap.add_argument('--log', nargs='*', default=[], help='obs_evade 출력을 남긴 파일(csv와 같은 차례)')
    ap.add_argument('--label', nargs='*', default=[], help='그림에 쓸 이름(csv와 같은 차례)')
    ap.add_argument('--params', help='front_1019.yaml(구역 설정)')
    ap.add_argument('--sim-dir', help='evade_sim.py가 있는 폴더(scripts/evade_tuning)')
    ap.add_argument('--png')
    ap.add_argument('--mp4')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--speedup', type=float, default=1.0, help='영상 빠르기(1 = 실제 시간)')
    a = ap.parse_args()
    set_font()
    es = load_sim(a.sim_dir)
    if a.scenario not in es.SCENARIOS:
        sys.exit(f'시나리오 {a.scenario} 없음: {", ".join(sorted(es.SCENARIOS))}')
    TRACK, GRID = es.ls.Track([('S', 40.0)]), es.ls.ground_grid()      # evade_sim과 같은 곧은 길
    p = read_params(a.params)
    print(f'구역: 앞 {p["near"]}~{p["far"]} m, 좌우 ±{p["half"]} m, {p["min_points"]}점·{p["min_scans"]}번 연속 / '
          f'옆(1차로) 앞 {p["side_ahead"]}~뒤 {p["side_behind"]} m, 오른쪽 {p["side_lat_min"]}~{p["side_lat_max"]} m')
    runs = []
    for i, path in enumerate(a.csv):
        log = a.log[i] if i < len(a.log) else None
        label = a.label[i] if i < len(a.label) else None
        runs.append(Run(path, es, a.scenario, p, log=log, label=label))
        summary(runs[-1])
    if len(runs) == 1:
        if a.png:
            save_single_png(runs[0], a.png)
        if a.mp4:
            save_single_mp4(runs[0], a.mp4, a.fps, a.speedup)
    else:
        if a.png:
            save_cmp_png(runs, a.png)
        if a.mp4:
            save_cmp_mp4(runs, a.mp4, a.fps, a.speedup)


if __name__ == '__main__':
    main()
