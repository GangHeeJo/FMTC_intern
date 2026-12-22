"""차선 변경 중 차가 차선에 대해 어떻게 서 있는지 재고(LanePose), 그 값으로 변경 단계를 넘긴다(PoseChange).
2026-12-22 team3: 시간표대로만 꺾으면 시작할 때 차 방향이 다를 때 덜 넘어감(17:02, 17:11: 커브 끝에서 시작해 점선에 걸침).

  heading  차가 차선보다 왼쪽을 보는 각도(도, 오른쪽이면 −)
  offset   가운데 점선이 차(카메라) 옆 오른쪽 몇 m에 있는지. 2차선 가운데 −0.425, 점선 위 0, 1차선 가운데 +0.425
"""
import math

import numpy as np

from obs_evade.lane_gate import LIDAR_AHEAD, find_lines

LANE_W = 0.85


# 실제 화면에서는 바깥 실선이 점선보다 앞으로 갈수록 벌어져 보임(카메라 모형의 각도 오차, 17:02·17:11 녹화에서 양쪽 ±7도).
# 카메라에서 앞으로 d m인 곳의 좌우 거리는 실제의 (WIDE0 + WIDE1 × d)배로 재짐
WIDE0, WIDE1 = 0.89, 0.145


def line_pose(line):
    """선 하나의 (heading 도, 차 옆에서의 오른쪽 좌표 m). 차에 가까운 쪽 기준"""
    a = min(line['a0'] + 0.25, (line['a0'] + line['a1']) / 2.0)
    d = a + LIDAR_AHEAD
    wide = WIDE0 + WIDE1 * d
    r = float(np.polyval(line['fit'], a)) / wide
    slope = (float(np.polyval(np.polyder(line['fit']), a)) - WIDE1 * r) / wide
    return math.degrees(math.atan(slope)), r - slope * d


class LanePose:
    """점선 또는 양쪽 바깥 실선(점선에서 ±0.85 m)으로 heading·offset을 이어서 잰다. 직전 값에서 갑자기 튀는 선은 안 씀"""

    def __init__(self, offset0, max_dh=14.0, max_dp=0.22):
        self.heading, self.offset, self.t = None, offset0, None
        self.max_dh, self.max_dp = max_dh, max_dp

    def update(self, image, t):
        """새 영상으로 갱신. 잡았으면 True"""
        wait = 0.0 if self.t is None else min(1.0, t - self.t)
        best = None
        for line in find_lines(image):
            h, x = line_pose(line)
            for p in ((x,) if line['kind'] == 'dash' else (x - LANE_W, x + LANE_W)):
                dp = abs(p - self.offset)
                if self.heading is None:
                    if abs(h) > 35.0 or dp > 0.4:
                        continue
                    cost = dp
                else:
                    dh = abs(h - self.heading)
                    if dh > self.max_dh + 20.0 * wait or dp > self.max_dp + 0.2 * wait:
                        continue
                    cost = dp + dh / 60.0
                if best is None or cost < best[0]:
                    best = (cost, h, p)
        if best is None:
            return False
        w = 1.0 if self.heading is None else 0.6
        self.heading = best[1] if self.heading is None else (1 - w) * self.heading + w * best[1]
        self.offset, self.t = (1 - w) * self.offset + w * best[2], t
        return True


class PoseChange:
    """차선 변경 3단계(꺾기 → 직진 → 되꺾기). side=+1이면 1차선으로(왼쪽), −1이면 2차선으로(오른쪽).
    선을 max_age 안에 봤으면 각도·위치로, 못 봤으면 정해진 시간(fallback_s)으로 넘기고, 어느 쪽이든 max_s를 넘지 않는다."""

    def __init__(self, side, turn_deg, cross_m, end_deg, fallback_s, max_s, max_age=0.5, back_r=0.0):
        """back_r > 0이면 cross_m은 되꺾기가 끝났을 때의 점선 위치. 되꺾는 동안 옆으로 더 가는 거리 back_r × (1 − cos 각도)를 미리 뺌"""
        self.back_r = back_r
        self.side, self.turn, self.cross, self.end = side, turn_deg, cross_m, end_deg
        self.fallback, self.max_s, self.max_age = fallback_s, max_s, max_age
        self.phase, self.t0, self.why = 0, None, ''

    def step(self, t, pose):
        """지금 조향(+1 왼쪽 최대, −1 오른쪽 최대). 끝났으면 None"""
        if self.t0 is None:
            self.t0 = t
        if self.phase > 2:
            return None
        el = t - self.t0
        seen = pose.heading is not None and pose.t is not None and t - pose.t <= self.max_age
        done = False
        if seen:
            h, p = self.side * pose.heading, self.side * pose.offset
            crossed = p + self.back_r * (1.0 - math.cos(math.radians(h))) >= self.cross if h > 0.0 else p >= self.cross
            done = (h >= self.turn or crossed, crossed, h <= self.end)[self.phase]
            self.why = f'각도 {pose.heading:+.0f}도, 점선 {pose.offset:+.2f} m'
        elif el >= self.fallback[self.phase]:
            done, self.why = True, '선이 안 보여 시간으로'
        if not done and el >= self.max_s[self.phase]:
            done, self.why = True, f'최대 시간({self.why})'
        if done:
            self.phase, self.t0 = self.phase + 1, t
            if self.phase > 2:
                return None
        return self.side * (1.0, 0.0, -1.0)[self.phase]


def lane_view(image):
    """steer_net의 가운데 보정이 믿을 만한지 보는 값(2026-12-22 17:25 주행으로 정함). 안 보이면 None
      bend    가까운 점선이 앞으로 1 m에 오른쪽으로 가는 거리(m)
      dash    점선이 차 옆 오른쪽 몇 m인지(평소 −0.4~+0.05, 넘으면 + : 커브에서는 실제보다 0.15쯤 크게 나옴)
      edge    왼쪽으로 휘는 오른쪽 실선이 차 옆 몇 m인지(가까울 때만)
      stripes 횡단보도 줄무늬(나란한 선 3개 이상)가 보이면 True"""
    lines = find_lines(image)
    pose = [(line,) + line_pose(line) for line in lines]
    dashes = [p for p in pose if p[0]['kind'] == 'dash']
    out = dict(bend=None, dash=None, edge=None, stripes=False)
    if dashes:
        line, _, x = min(dashes, key=lambda p: p[0]['a0'])
        out['bend'] = float(np.polyval(np.polyder(line['fit']), (line['a0'] + line['a1']) / 2.0))
        if line['a0'] < 0.6:
            out['dash'] = x
    edges = [x for line, h, x in pose if line['kind'] == 'solid' and line['a0'] < 0.6 and h < -10.0 and -0.5 < x < 0.45]
    if edges:
        out['edge'] = min(edges)
    near = sorted((x, h) for line, h, x in pose if line['a1'] - line['a0'] > 0.2)
    run = 1
    for (x0, h0), (x1, h1) in zip(near, near[1:]):
        run = run + 1 if 0.1 < x1 - x0 < 0.5 and abs(h1 - h0) < 12.0 else 1
        if run >= 3:
            out['stripes'] = True
    return out


def lane_mask(image, ahead, right, lane=2, half=0.30, reach=0.7):
    """라이다 점(앞, 오른쪽 m)마다 lane(1 또는 2)차로 가운데 ±half m 안인지. 차선 모양을 따라가므로 커브에서도 맞음.
    차로를 못 정하면 None. 2차로 = 점선과 오른쪽 실선 사이, 1차로 = 왼쪽 실선과 점선 사이"""
    ahead, right = np.asarray(ahead, float), np.asarray(right, float)
    centers = []
    lines = find_lines(image)
    side = 1.0 if lane == 2 else -1.0          # 차로 가운데가 점선의 어느 쪽인지(+ 오른쪽)
    dashes = sorted((ln for ln in lines if ln['kind'] == 'dash'), key=lambda ln: ln['a0'])
    solids = [ln for ln in lines if ln['kind'] == 'solid' and side * float(np.polyval(ln['fit'], ln['a0'])) > 0.0]
    solids.sort(key=lambda ln: abs(line_pose(ln)[1]))
    for group, sign in ((dashes, side), (solids[:1], -side)):
        c, near = np.full(ahead.shape, np.nan), np.full(ahead.shape, np.inf)
        slope_all = np.zeros(ahead.shape)
        for ln in group:
            a = np.clip(ahead, ln['a0'], ln['a1'])
            gap = np.abs(ahead - a)
            d = a + LIDAR_AHEAD
            wide = WIDE0 + WIDE1 * d
            r = np.polyval(ln['fit'], a) / wide
            s = (np.polyval(np.polyder(ln['fit']), a) - WIDE1 * r) / wide
            use = (gap < near) & (gap <= reach)
            c[use], near[use] = (r + s * (ahead - a) + sign * LANE_W / 2.0 * np.hypot(1.0, s))[use], gap[use]
            slope_all[use] = s[use]
        if np.isfinite(c).any():
            centers.append((c, slope_all))
    if not centers:
        return None
    if len(centers) == 2:
        (c0, s0), (c1, s1) = centers
        both = np.isfinite(c0) & np.isfinite(c1)
        # 점선과 실선이 서로 다른 차로를 가리키면 실선 쪽을 믿지 않음(점선이 차로를 나누는 선이므로)
        c1 = np.where(both & (np.abs(c0 - c1) > 0.35), np.nan, c1)
        c = np.where(np.isfinite(c0) & np.isfinite(c1), (c0 + c1) / 2.0, np.where(np.isfinite(c0), c0, c1))
        s = np.where(np.isfinite(c0), s0, s1)
    else:
        c, s = centers[0]
    if not np.isfinite(c).any():
        return None
    return np.isfinite(c) & (np.abs(right - np.nan_to_num(c)) < half * np.hypot(1.0, s))


CAM_AXLE, BASE, FULL_DEG = 0.45, 0.54, 21.0     # 뒷바퀴 축에서 카메라까지, 축거(m), 최대 조향각(도)


def keep_steer(pose, center, look=0.9, limit=0.8):
    """차로 가운데를 따라가는 조향(+1 = 왼쪽 최대). center = 가운데로 달릴 때의 점선 위치(1차로 +0.425).
    카메라 앞 look m의 차로 가운데를 향해 원을 그림. 선을 실제로 보는 거리라 커브에서도 맞음"""
    right = pose.offset - center + math.tan(math.radians(pose.heading)) * look
    x = CAM_AXLE + look
    deg = math.degrees(math.atan(-2.0 * BASE * right / (x * x + right * right)))
    return float(np.clip(deg / FULL_DEG, -limit, limit))
