"""라이다가 본 장애물이 '지금 달리는 차로' 안에 있는지 차선 카메라 화면으로 확인한다(2026-12-22 team3).

화면의 흰 선을 바닥 좌표(앞 m, 오른쪽 m)로 바꿔, 장애물과 같은 거리에서 선이 장애물의 어느 쪽에 있는지 본다.
  - 2차선 주행: 점선이 장애물 오른쪽에 있으면 1차선 장애물, 실선이 장애물 왼쪽에 있으면 트랙 밖 → 회피 안 함
  - 1차선 주행: 점선이 장애물 왼쪽에 있으면 2차선 장애물, 실선이 장애물 오른쪽에 있으면 트랙 밖 → 회피 안 함
선이 안 보이거나 애매하면 None(모름). obs_evade는 모르면 예전처럼 회피한다.
값은 차선 카메라가 기준 각도(scripts/lane_tuning/cam_align.py가 OK)일 때 맞다.
"""
import math

import cv2
import numpy as np

F_PX, CY, PITCH, CAM_H = 494.0, 240.0, math.radians(37.36), 0.644   # lane_sim.py의 카메라 모형
VP_X, VP_Y, Y_EVAL = 430.0, -137.0, 300.0       # 기준 각도에서 차로 중앙·소실점(guide_x_v3, guide_vp_v3)
PX_PER_M = 459.0 / 0.85                         # y=300에서 차로 폭 459px = 0.85 m
LIDAR_AHEAD = 0.50                              # 라이다가 카메라보다 앞에 있는 거리(m)
ROI_TOP, ROI_BOT = 40, 303


def to_ground(u, v):
    """화소(640x480) → 라이다 기준 바닥 좌표 (앞, 오른쪽) m"""
    u, v = np.asarray(u, float), np.asarray(v, float)
    ahead = CAM_H / np.tan(PITCH + np.arctan((v - CY) / F_PX)) - LIDAR_AHEAD
    right = (u - VP_X) / (PX_PER_M * (v - VP_Y) / (Y_EVAL - VP_Y))
    return ahead, right


def to_pixel(ahead, right):
    v = CY + F_PX * math.tan(math.atan(CAM_H / (ahead + LIDAR_AHEAD)) - PITCH)
    return VP_X + right * PX_PER_M * (v - VP_Y) / (Y_EVAL - VP_Y), v


def find_lines(image, s_max=30, open_k=7, l_rel=0.6, l_floor=60):
    """바닥 위 흰 선 토막: [dict(kind 'dash'/'solid', a0, a1, fit)], fit = 오른쪽(m)을 앞(m)의 식으로"""
    if image.shape[1] != 640 or image.shape[0] != 480:
        image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_LINEAR)
    hls = cv2.cvtColor(image, cv2.COLOR_BGR2HLS)
    lum = hls[ROI_TOP:ROI_BOT, :, 1]
    med, top = np.median(lum), np.percentile(lum, 99)
    mask = cv2.inRange(hls, np.array([0, int(max(l_floor, med + l_rel * (top - med))), 0]), np.array([255, 255, s_max]))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_k, open_k)))
    mask[:ROI_TOP] = 0
    mask[ROI_BOT:] = 0
    n, lab, st, _ = cv2.connectedComponentsWithStats(mask)
    out = []
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] < 120:
            continue
        vs, us = np.nonzero(lab == i)
        a, r = to_ground(us, vs)
        span = float(np.ptp(a))
        if span < 0.12:
            continue
        deg = 2 if span > 0.5 else 1
        fit = np.polyfit(a, r, deg)
        # 선 폭 5 cm(균일 분포면 표준편차 1.4 cm). 차체·정지선 같은 덩어리는 훨씬 퍼짐
        if float(np.std(r - np.polyval(fit, a))) > 0.035:
            continue
        mid = np.polyval(np.polyder(fit), (a.min() + a.max()) / 2.0)
        if abs(mid) > 1.7:                       # 가로에 가까운 선
            continue
        length = span * math.hypot(1.0, float(mid))
        cut = vs.min() <= ROI_TOP + 2 or vs.max() >= ROI_BOT - 3 or us.min() <= 2 or us.max() >= 637
        if length > 0.75:
            kind = 'solid'
        elif length > 0.3 and not cut:
            kind = 'dash'
        else:
            continue                             # 짧거나 화면 끝에서 잘려 점선인지 실선인지 모름
        out.append(dict(kind=kind, a0=float(a.min()), a1=float(a.max()), fit=fit))
    return out


def side_of(line, ahead, reach):
    """장애물 거리(ahead)에서 선의 오른쪽 좌표(m). 선이 reach(m)보다 멀리 떨어져 있으면 None"""
    near = min(max(ahead, line['a0']), line['a1'])
    if abs(ahead - near) > reach:
        return None
    slope = float(np.polyval(np.polyder(line['fit']), near))
    return float(np.polyval(line['fit'], near)) + slope * (ahead - near)


def dash_heading(image):
    """가장 가까운 점선 토막이 앞으로 1 m 갈 때 오른쪽으로 가는 거리(m, 왼쪽이면 −). 점선이 안 보이면 None"""
    dashes = [line for line in find_lines(image) if line['kind'] == 'dash']
    if not dashes:
        return None
    line = min(dashes, key=lambda d: d['a0'])
    return float(np.polyval(np.polyder(line['fit']), (line['a0'] + line['a1']) / 2.0))


def in_lane(image, ahead, right, lane=2, margin=0.05, reach=0.7):
    """장애물 점들(ahead, right: m)이 lane(1 또는 2)차로 안에 있으면 True, 확실히 밖이면 False, 모르면 None.
    돌려주는 값: (판단, 이유)"""
    d, left_edge, right_edge = float(np.median(ahead)), float(np.min(right)), float(np.max(right))
    mid = float(np.median(right))
    known = False
    for line in find_lines(image):
        x = side_of(line, d, reach)
        if x is None:
            continue
        # 장애물 거리에서 시작하고 장애물과 겹치는 토막은 장애물 자체(흰 차체)일 수 있으므로 안 씀
        if line['a0'] > d - 0.1 and left_edge - 0.15 < x < right_edge + 0.15:
            continue
        known = True
        # 실선은 내 차로 쪽 것만: 2차선이면 차 오른쪽에서, 1차선이면 차 왼쪽에서 시작하는 선(반대편 실선으로 착각 방지)
        start = float(np.polyval(line['fit'], line['a0']))
        dash_right = line['kind'] == 'dash' and x > mid + margin
        dash_left = line['kind'] == 'dash' and x < mid - margin
        solid_left = line['kind'] == 'solid' and x < mid - margin and start > 0.0
        solid_right = line['kind'] == 'solid' and x > mid + margin and start < 0.0
        if lane == 2 and dash_right:
            return False, f'점선이 장애물 오른쪽({x:+.2f} > {mid:+.2f} m): 1차선 장애물'
        if lane == 2 and solid_left:
            return False, f'실선이 장애물 왼쪽({x:+.2f} < {mid:+.2f} m): 트랙 밖'
        if lane == 1 and dash_left:
            return False, f'점선이 장애물 왼쪽({x:+.2f} < {mid:+.2f} m): 2차선 장애물'
        if lane == 1 and solid_right:
            return False, f'실선이 장애물 오른쪽({x:+.2f} > {mid:+.2f} m): 트랙 밖'
    return (True, f'차로 안({left_edge:+.2f}~{right_edge:+.2f} m)') if known else (None, '차선이 안 보임')
