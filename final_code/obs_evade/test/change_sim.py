"""차선 변경 모의 주행(직선 도로). lane_pose.PoseChange를 그린 카메라 화면으로 돌려 본다. 단위 m, 초, 왼쪽 +"""
import math

import cv2
import numpy as np
from obs_evade.lane_gate import CAM_H, CY, F_PX, LIDAR_AHEAD, PITCH, PX_PER_M, VP_X, VP_Y, Y_EVAL
from obs_evade.lane_pose import WIDE0, WIDE1, LanePose, PoseChange, keep_steer

CAM_X, BASE, FRONT, REAR, HALF = 0.45, 0.54, 1.0, 0.25, 0.28    # 뒷바퀴 축 기준 카메라, 축거, 앞뒤 끝, 차 폭 절반
SPEED, MAX_DEG, RATE = 0.41, 21.0, 40.0     # 17:11 녹화에 맞춘 회피 속도·최대 조향각·조향 속도


def render(x, y, th):
    """차로 가운데 점선이 y=0(왼쪽 +)인 도로를 차(x, y, th rad)에서 본 640x480 화면"""
    img = np.full((480, 640, 3), 40, np.uint8)
    cx, cy = x + CAM_X * math.cos(th), y + CAM_X * math.sin(th)

    def draw(yl, x0, x1):
        xs = np.arange(x0, x1 + 1e-6, 0.05)
        sides = []
        for s in (-0.025, 0.025):
            dx, dy = xs - cx, yl + s - cy
            d, r = dx * math.cos(th) + dy * math.sin(th), dx * math.sin(th) - dy * math.cos(th)
            ok = d > 0.3
            d, r = d[ok], r[ok] * (WIDE0 + WIDE1 * d[ok])
            v = CY + F_PX * np.tan(np.arctan(CAM_H / d) - PITCH)
            sides.append(np.column_stack([VP_X + r * PX_PER_M * (v - VP_Y) / (Y_EVAL - VP_Y), v]))
        if len(sides[0]) > 1:
            cv2.fillPoly(img, [np.vstack([sides[0], sides[1][::-1]]).astype(np.int32)], (230, 230, 230))
    draw(0.85, cx - 1, cx + 4)
    draw(-0.85, cx - 1, cx + 4)
    for k in range(int(cx) - 1, int(cx) + 5):
        draw(0.0, k, k + 0.5)
    return img


def gap(x, y, th, ox, oy=-0.425, ol=1.1):
    """차 둘레와 장애물(뒤 끝 ox, 가운데 oy, 길이 ol, 폭 차와 같음) 사이 최단 거리(m), 겹치면 0"""
    c, s = math.cos(th), math.sin(th)
    pts = [(a, b) for a in np.linspace(-REAR, FRONT, 26) for b in (-HALF, HALF)] + [(a, b) for a in (-REAR, FRONT) for b in np.linspace(-HALF, HALF, 9)]
    best = 9.0
    for a, b in pts:
        px, py = x + a * c - b * s, y + a * s + b * c
        best = min(best, math.hypot(max(ox - px, 0, px - ox - ol), max(abs(py - oy) - HALF, 0)))
    return best


def run(side, y0, deg0, times=None, ox=None, turn=27.0, cross=0.425, end=8.0, blind=False, speed=SPEED, dt=0.05, x0=0.0, back_r=1.3, rate=RATE):
    """변경 한 번. times를 주면 예전 시간 방식. (끝 상태 dict) 돌려줌. y0 = 카메라 옆에서 잰 위치"""
    th, delta, t = math.radians(deg0), 0.0, 0.0
    x, y = x0, y0 - CAM_X * math.sin(th)
    pose, ch, near, img_t = LanePose(-0.425 * side), None, 9.0, -1.0
    ch = PoseChange(side, turn, cross, end, [2.0, 2.0, 1.8], [3.5, 3.5, 3.5], back_r=back_r)
    log = []
    while t < 12:
        if times is None:
            if not blind and t - img_t >= 0.099:
                pose.update(render(x, y, th), t)
                img_t = t
            u = ch.step(t, pose)
        else:
            e = np.cumsum(times)
            u = None if t >= e[-1] else side * (1.0, 0.0, -1.0)[int(np.searchsorted(e, t, side='right'))]
        if u is None:
            break
        delta += np.clip(u * MAX_DEG - delta, -rate * dt, rate * dt)
        x, y, th = x + speed * math.cos(th) * dt, y + speed * math.sin(th) * dt, th + speed / BASE * math.tan(math.radians(delta)) * dt
        t += dt
        if ox is not None:
            near = min(near, gap(x, y, th, ox))
        log.append((t, math.degrees(th), y + CAM_X * math.sin(th)))
    return dict(t=t, deg=math.degrees(th), y=y + CAM_X * math.sin(th), x=x, near=near, max_y=max(v[2] for v in log),
                min_y=min(v[2] for v in log), log=log, why=ch.why)


def keep(y0, deg0, secs=6.0, speed=0.36, dt=0.05):
    """1차선 가운데 따라가기. (시각, 각도, 카메라 옆 위치) 목록. 가운데는 y = 0.425"""
    th, delta, x, log = math.radians(deg0), 0.0, 0.0, []
    y = y0 - CAM_X * math.sin(th)
    pose, u = LanePose(0.425), 0.0
    for i in range(int(secs / dt)):
        if i % 2 == 0:
            pose.update(render(x, y, th), i * dt)
            u = keep_steer(pose, 0.425) if pose.heading is not None else 0.0
        delta += np.clip(u * MAX_DEG - delta, -RATE * dt, RATE * dt)
        x, y, th = x + speed * math.cos(th) * dt, y + speed * math.sin(th) * dt, th + speed / BASE * math.tan(math.radians(delta)) * dt
        log.append((i * dt, math.degrees(th), y + CAM_X * math.sin(th)))
    return log
