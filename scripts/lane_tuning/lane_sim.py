#!/usr/bin/env python3
"""lane_sim: 차 없이 차선 추종을 시험하는 시뮬레이터(교재 12장).

카메라 모형으로 트랙 영상(640x480)을 그려 lane_trace의 lane_detect(방식 3)에 그대로 넣고, 노드와 같은 순서로
적분 보정·놓침 처리·angular.z 변환을 한 뒤, decision_auto(10 Hz)·cmd_mux(20 Hz)·serial_sender(데드존)·펌웨어 조향
(4° 넘으면 움직이고 3° 안이면 멈춤, 40 °/s)·자전거 모형 순서로 차를 움직인다.

사용(워크스페이스를 source한 터미널, ROS 노드는 안 켜도 됨):
    python3 lane_sim.py run --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml --offset 0.10
    python3 lane_sim.py run --track curve --radius 2.0 --v 0.21
    python3 lane_sim.py run --set b_rad_v3=0.002 --set a_rad_v3=0.001 --csv out.csv --frame f.png
    python3 lane_sim.py sweep --params front_1019.yaml --name b_rad_v3 --values 0.002 0.004 0.006

가정(실제 차에서 다시 잴 값): 카메라 모형은 10/19 기준 자세의 선 식(왼쪽 x=-0.54y+222, 오른쪽 x=0.51y+366)이 그대로
나오도록 맞춘 값(초점 거리 494 px, 높이 0.644 m, 아래로 37.4°, 오른쪽으로 3.1 cm·2.2°, 뒷바퀴 축 앞 0.45 m).
점선은 0.5 m 칠하고 0.5 m 비움. 실제 최대 조향각 25°, 조향 속도 40 °/s(19장 park_sim과 같음).
--bias로 '직진 명령인데 바퀴가 조금 틀어진' 차를 흉내 낼 수 있다.
"""
import argparse
import math
import os

import cv2
import numpy as np
import yaml

import lane_trace.lane_trace as lt

# ---------------------------------------------------------------- 카메라 모형
CAM = dict(f=494.0, cx=320.0, cy=240.0, pitch=math.radians(37.36), h=0.644, y=-0.031,
           yaw=math.radians(-2.21), x=0.45)
W_IMG, H_IMG = 640, 480
LANE_HALF = 0.425           # 차로 폭 850 mm의 절반(선 가운데)
LINE_HALF = 0.025           # 선 폭 50 mm의 절반
DASH_ON, DASH_PERIOD = 0.5, 1.0
WHEELBASE = 0.54


def ground_grid(cam=CAM):
    """화소마다 바닥에 닿는 점(차 좌표: x 앞, y 왼쪽, 뒷바퀴 축 가운데 원점)"""
    u, v = np.meshgrid(np.arange(W_IMG, dtype=np.float64), np.arange(H_IMG, dtype=np.float64))
    th, psi = cam['pitch'], cam['yaw']
    fw = np.array([math.cos(psi), math.sin(psi), 0.0])
    rt = np.array([math.sin(psi), -math.cos(psi), 0.0])
    dn = np.array([0.0, 0.0, -1.0])
    F = math.cos(th) * fw + math.sin(th) * dn
    D = -math.sin(th) * fw + math.cos(th) * dn
    xc, yc = (u - cam['cx']) / cam['f'], (v - cam['cy']) / cam['f']
    ray = F[None, None, :] + xc[..., None] * rt[None, None, :] + yc[..., None] * D[None, None, :]
    t = cam['h'] / np.maximum(1e-6, -ray[..., 2])
    gx = cam['x'] + t * ray[..., 0]
    gy = cam['y'] + t * ray[..., 1]
    return gx, gy


# ---------------------------------------------------------------- 트랙
class Track:
    """2차선 가운데 선을 따라 직선(S)·호(A, 반지름 + 왼쪽 / − 오른쪽)를 잇는다. d는 가운데에서 왼쪽 +"""

    def __init__(self, segs):
        self.segs = []
        x, y, h, s = 0.0, 0.0, 0.0, 0.0
        for seg in segs:
            self.segs.append((seg, x, y, h, s))
            if seg[0] == 'S':
                L = seg[1]
                x, y, s = x + L * math.cos(h), y + L * math.sin(h), s + L
            else:
                R, ang = seg[1], math.radians(seg[2])
                cxr, cyr = x - R * math.sin(h), y + R * math.cos(h)
                h2 = h + ang * (1 if R > 0 else -1)
                x, y = cxr + R * math.sin(h2), cyr - R * math.cos(h2)
                h, s = h2, s + abs(R) * ang
        self.length = s

    def sd(self, X, Y):
        best_d = np.full(X.shape, np.inf)
        best_s = np.zeros(X.shape)
        n = len(self.segs)
        for i, (seg, x0, y0, h0, s0) in enumerate(self.segs):
            if seg[0] == 'S':
                dx, dy = X - x0, Y - y0
                a = dx * math.cos(h0) + dy * math.sin(h0)
                d = -dx * math.sin(h0) + dy * math.cos(h0)
                lo = -1e9 if i == 0 else 0.0
                hi = 1e9 if i == n - 1 else seg[1]
                ok = (a >= lo) & (a <= hi)
                s = s0 + a
            else:
                R, ang = seg[1], math.radians(seg[2])
                cxr, cyr = x0 - R * math.sin(h0), y0 + R * math.cos(h0)
                qx, qy = X - cxr, Y - cyr
                r = np.hypot(qx, qy)
                if R > 0:
                    phi = np.arctan2(qx * math.cos(h0) + qy * math.sin(h0), -(-qx * math.sin(h0) + qy * math.cos(h0)))
                    d = R - r
                else:
                    phi = np.arctan2(qx * math.cos(h0) + qy * math.sin(h0), (-qx * math.sin(h0) + qy * math.cos(h0)))
                    d = r - abs(R)
                ok = (phi >= 0) & (phi <= ang)
                s = s0 + abs(R) * phi
            take = ok & (np.abs(d) < np.abs(best_d))
            best_d = np.where(take, d, best_d)
            best_s = np.where(take, s, best_s)
        return best_s, best_d

    def pose_at(self, s):
        """가운데 선 위 s 위치의 (x, y, 방향)"""
        for seg, x0, y0, h0, s0 in reversed(self.segs):
            if s >= s0:
                ds = s - s0
                if seg[0] == 'S':
                    return x0 + ds * math.cos(h0), y0 + ds * math.sin(h0), h0
                R = seg[1]
                sign = 1 if R > 0 else -1
                cxr, cyr = x0 - R * math.sin(h0), y0 + R * math.cos(h0)
                h = h0 + sign * ds / abs(R)
                return cxr + R * math.sin(h), cyr - R * math.cos(h), h
        seg, x0, y0, h0, s0 = self.segs[0]
        return x0 + s * math.cos(h0), y0 + s * math.sin(h0), h0


TRACKS = {
    'straight': lambda R: [('S', 12.0)],
    'curve': lambda R: [('S', 2.5), ('A', R, 90.0), ('S', 4.0)],
    'rcurve': lambda R: [('S', 2.5), ('A', -R, 90.0), ('S', 4.0)],
}


def render(track, pose, grid, rng, noise=3.0):
    """차 자세(x, y, 방향)에서 본 카메라 영상(BGR)"""
    gx, gy = grid
    x, y, h = pose
    X = x + gx * math.cos(h) - gy * math.sin(h)
    Y = y + gx * math.sin(h) + gy * math.cos(h)
    s, d = track.sd(X, Y)
    img = np.empty((H_IMG, W_IMG, 3), np.float32)
    img[:] = (108, 110, 112)                                         # 검은 천 바닥(L 약 110)
    grass = (d < -(LANE_HALF + 0.05)) | (d > 3 * LANE_HALF + 0.05)
    img[grass] = (129, 183, 170)                                     # 녹색 잔디(L 156, S 70)
    white = (np.abs(d + LANE_HALF) < LINE_HALF) | (np.abs(d - 3 * LANE_HALF) < LINE_HALF)
    dash = (np.abs(d - LANE_HALF) < LINE_HALF) & (np.mod(s, DASH_PERIOD) < DASH_ON)
    img[white | dash] = (188, 190, 187)
    img += rng.normal(0.0, noise, img.shape).astype(np.float32)
    img[330:] = (205, 205, 210)                                      # 보닛(검출 영역 밖)
    return np.clip(img, 0, 255).astype(np.uint8)


# ---------------------------------------------------------------- 파라미터
def load_params(path, sets):
    p = {'linear_speed': 1.0, 'lost_hold_s': 0.5, 'l_min': 100, 's_max': 255, 'steer_filter_n': 1,
         'ki_v3': 0.0, 'int_max_v3': 0.12, 'int_gate_v3': 9.0}
    p.update({k: v for k, v in __import__('lane_steps').DEFAULTS.items() if k not in p})
    if path:
        with open(os.path.expanduser(path), encoding='utf-8') as f:
            p.update(yaml.safe_load(f).get('lane_masking_node', {}).get('ros__parameters', {}))
    for kv in sets:
        k, v = kv.split('=', 1)
        p[k] = type(p[k])(v) if k in p and not isinstance(p[k], str) else v
    return p


def opt(v):
    return None if v < 0 else v


def detect(img, p):
    return lt.lane_detect(
        img, float(p['guide_x_v3']), float(p['guide_vp_v3']), a_rad=float(p['a_rad_v3']), b_rad=float(p['b_rad_v3']),
        l_min=int(p['l_min']), s_max=int(p['s_max']), open_k=int(p['open_k_v3']), detector=3,
        roi_top=int(p['roi_top_v3']), roi_bot=int(p['roi_bot_v3']), y_eval=int(p['y_eval_v3']),
        lane_width=float(p['lane_width_v3']), vp_y=float(p['vp_y_v3']), l_rel=float(p['l_rel_v3']),
        l_floor=int(p['l_floor_v3']), steer_max=float(p['steer_max_v3']), sides=str(p['sides_v3']),
        k_min=float(p['k_min_v3']), max_thick=float(p['max_thick_v3']), fit_top=opt(int(p['fit_top_v3'])),
        y_look=opt(int(p['y_look_v3'])), track_frames=int(p['track_frames_v3']),
        y_look_curve=opt(int(p['y_look_curve_v3'])), single_k_max=9.0,
        min_bottom=opt(int(p['min_bottom_v3'])), a_rad_curve=opt(float(p['a_rad_curve_v3'])))


# ---------------------------------------------------------------- 한 번 주행
def run(p, track, offset=0.0, yaw_deg=0.0, v=0.21, t_end=None, fps=30.0, dmax=25.0, steer_rate=40.0,
        stn_deadzone=50, seed=0, frame_at=None, bias_deg=0.0, delay=0.0):
    rng = np.random.default_rng(seed)
    grid = ground_grid()
    lt._v3_track.clear()
    x0, y0, h0 = track.pose_at(0.0)
    h = h0 + math.radians(yaw_deg)
    x, y = x0 - offset * math.sin(h0), y0 + offset * math.cos(h0)   # offset + = 왼쪽
    t, dt = 0.0, 0.005
    t_end = t_end or (track.length - 4.0) / v
    next_cam, next_dec, next_mux = 0.0, 0.0, 0.0
    v3_int, v3_int_t, last_steer, last_det = 0.0, None, 0.0, None
    lane_cmd = (0.0, 0.0)          # /cmd_lane (linear.x, angular.z)
    pending = []                   # delay초 뒤에 도착하는 /cmd_lane
    auto_cmd = (0.0, 0.0)          # /cmd_auto
    stn = 0
    a_nom, active = 0.0, False
    rows, saved = [], None
    while t < t_end:
        if t >= next_cam:          # 카메라 한 장 → lane_trace
            next_cam += 1.0 / fps
            img = render(track, (x, y, h), grid, rng)
            if frame_at is not None and saved is None and t >= frame_at:
                saved = img.copy()
            _, _, steer = detect(img, p)
            m = dict(lt.last_metrics)
            if float(p['ki_v3']) > 0 and steer is not None and v3_int_t is not None and abs(steer) < float(p['int_gate_v3']):
                v3_int = float(np.clip(v3_int + float(p['ki_v3']) * (m['x_value'] - float(p['guide_x_v3'])) * min(0.2, t - v3_int_t),
                                       -float(p['int_max_v3']), float(p['int_max_v3'])))
            v3_int_t = t
            if steer is not None:
                steer = float(np.clip(steer + v3_int, -float(p['steer_max_v3']), float(p['steer_max_v3'])))
                last_steer, last_det = steer, t
            cur = last_steer
            if steer is None and (last_det is None or t - last_det > float(p['lost_hold_s'])):
                cur = 0.0
            recently = last_det is not None and t - last_det <= float(p['lost_hold_s'])
            pending.append((t + delay, (float(p['linear_speed']) if (steer is not None or recently) else 0.0, -cur * 2500.0)))
            s_c, d_c = track.sd(np.array([x + 0.27 * math.cos(h)]), np.array([y + 0.27 * math.sin(h)]))
            rows.append((t, float(s_c[0]), float(d_c[0]), steer, m.get('x_value'), m.get('x_look'), m.get('sides', ''), a_nom, v3_int))
        while pending and pending[0][0] <= t:
            lane_cmd = pending.pop(0)[1]
        if t >= next_dec:          # decision_auto 10 Hz
            next_dec += 0.1
            auto_cmd = lane_cmd
        if t >= next_mux:          # cmd_mux 20 Hz → serial_sender
            next_mux += 0.05
            stn = int(np.clip(round(auto_cmd[1]), -1000, 1000))
            stn = 0 if abs(stn) < stn_deadzone else stn
            speed = v if auto_cmd[0] > 0 else 0.0
        target = max(-30.0, min(30.0, stn * 30.0 / 1000.0))        # 펌웨어: STN → 목표각(명목 °)
        err = target - a_nom
        if not active and abs(err) > 4.0:
            active = True
        elif active and abs(err) <= 3.0:
            active = False
        if active:
            a_nom += max(-steer_rate * dt, min(steer_rate * dt, err))
        delta = math.radians(a_nom * dmax / 30.0 + bias_deg)        # + = 왼쪽. bias: 직진 명령에서도 틀어진 각
        x += speed * math.cos(h) * dt
        y += speed * math.sin(h) * dt
        h += speed * math.tan(delta) / WHEELBASE * dt
        t += dt
    return rows, saved


LANE_CENTER_PX = 289.5     # 카메라 모형에서 차가 차로 가운데에 있을 때의 y=300 중앙 x(10/19 기준 자세와 같음)


def target_cm(p):
    """guide_x_v3가 가리키는 자리: 차로 가운데에서 왼쪽 + (cm). y=300에서 차로 폭 lane_width_v3 px = 85 cm"""
    return -(LANE_CENTER_PX - float(p['guide_x_v3'])) * 85.0 / float(p['lane_width_v3'])


def summarize(rows, p):
    """d는 차 가운데(앞뒤 바퀴 축 사이)가 차로 가운데에서 왼쪽으로 떨어진 거리. 오차는 목표 자리에서 잼"""
    d = np.array([q[2] for q in rows]) * 100.0
    e = d - target_cm(p)
    det = np.array([q[3] is not None for q in rows])
    a = np.array([q[7] for q in rows])
    last = np.array([q[0] >= rows[-1][0] - 2.0 for q in rows])
    return {'목표 오차 최대(cm)': float(np.max(np.abs(e))), '평균(cm)': float(np.mean(np.abs(e))),
            '마지막 2초(cm)': float(np.mean(e[last])), '검출(%)': float(100.0 * det.mean()),
            '바퀴 명목각 최대(°)': float(np.max(np.abs(a))),
            '선에 닿음': bool(np.any(np.abs(d) > 42.5 - 24.0))}     # 차 옆면(반폭 24 cm)이 선 가운데에 닿음


def settle_time(rows, p, band=3.0):
    """목표 오차가 band(cm) 안에 들어와 끝까지 머문 첫 시각"""
    out, tc = None, target_cm(p)
    for q in rows:
        if abs(q[2] * 100.0 - tc) <= band:
            out = q[0] if out is None else out
        else:
            out = None
    return out


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('run', 'sweep'):
        s = sub.add_parser(name)
        s.add_argument('--params', default='')
        s.add_argument('--set', action='append', default=[], help='파라미터 바꾸기 name=value')
        s.add_argument('--track', default='straight', choices=sorted(TRACKS))
        s.add_argument('--radius', type=float, default=2.0, help='커브 반지름(가운데 선, m)')
        s.add_argument('--offset', type=float, default=0.0, help='출발 때 차로 가운데에서 왼쪽으로 비킨 거리(m)')
        s.add_argument('--yaw', type=float, default=0.0, help='출발 때 차로 방향에서 왼쪽으로 돌린 각(°)')
        s.add_argument('--v', type=float, default=0.21, help='실제 속도(m/s)')
        s.add_argument('--time', type=float, default=0.0, help='주행 시간(s, 0이면 트랙 끝까지)')
        s.add_argument('--bias', type=float, default=0.0, help='직진(STN 0)일 때 실제 바퀴가 왼쪽으로 틀어진 각(°)')
        s.add_argument('--delay', type=float, default=0.0, help='영상을 찍고 /cmd_lane이 나가기까지 더 걸리는 시간(s)')
        s.add_argument('--fps', type=float, default=30.0, help='lane_trace가 처리하는 영상 수(장/초)')
    r = sub.choices['run']
    r.add_argument('--csv', default='')
    r.add_argument('--frame', default='', help='--frame-at 초의 카메라 영상을 저장')
    r.add_argument('--frame-at', type=float, default=0.0)
    w = sub.choices['sweep']
    w.add_argument('--name', required=True)
    w.add_argument('--values', nargs='+', required=True)
    a = ap.parse_args()
    track = Track(TRACKS[a.track](a.radius))

    if a.cmd == 'run':
        p = load_params(a.params, a.set)
        rows, img = run(p, track, a.offset, a.yaw, a.v, a.time or None, frame_at=a.frame_at if a.frame else None,
                        bias_deg=a.bias, delay=a.delay, fps=a.fps)
        sm = summarize(rows, p)
        st = settle_time(rows, p)
        print(f"트랙 {a.track}{'' if a.track == 'straight' else f' R {a.radius} m'}, 속도 {a.v} m/s, "
              f"출발 {a.offset * 100:+.0f} cm / {a.yaw:+.0f}°{f', 조향 치우침 {a.bias:+.1f}°' if a.bias else ''}"
              f"{f', 지연 {a.delay:.2f}초' if a.delay else ''}{f', {a.fps:.0f}장/초' if a.fps != 30 else ''}, {rows[-1][0]:.1f}초")
        print('  ' + ', '.join(f'{k} {v:.1f}' if isinstance(v, float) else f'{k} {v}' for k, v in sm.items()))
        print(f"  목표 자리(가운데에서 {target_cm(p):+.1f} cm) ±3 cm 안에 들어온 시각: {'없음' if st is None else f'{st:.1f}초'}")
        if a.csv:
            with open(a.csv, 'w', encoding='utf-8') as f:
                f.write('t,s,d_cm,steer_rad,x_c,x_look,sides,wheel_nom_deg,int\n')
                for q in rows:
                    f.write(','.join('' if v is None else (f'{v:.4f}' if isinstance(v, float) else str(v))
                                     for v in (q[0], q[1], q[2] * 100, q[3], q[4], q[5], q[6], q[7], q[8])) + '\n')
            print(f'  기록: {a.csv}')
        if a.frame and img is not None:
            cv2.imwrite(a.frame, img)
            print(f'  영상: {a.frame}')
    else:
        print(f"{a.name:>14} | 목표 오차 최대 | 평균 | 마지막 2초 | 바퀴 최대 | ±3cm 시각 | 선에 닿음")
        for val in a.values:
            p = load_params(a.params, a.set + [f'{a.name}={val}'])
            rows, _ = run(p, track, a.offset, a.yaw, a.v, a.time or None, bias_deg=a.bias, delay=a.delay, fps=a.fps)
            sm, st = summarize(rows, p), settle_time(rows, p)
            print(f"{val:>14} | {sm['목표 오차 최대(cm)']:12.1f} | {sm['평균(cm)']:4.1f} | {sm['마지막 2초(cm)']:+8.1f} | "
                  f"{sm['바퀴 명목각 최대(°)']:7.1f} | {'없음' if st is None else f'{st:5.1f}초':>8} | {'예' if sm['선에 닿음'] else '아니오'}")


if __name__ == '__main__':
    main()
