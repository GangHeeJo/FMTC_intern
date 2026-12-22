#!/usr/bin/env python3
"""mission_sim: 장애물 회피·횡단보도 미션 한 판을 차 없이 시험한다(교재 23장).

17장 evade_sim(장애물 회피)과 16장 crosswalk_sim(정지선·신호)을 한 길에 이었다. 실제 lane_trace, obs_evade,
decision_auto, cmd_mux를 켜 둔 채 이 도구를 돌리면 곧은 2차선 길에서
  · 차선 카메라 영상(/cam_lane/image_raw, 320x240): 차선, 정지선, 횡단보도 줄무늬
  · 라이다 스캔(/scan, 따로 켜는 --lidar 프로세스): 직사각형 장애물 3대
  · 신호(/light_stop, /light_green, 10 Hz): 처음부터 빨간불, 차가 멈추고 --green-after초 뒤 초록불(규정집 4.6)
를 만들고, 2초 뒤 출발 키(/joy A)를 누른 다음 /cmd_out을 받아 차를 움직인다. 끝나면 규정집 5.2로 점수를 어림한다.

    python3 mission_sim.py --lidar &
    python3 mission_sim.py --vmax 0.47 --csv run.csv

길(X = 출발 자리부터 앞, Y = 2차선 가운데에서 왼쪽 +, 1차선 가운데 0.85):
  장애물 1차선 X 3.5 / 2차선 9.0 / 1차선 16.0(--obs로 바꿈), 회피 종료선 X 20.0,
  정지선 X 21.5(폭 5 cm), 줄무늬 0.20 m 뒤부터 1.0 m(규정집 도면 1000 × 100 mm, 7개), 횡단보도 뒤쪽 선 = 줄무늬 끝.
가정: 위치(예), 차 속도 = vmax × linear.x, 속도 명령 → 바퀴 0.1 s(조향은 바로, --steer-lag), 감속 2.5 m/s²·가속 1.0 m/s²(16장),
조향·라이다·장애물 크기는 17장과 같음. 침범은 네 바퀴 바깥 끝(반폭 0.24 m)으로, 충돌은 차체로 판정. 장애물은 영상에 그리지 않음.
"""
import argparse
import csv
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lane_tuning'))
sys.path.insert(0, os.path.join(HERE, '..', 'evade_tuning'))
import lane_sim as ls                         # noqa: E402
import evade_sim as es                        # noqa: E402

LANE1_Y = es.LANE1_Y
STOP_W, GAP = 0.05, 0.20
STRIPE_L, STRIPE_W, STRIPE_GAP, N_STRIPE = 1.0, 0.1, 0.15, 7
ROAD_MIN, ROAD_MAX = -ls.LANE_HALF - ls.LINE_HALF, 3 * ls.LANE_HALF + ls.LINE_HALF
WHEELBASE, FRONT = ls.WHEELBASE, es.FRONT
# 규정집 5.2 벌점(점)
PEN = {'h3': 20, 'h5': 5, 'h6': 30, 'i3': 50, 'i4_red': 50, 'i4_late': 50, 'i5': 5, 'i6': 30, 'i7': 20}

GX, GY = ls.ground_grid()
_vv, _uu = np.mgrid[0:ls.H_IMG, 0:ls.W_IMG]
BONNET = ((_uu - 325) / 240.0) ** 2 + ((_vv - 520) / 188.0) ** 2 <= 1.0      # 16장과 같은 보닛


def render(x, y, h, stop_x, rng):
    """차 자세(뒷바퀴 축 가운데 x, y, 방향 h)에서 본 영상(640x480 BGR): 차선 + 정지선 + 줄무늬"""
    X = x + GX * math.cos(h) - GY * math.sin(h)
    Y = y + GX * math.sin(h) + GY * math.cos(h)
    img = np.empty((ls.H_IMG, ls.W_IMG, 3), np.float32)
    img[:] = (108, 110, 112)
    img[(Y < -(ls.LANE_HALF + 0.05)) | (Y > 3 * ls.LANE_HALF + 0.05)] = (129, 183, 170)
    white = (np.abs(Y + ls.LANE_HALF) < ls.LINE_HALF) | (np.abs(Y - 3 * ls.LANE_HALF) < ls.LINE_HALF)
    stripes0 = stop_x + STOP_W + GAP
    dash_ok = (X < stop_x) | (X > stripes0 + STRIPE_L)                      # 횡단보도 안에는 점선 없음
    white |= (np.abs(Y - ls.LANE_HALF) < ls.LINE_HALF) & (np.mod(X, ls.DASH_PERIOD) < ls.DASH_ON) & dash_ok
    road = (Y > ROAD_MIN) & (Y < ROAD_MAX)
    white |= road & (X >= stop_x) & (X < stop_x + STOP_W)
    span = N_STRIPE * STRIPE_W + (N_STRIPE - 1) * STRIPE_GAP
    lo0 = ls.LANE_HALF - span / 2                                             # 두 차로 가운데에 맞춤
    for i in range(N_STRIPE):
        lo = lo0 + (STRIPE_W + STRIPE_GAP) * i
        white |= (X >= stripes0) & (X < stripes0 + STRIPE_L) & (Y >= lo) & (Y < lo + STRIPE_W)
    img[white] = (188, 190, 187)
    img += rng.normal(0.0, 3.0, img.shape).astype(np.float32)
    img[BONNET] = (205, 205, 210)
    return np.clip(img, 0, 255).astype(np.uint8)


def wheels(x, y, h, half=es.HALF_W):
    """네 바퀴 바깥 끝(뒷바퀴 축·앞바퀴 축 × 좌우 반폭)"""
    c, s = math.cos(h), math.sin(h)
    return [(x + c * px - s * py, y + s * px + c * py) for px in (0.0, WHEELBASE) for py in (-half, half)]


def count_2s(samples):
    """[(t, 밟음)] → 횟수(밟기 시작 1회, 계속되면 2초마다 1회)"""
    n, since = 0, None
    for t, on in samples:
        if on and (since is None or t - since >= 2.0):
            n, since = n + 1, t
        elif not on:
            since = None
    return n


def score(rows, ev, a, clear):
    """규정집 5.2로 점수 어림. rows: (t, X, Y, h, v, 바퀴 ymin, 바퀴 ymax, red, green, 단계)"""
    pen, notes = {}, []
    t_av = ev.get('avoid_line')
    t_end = ev.get('cross_end')
    # 장애물 구간(종료선 전): 충돌(h3), 바깥 실선 침범(h5). 가운데 점선은 벌점 없음
    hits = sum(1 for c in clear if c <= 0)
    if hits:
        pen['h3'] = hits
    zone1 = [(r[0], r[5] < es.LINE_R or r[6] > es.LINE_L) for r in rows if r[1] + WHEELBASE < a.avoid_x]
    if count_2s(zone1):
        pen['h5'] = count_2s(zone1)
    # 횡단보도 구간: 정지 위치(i3), 빨간불 출발·초록불 뒤 5초(i4), 차선 침범(i5, 점선 포함), 뒤쪽 선(i7)
    stop = ev.get('stop')
    if stop is None:
        notes.append('정지선 앞에서 서지 않음')
        pen['i3'] = 1
    elif stop[1] + FRONT > a.stop_x:
        pen['i3'] = 1
        notes.append(f'앞 범퍼가 정지선을 {stop[1] + FRONT - a.stop_x:.2f} m 넘어 섬')
    if ev.get('red_start'):
        pen['i4_red'] = 1
    if ev.get('green') is not None and ev.get('go') is not None and ev['go'] - ev['green'] > 5.0:
        pen['i4_late'] = 1
    if ev.get('green') is not None and ev.get('go') is None:
        pen['i4_late'] = 1
    zone2 = [(r[0], r[5] < es.LINE_R or r[6] > ls.LANE_HALF - ls.LINE_HALF) for r in rows if r[1] + WHEELBASE >= a.avoid_x]
    if count_2s(zone2):
        pen['i5'] = count_2s(zone2)
    if t_end is None:
        pen['i7'] = 1
    if 'stuck' in ev:
        notes.append(f'X {ev["stuck"][1]:.2f} m에서 멈춘 채 더 가지 못함')
    if a.cross_only:                                            # 횡단보도만 따로: 회피 점수 없음, 기본 감점 i6
        pen = {k: v for k, v in pen.items() if not k.startswith('h')}
        pen['i6'] = 1
        t_av = None
    total = 500 + (200 if t_av is not None else 0) + (100 if t_end is not None else 0)
    avoid = sum(PEN[k] * v for k, v in pen.items() if k.startswith('h'))
    cross = sum(PEN[k] * v for k, v in pen.items() if k.startswith('i'))
    total -= min(avoid, 200) + min(cross, 100)                 # 미션마다 벌점은 최대 200·100점(4.5·4.6)
    return total, pen, notes


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lidar', action='store_true', help='라이다 쪽만 돌림(본 실행과 함께 따로 켬)')
    ap.add_argument('--obs', default='3.5:1,9.0:2,16.0:1', help='장애물 X:차선(1 또는 2), 쉼표로')
    ap.add_argument('--avoid-x', type=float, default=20.0, help='회피 종료선 X(m)')
    ap.add_argument('--stop-x', type=float, default=21.5, help='정지선 X(m, 가까운 쪽 가장자리)')
    ap.add_argument('--vmax', type=float, default=0.47, help='linear.x 1.0일 때 속도(m/s)')
    ap.add_argument('--green-after', type=float, default=3.0, help='차가 멈추고 초록불까지(s)')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--limit', type=float, default=240.0, help='경기 시간(s, 규정 4분)')
    ap.add_argument('--accel', type=float, default=1.0)
    ap.add_argument('--decel', type=float, default=2.5)
    ap.add_argument('--lag', type=float, default=0.1, help='속도 명령 → 바퀴(s)')
    ap.add_argument('--steer-lag', type=float, default=0.0, help='조향 명령 → 조향 모터(s)')
    ap.add_argument('--start-x', type=float, default=0.0, help='출발 X(m)')
    ap.add_argument('--cross-only', action='store_true', help='횡단보도만 따로(회피 종료선 2 m 뒤에서 출발, 장애물 없음, i6 30점)')
    ap.add_argument('--csv')
    a = ap.parse_args()
    if a.cross_only:
        a.obs, a.start_x = f'{a.avoid_x + 60.0}:1', a.avoid_x - 2.0      # 장애물은 멀리 치움
    obs = []
    for tok in a.obs.split(','):
        xs, lane = tok.split(':')
        obs.append((float(xs), LANE1_Y if lane.strip() == '1' else 0.0))
    if a.lidar:
        es.run_lidar({'obs': obs})
        return
    cross_end = a.stop_x + STOP_W + GAP + STRIPE_L

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Joy
    from std_msgs.msg import Bool, Float32MultiArray, UInt8

    class Sim(Node):
        def __init__(self):
            super().__init__('mission_sim')
            self.p_img = self.create_publisher(Image, '/cam_lane/image_raw', qos_profile_sensor_data)
            self.p_pose = self.create_publisher(Float32MultiArray, '/evade_sim/pose', 10)
            self.p_red = self.create_publisher(Bool, '/light_stop', 10)
            self.p_green = self.create_publisher(Bool, '/light_green', 10)
            self.p_cross = self.create_publisher(Bool, '/cross_stop', 10)
            self.p_joy = self.create_publisher(Joy, '/joy', 10)
            self.create_subscription(Twist, '/cmd_out', self.on_cmd, 10)
            self.create_subscription(UInt8, '/drive_mode', lambda m: setattr(self, 'mode', m.data), 10)
            self.create_subscription(Bool, '/lane_changing', lambda m: setattr(self, 'changing', m.data), 10)
            self.create_subscription(Bool, '/lane_change_flag', lambda m: setattr(self, 'flag', m.data), 10)
            self.mode, self.changing, self.flag = None, False, False
            self.x, self.y, self.h, self.v = a.start_x, 0.0, 0.0, 0.0
            self.cmds = []                       # (받은 시각, linear, stn)
            self.stn, self.a_nom, self.active = 0, 0.0, False
            self.rng = np.random.default_rng(1)
            self.t0 = time.monotonic()
            self.last = 0.0
            self.t_key = None
            self.moving_t = 0.0
            self.halt = None
            self.ev = {}
            self.rows = []
            self.clear = [1e9] * len(obs)
            self.create_timer(0.02, self.physics)
            self.create_timer(1.0 / a.fps, self.camera)
            self.create_timer(0.1, self.signals)
            self.create_timer(2.0, self.press_start)

        def now(self):
            return time.monotonic() - self.t0

        def press_start(self):
            """팀장의 출발 키(21장 key_control과 같은 /joy A 누름·뗌). 자동 모드가 될 때까지 2초마다
            (새로 켠 노드는 cmd_mux와 서로 찾는 데 시간이 걸려 첫 누름이 닿지 않을 수 있다 — 21장)"""
            if self.mode == 1 and self.t_key is not None:
                return
            for v in (1, 0):
                j = Joy()
                j.axes = [0.0] * 8
                j.buttons = [v] + [0] * 11
                self.p_joy.publish(j)
                time.sleep(0.1)
            self.t_key = self.now() - 0.2

        def on_cmd(self, m):
            self.cmds.append((self.now(), float(m.linear.x), float(m.angular.z)))
            self.cmds = self.cmds[-60:]

        def cmd_at(self, t, lag):
            lin, stn = 0.0, 0.0
            for tc, l, s in self.cmds:
                if tc > t - lag:
                    break
                lin, stn = l, s
            return lin, stn

        def light(self, t):
            """(빨간불, 초록불): 처음부터 빨간불, 멈추고 green_after초 뒤 초록불"""
            st = self.ev.get('stop')
            if st is not None and t - st[0] >= a.green_after:
                self.ev.setdefault('green', t)
                return False, True
            return True, False

        def signals(self):
            red, green = self.light(self.now())
            self.p_red.publish(Bool(data=red))
            self.p_green.publish(Bool(data=green))
            self.p_cross.publish(Bool(data=False))

        def stage(self):
            if self.changing:
                return 'TO_LANE1' if self.flag else 'TO_LANE2'
            return 'LANE1' if self.flag else 'LANE2'

        def physics(self):
            t = self.now()
            dt, self.last = t - self.last, t
            lin, _ = self.cmd_at(t, a.lag)                 # 속도 명령은 a.lag 늦게(16장)
            _, stn = self.cmd_at(t, a.steer_lag)           # 조향은 17장처럼 바로(--steer-lag로 늦춤)
            stn = int(np.clip(round(stn), -1000, 1000))
            self.stn = 0 if abs(stn) < es.STN_DEAD else stn
            target_v = a.vmax * max(0.0, min(1.0, lin))
            if self.v > target_v:
                self.v = max(target_v, self.v - a.decel * dt)
            else:
                self.v = min(target_v, self.v + a.accel * dt)
            target = self.stn * 30.0 / 1000.0
            err = target - self.a_nom
            if not self.active and abs(err) > 4.0:
                self.active = True
            elif self.active and abs(err) <= 3.0:
                self.active = False
            if self.active:
                self.a_nom += max(-es.STEER_RATE * dt, min(es.STEER_RATE * dt, err))
            delta = math.radians(self.a_nom * es.DMAX / 30.0)
            self.x += self.v * math.cos(self.h) * dt
            self.y += self.v * math.sin(self.h) * dt
            self.h += self.v * math.tan(delta) / WHEELBASE * dt
            cs = es.car_corners(self.x, self.y, self.h)
            for i, (ox, oy) in enumerate(obs):
                self.clear[i] = min(self.clear[i], es.box_dist(cs, ox, oy))
            self.p_pose.publish(Float32MultiArray(data=[self.x, self.y, self.h]))
            red, green = self.light(t)
            fx = self.x + WHEELBASE * math.cos(self.h)                       # 앞바퀴 축
            if 'avoid_line' not in self.ev and fx >= a.avoid_x:
                self.ev['avoid_line'] = t
            # 정지: 회피 종료선을 지난 뒤 1초 넘게 멈춘 첫 자리(잠깐 멈췄다 다시 가면 'pause'로 셈)
            if self.t_key is not None and fx >= a.avoid_x and 'stop' not in self.ev:
                if self.v < 1e-3:
                    if self.halt is None:
                        self.halt = (t, self.x)
                    elif t - self.halt[0] >= 1.0:
                        self.ev['stop'] = self.halt
                elif self.halt is not None:
                    self.ev.setdefault('pauses', []).append(self.halt)
                    self.halt = None
            if 'stop' in self.ev and 'go' not in self.ev and self.v > 0.05:
                self.ev['go'] = t
                if red:
                    self.ev['red_start'] = True
            if 'cross_end' not in self.ev and fx >= cross_end:
                self.ev['cross_end'] = t
            # 멈춘 채 15초(정지선에서 신호를 기다리는 때 말고): 더 갈 수 없음으로 보고 끝냄(h4·c1에 해당)
            if self.v > 1e-3 or ('stop' in self.ev and 'go' not in self.ev):
                self.moving_t = t
            if self.t_key is not None and t - self.t_key > 5.0 and t - self.moving_t > 15.0:
                self.ev['stuck'] = (t - 15.0, self.x)
                raise SystemExit
            if self.t_key is not None and (fx >= cross_end + 1.5 or t - self.t_key > a.limit):
                raise SystemExit

        def camera(self):
            img = render(self.x, self.y, self.h, a.stop_x, self.rng)
            img = cv2.resize(img, (320, 240), interpolation=cv2.INTER_AREA)
            msg = Image()
            msg.height, msg.width = img.shape[:2]
            msg.encoding, msg.is_bigendian, msg.step = 'bgr8', 0, img.shape[1] * 3
            msg.data = img.tobytes()
            msg.header.stamp = self.get_clock().now().to_msg()
            self.p_img.publish(msg)
            ys = [p[1] for p in wheels(self.x, self.y, self.h)]          # 벌점은 바퀴로 판정(규정집 5.2)
            red, green = self.light(self.now())
            self.rows.append((round(self.now(), 3), round(self.x, 3), round(self.y, 3), round(math.degrees(self.h), 2),
                              round(self.v, 3), round(min(ys), 3), round(max(ys), 3), int(red), int(green), self.stage()))

    rclpy.init()
    node = Sim()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass
    rows, ev, clear, tk = node.rows, node.ev, node.clear, node.t_key or 0.0
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    rel = lambda t: f'{t - tk:6.2f} s' if t is not None else '   -   '
    print(('횡단보도만 따로: ' if a.cross_only else '') + f'미션 모형: 장애물 {a.obs}, 회피 종료선 X {a.avoid_x}, 정지선 X {a.stop_x}, linear.x 1.0 = {a.vmax:.2f} m/s,'
          f' 초록불은 멈춘 뒤 {a.green_after} s' + (f', 조향 늦어짐 {a.steer_lag} s' if a.steer_lag else ''))
    last = None
    for r in rows:
        if r[9] != last and r[0] >= tk:
            print(f'  {rel(r[0])}  X {r[1]:5.2f} m  Y {r[2]:+.2f} m  → {r[9]}')
            last = r[9]
    for i, ((ox, oy), c) in enumerate(zip(obs, clear) if not a.cross_only else []):
        print(f'  장애물 {i + 1}({"1" if oy > 0.4 else "2"}차선, X {ox:.1f} m): 가장 가까이 {c:.2f} m' + ('  ← 부딪침' if c <= 0 else ''))
    if not a.cross_only:
        print(f'  {rel(ev.get("avoid_line"))}  회피 종료선 통과(앞바퀴) = 회피주행 완수 시간')
    for tp, xp in ev.get('pauses', []):
        print(f'  {rel(tp)}  잠깐 멈춤: 앞 범퍼가 정지선 {a.stop_x - xp - FRONT:+.2f} m 앞')
    if 'stop' in ev:
        t, xs = ev['stop']
        print(f'  {rel(t)}  멈춤: 앞 범퍼가 정지선 {a.stop_x - xs - FRONT:+.2f} m 앞')
    print(f'  {rel(ev.get("green"))}  초록불')
    if 'go' in ev:
        print(f'  {rel(ev["go"])}  출발' + (f'(초록불 뒤 {ev["go"] - ev["green"]:.2f} s)' if 'green' in ev else '(빨간불!)'))
    print(f'  {rel(ev.get("cross_end"))}  횡단보도 뒤쪽 선 통과(앞바퀴)')
    total, pen, notes = score(rows, ev, a, clear)
    print('  벌점: ' + (', '.join(f'{k} × {v}' for k, v in pen.items()) if pen else '없음') + (' — ' + '; '.join(notes) if notes else ''))
    print(f'  점수 어림: {total}점 (기본 500' + (' + 회피 200' if 'avoid_line' in ev and not a.cross_only else '') + (' + 횡단보도 100' if 'cross_end' in ev else '') + ' − 벌점, 미션마다 최대 벌점까지)')
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'X', 'Y', 'heading_deg', 'v', 'wheel_ymin', 'wheel_ymax', 'red', 'green', 'stage'])
            w.writerows([(round(r[0] - tk, 3),) + r[1:] for r in rows])


if __name__ == '__main__':
    main()
