#!/usr/bin/env python3
"""crosswalk_sim: 횡단보도 정지선 검출과 정지·출발을 차 없이 시험한다(교재 16장).

차선 카메라 모형(lane_sim.py와 같은 값)으로 정지선과 줄무늬가 있는 바닥을 640x480 영상으로 그리고,
lane_trace의 crosswalk_detect()를 그대로 돌린다.

    python3 crosswalk_sim.py scene --dist 1.6 1.4 1.2 1.0          # 거리마다 /stop_line_y 값(ROS 노드 필요 없음)
    python3 crosswalk_sim.py scene --dist 1.3 --yaw 15 --save a.png
    python3 crosswalk_sim.py run --green-after 3                    # ROS: decision_auto를 먼저 켜 둔다

run은 카메라처럼 30 Hz로 /stop_line_y와 /cmd_lane(직진)을 보내고, 신호(/light_stop, /light_green)를
시간표대로 보내며, /cmd_auto를 받아 차를 움직인다. 모터 노드는 켜지 않는다.

거리는 '뒷바퀴 축 가운데에서 정지선 가까운 쪽 가장자리까지'(앞 범퍼까지는 0.81 m를 뺀다).
가정(실차에서 다시 잴 값): 정지선 폭 5 cm, 정지선과 줄무늬 사이 0.20 m, 줄무늬 1.0 × 0.1 m·간격 0.15 m·7개(규정집 도면),
속도 = 0.47 m/s × linear.x, 명령이 바퀴에 닿기까지 0.1 s, 감속 2.5 m/s²(10/19 기록 'stop_line_y 300이면 y 348에 섬'이 나오도록 맞춘 값),
가속 1.0 m/s². 보닛은 화면 가운데 위쪽 y 332에서 시작하는 타원.
"""
import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lane_tuning'))
import lane_sim as ls                     # noqa: E402  카메라 모형(ground_grid)
import lane_trace.lane_trace as lt         # noqa: E402  crosswalk_detect

FRONT = 0.81                 # 뒷바퀴 축 → 앞 범퍼(휠베이스 0.54 + 앞 오버행 0.27)
STOP_W, GAP = 0.05, 0.20
STRIPE_L, STRIPE_W, STRIPE_GAP, N_STRIPE = 1.0, 0.1, 0.15, 7
ROAD_MIN, ROAD_MAX = -ls.LANE_HALF - ls.LINE_HALF, 3 * ls.LANE_HALF + ls.LINE_HALF   # 바깥 실선 바깥쪽 가장자리

GX, GY = ls.ground_grid()
_vv, _uu = np.mgrid[0:ls.H_IMG, 0:ls.W_IMG]
BONNET = ((_uu - 325) / 240.0) ** 2 + ((_vv - 520) / 188.0) ** 2 <= 1.0
_NOISE = [np.random.default_rng(i).normal(0.0, 3.0, (ls.H_IMG, ls.W_IMG, 3)).astype(np.float32) for i in range(8)]


def render(dist, d_off=0.0, yaw_deg=0.0, k=0, n_stripe=N_STRIPE):
    """정지선까지 dist(m), 차로 가운데에서 왼쪽으로 d_off(m), 차 방향이 길과 yaw_deg(°, + 왼쪽)일 때 영상(BGR)"""
    h = math.radians(yaw_deg)
    X = GX * math.cos(h) - GY * math.sin(h)             # 길 좌표(정지선까지 앞, 2차선 가운데에서 왼쪽)
    Y = d_off + GX * math.sin(h) + GY * math.cos(h)
    img = np.empty((ls.H_IMG, ls.W_IMG, 3), np.float32)
    img[:] = (108, 110, 112)
    img[(Y < -(ls.LANE_HALF + 0.05)) | (Y > 3 * ls.LANE_HALF + 0.05)] = (129, 183, 170)
    white = (np.abs(Y + ls.LANE_HALF) < ls.LINE_HALF) | (np.abs(Y - 3 * ls.LANE_HALF) < ls.LINE_HALF)
    white |= (np.abs(Y - ls.LANE_HALF) < ls.LINE_HALF) & (np.mod(X, ls.DASH_PERIOD) < ls.DASH_ON) & (X < dist)
    road = (Y > ROAD_MIN) & (Y < ROAD_MAX)
    white |= road & (X >= dist) & (X < dist + STOP_W)
    x0 = dist + STOP_W + GAP
    for i in range(n_stripe):
        lo = -ls.LANE_HALF + 0.1 + (STRIPE_W + STRIPE_GAP) * i
        white |= (X >= x0) & (X < x0 + STRIPE_L) & (Y >= lo) & (Y < lo + STRIPE_W)
    img[white] = (188, 190, 187)
    img += _NOISE[k % len(_NOISE)]
    img[BONNET] = (205, 205, 210)
    return np.clip(img, 0, 255).astype(np.uint8)


def detect(img):
    y, nz = lt.crosswalk_detect(img)
    return (-1.0 if y is None else float(y)), nz


# ---------------------------------------------------------------- scene
def cmd_scene(a):
    print(f'정지선 앞 방향 {a.yaw:+.0f}°, 차로 가운데에서 왼쪽 {a.offset:+.2f} m, 줄무늬 {a.stripes}개')
    print('  정지선까지(뒷바퀴 축) | 앞 범퍼에서 | /stop_line_y | 줄무늬 수')
    for d in a.dist:
        y, nz = detect(render(d, a.offset, a.yaw, n_stripe=a.stripes))
        ys = '   -1(없음)' if y < 0 else f'{y:11.1f}'
        print(f'  {d:20.2f} | {d - FRONT:+10.2f} | {ys} | {nz}')
    if a.save:
        import cv2
        cv2.imwrite(a.save, render(a.dist[0], a.offset, a.yaw, n_stripe=a.stripes))
        print('저장:', a.save)


# ---------------------------------------------------------------- run
def cmd_run(a):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32, UInt8

    class Sim(Node):
        def __init__(self):
            super().__init__('crosswalk_sim')
            self.p_line = self.create_publisher(Float32, '/stop_line_y', 10)
            self.p_lane = self.create_publisher(Twist, '/cmd_lane', 10)
            self.p_red = self.create_publisher(Bool, '/light_stop', 10)
            self.p_green = self.create_publisher(Bool, '/light_green', 10)
            self.p_cross = self.create_publisher(Bool, '/cross_stop', 10)
            self.p_mode = self.create_publisher(UInt8, '/drive_mode', 10)
            self.create_subscription(Twist, '/cmd_auto', self.on_auto, 10)
            self.cmds = []                    # (받은 시각, linear.x)
            self.x = a.start                  # 정지선까지 남은 거리(뒷바퀴 축)
            self.v = a.v
            self.t0 = time.monotonic()
            self.last = self.t0
            self.k = 0
            self.lost = False
            self.t_stop = None                # 처음 멈춘 시각
            self.t_green = None
            self.rows = []
            self.events = []
            self.create_timer(1.0 / a.fps, self.camera)
            self.create_timer(1.0 / 9.2, self.signals)
            self.create_timer(0.5, lambda: self.p_mode.publish(UInt8(data=1)))

        def now(self):
            return time.monotonic() - self.t0

        def on_auto(self, msg):
            self.cmds.append((self.now(), float(msg.linear.x)))

        def cmd_at(self, t):
            """lag초 전에 받은 마지막 /cmd_auto의 속도(받기 전에는 1.0으로 다가오는 중)"""
            lin = 1.0
            for tc, l in self.cmds:
                if tc > t - a.lag:
                    break
                lin = l
            return lin * a.v

        def light(self, t):
            """(빨강·노랑, 초록, 보냄 여부)"""
            if self.t_stop is None:
                return True, False, True
            ts = t - self.t_stop
            if a.flicker and 0.0 <= ts < 0.3:
                return False, False, True          # 서는 순간 빨간불이 잠깐 안 보임(10/19 bag_full_195517)
            if a.silent and 1.0 <= ts < 1.0 + a.silent:
                return True, False, False          # 신호 노드가 멈춤
            if ts >= a.green_after:
                if self.t_green is None:
                    self.t_green = t
                    self.events.append((round(t, 2), '초록불로 바뀜'))
                return False, True, True
            return True, False, True

        def signals(self):
            red, green, send = self.light(self.now())
            if send:
                self.p_red.publish(Bool(data=red))
                self.p_green.publish(Bool(data=green))
                self.p_cross.publish(Bool(data=False))

        def camera(self):
            t = self.now()
            dt = t - (self.last - self.t0)
            self.last = time.monotonic()
            target = self.cmd_at(t)
            if self.v > target:
                self.v = max(target, self.v - a.decel * dt)
            else:
                self.v = min(target, self.v + a.accel * dt)
            self.x -= self.v * dt
            if self.t_stop is None and self.v < 1e-3 and t > 0.5:
                self.t_stop = t
                self.events.append((round(t, 2), f'멈춤: 정지선까지 {self.x:.3f} m(앞 범퍼 {self.x - FRONT:+.3f} m)'))
            if self.t_green is not None and self.v > 0.05 and not any(e[1].startswith('출발') for e in self.events):
                self.events.append((round(t, 2), f'출발(초록불 뒤 {t - self.t_green:.2f} s)'))
            y, nz = detect(render(self.x, a.offset, a.yaw, self.k))
            if a.lose_after_y and (y > a.lose_after_y or self.lost):
                self.lost = self.lost or y > a.lose_after_y
                y = -1.0                           # 이 아래로는 정지선을 놓침(10/19 bag_full_193634처럼)
            self.k += 1
            self.p_line.publish(Float32(data=y))
            m = Twist()
            m.linear.x = 1.0
            self.p_lane.publish(m)
            red, green, _ = self.light(t)
            self.rows.append((round(t, 3), round(self.x, 4), round(self.v, 3), round(y, 1), red, green))
            if t > a.length:
                raise SystemExit

    rclpy.init()
    node = Sim()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass
    rows, events = node.rows, node.events
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    print(f'출발 {a.start:.2f} m(뒷바퀴 축→정지선), {a.v} m/s, 초록불은 멈춘 뒤 {a.green_after} s'
          + (', 서는 순간 빨간불 0.3 s 안 보임' if a.flicker else '') + (f', 신호 {a.silent} s 끊김' if a.silent else '')
          + (f', y {a.lose_after_y:.0f}을 넘으면 정지선 놓침' if a.lose_after_y else ''))
    seen = [r for r in rows if r[3] >= 0]
    if seen:
        print(f'  {seen[0][0]:6.2f} s  정지선 처음 보임: 정지선까지 {seen[0][1]:.2f} m, y {seen[0][3]:.0f}')
    for t, e in events:
        print(f'  {t:6.2f} s  {e}')
    crossed = [r for r in rows if r[1] < -STOP_W]
    if crossed:
        print(f'  {crossed[0][0]:6.2f} s  뒷바퀴 축이 정지선을 지남')
    if a.csv:
        import csv
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'dist', 'v', 'stop_line_y', 'red', 'green'])
            w.writerows(rows)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('scene', 'run'):
        s = sub.add_parser(name)
        s.add_argument('--yaw', type=float, default=0.0, help='차 방향과 길의 각(°, + 왼쪽)')
        s.add_argument('--offset', type=float, default=0.0, help='차로 가운데에서 왼쪽으로(m)')
    sc = sub.choices['scene']
    sc.add_argument('--dist', type=float, nargs='+', required=True)
    sc.add_argument('--save')
    sc.add_argument('--stripes', type=int, default=N_STRIPE, help='줄무늬 수(0이면 가로선만)')
    r = sub.choices['run']
    r.add_argument('--start', type=float, default=3.0)
    r.add_argument('--v', type=float, default=0.47)
    r.add_argument('--fps', type=float, default=30.0)
    r.add_argument('--lag', type=float, default=0.1)
    r.add_argument('--decel', type=float, default=2.5)
    r.add_argument('--accel', type=float, default=1.0)
    r.add_argument('--green-after', type=float, default=3.0, help='멈춘 뒤 초록불까지(s)')
    r.add_argument('--flicker', action='store_true', help='서는 순간 빨간불이 0.3 s 안 보임')
    r.add_argument('--silent', type=float, default=0.0, help='멈추고 1 s 뒤 신호가 이만큼 끊김(s)')
    r.add_argument('--lose-after-y', type=float, default=0.0, help='정지선이 이 y를 넘은 뒤로는 못 찾은 것으로(-1) 보냄')
    r.add_argument('--length', type=float, default=14.0)
    r.add_argument('--csv')
    a = ap.parse_args()
    cmd_scene(a) if a.cmd == 'scene' else cmd_run(a)


if __name__ == '__main__':
    main()
