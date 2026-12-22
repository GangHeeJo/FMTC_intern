#!/usr/bin/env python3
"""evade_sim: 장애물 회피를 차 없이 시험한다(교재 17장).

실제 lane_trace, obs_evade, decision_auto 노드를 켜 둔 채 이 도구를 돌리면, 곧은 2차선 길에서
  · 차선 카메라 영상(/cam_lane/image_raw, 실차처럼 320x240, lane_sim.py와 같은 카메라 모형)과
  · 라이다 스캔(/scan, 10 Hz, scan_sim.py와 같은 꼴, 장애물은 직사각형)을
차의 지금 자리에서 만들어 보내고, /cmd_auto를 받아 차를 움직인다(cmd_mux·serial_sender·펌웨어 조향은 lane_sim과 같은 모형).

    python3 evade_sim.py --list
    python3 evade_sim.py one --lidar &            # 라이다 쪽(따로 켬)
    python3 evade_sim.py one --csv one.csv        # 2차선에 장애물 하나

좌표: X = 길 방향(출발점 0), Y = 2차선 가운데에서 왼쪽(+). 1차선 가운데는 Y = 0.85.
가정(실차에서 다시 잴 값): 속도 0.47 m/s × linear.x, 최대 조향 25°·40 °/s(펌웨어 4°/3° 데드밴드), 라이다는 뒷바퀴 축 앞 0.80 m,
장애물은 S1과 같은 크기(1.03 × 0.48 m)로 카메라 영상에는 그리지 않음(바닥의 선만 그림), 모터 노드는 켜지 않음.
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
import lane_sim as ls                     # noqa: E402

LANE1_Y = 2 * ls.LANE_HALF                # 0.85
REAR, FRONT, HALF_W = 0.22, 0.81, 0.24    # 뒷바퀴 축에서 뒤 끝·앞 끝, 반폭(mode_mission.yaml 치수)
LIDAR_X = 0.80
OBS_L, OBS_W = 1.03, 0.48
V_MAX, DMAX, STEER_RATE, STN_DEAD = 0.47, 25.0, 40.0, 50
# 바깥쪽 실선(2차선 오른쪽 Y=-0.425, 1차선 왼쪽 Y=1.275)의 안쪽 가장자리
LINE_R, LINE_L = -ls.LANE_HALF + ls.LINE_HALF, 3 * ls.LANE_HALF - ls.LINE_HALF

SCENARIOS = {
    'one':   dict(obs=[(6.0, 0.0)], length=24.0, note='2차선(가운데 Y=0)에 장애물 하나, 6 m 앞'),
    'rule':  dict(obs=[(3.5, LANE1_Y), (9.0, 0.0), (16.0, LANE1_Y)], length=30.0,
                  note='규정집처럼: 1차선 고정 장애물 → 2차선 → 1차선(위치는 예)'),
    'two2':  dict(obs=[(6.0, 0.0), (13.0, 0.0)], length=30.0, note='2차선에 장애물 둘, 7 m 간격'),
    'block': dict(obs=[(6.0, 0.0), (8.5, LANE1_Y)], length=24.0,
                  note='2차선 장애물 바로 뒤 1차선에 장애물(앞뒤가 다 막힘)'),
}


def car_corners(x, y, h):
    c, s = math.cos(h), math.sin(h)
    pts = [(-REAR, -HALF_W), (-REAR, HALF_W), (FRONT, HALF_W), (FRONT, -HALF_W)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def box_dist(corners, ox, oy):
    """차 모서리들과 장애물 직사각형(X ox~ox+L, Y oy±W/2) 사이의 가장 짧은 거리(겹치면 0 이하)"""
    xmin, xmax, ymin, ymax = ox, ox + OBS_L, oy - OBS_W / 2, oy + OBS_W / 2
    best = 1e9
    for px, py in corners:
        dx = max(xmin - px, 0.0, px - xmax)
        dy = max(ymin - py, 0.0, py - ymax)
        best = min(best, math.hypot(dx, dy) if (dx or dy) else -1.0)
    # 장애물 모서리가 차 안에 들어간 경우도 겹침
    return best


def scan_ranges(x, y, h, obstacles, points=800, noise=0.01, rng=None):
    """sllidar_node 꼴(angle_min = π − 359.55°, 차 앞 = −x, 오른쪽 = +y)의 스캔"""
    rng = rng or np.random.default_rng(0)
    inc = 2 * math.pi / points
    amin = math.pi - math.radians(360.0 * (points - 1) / points)
    th = amin + inc * np.arange(points)
    ahead, left = -np.cos(th), -np.sin(th)                   # 차 기준 방향
    ang = h + np.arctan2(left, ahead)                         # 길 기준 방향
    dx, dy = np.cos(ang), np.sin(ang)
    lx, ly = x + LIDAR_X * math.cos(h), y + LIDAR_X * math.sin(h)
    r = np.full(points, np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        for ox, oy in obstacles:
            tx1, tx2 = (ox - lx) / dx, (ox + OBS_L - lx) / dx
            ty1, ty2 = (oy - OBS_W / 2 - ly) / dy, (oy + OBS_W / 2 - ly) / dy
            tn = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
            tf = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
            hit = (tf >= tn) & (tn > 0)
            r = np.minimum(r, np.where(hit, tn, np.inf))
    fin = np.isfinite(r)
    r[fin] += rng.normal(0, noise, fin.sum())
    return amin, inc, r.astype(np.float32)


def run_lidar(sc):
    """따로 돈다: /evade_sim/pose(차 자리)를 받아 10 Hz로 /scan을 보냄(한 프로세스에서 영상과 함께 만들면 밀림)"""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, Float32MultiArray

    class Lidar(Node):
        def __init__(self):
            super().__init__('evade_sim_lidar')
            self.pose = None
            self.rng = np.random.default_rng(2)
            self.pub = self.create_publisher(LaserScan, '/scan', 10)
            self.sent = self.create_publisher(Bool, '/evade_sim/scan_sent', 10)
            self.create_subscription(Float32MultiArray, '/evade_sim/pose', lambda m: setattr(self, 'pose', list(m.data)), 10)
            self.create_timer(0.1, self.tick)

        def tick(self):
            if self.pose is None:
                return
            amin, inc, r = scan_ranges(*self.pose, sc['obs'], rng=self.rng)
            m = LaserScan()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'laser'
            m.angle_min, m.angle_increment = float(amin), float(inc)
            m.angle_max = float(amin + inc * (len(r) - 1))
            m.scan_time, m.time_increment = 0.1, 0.1 / (len(r) - 1)
            m.range_min, m.range_max = 0.05, 12.0
            m.ranges = r.tolist()
            self.pub.publish(m)
            self.sent.publish(Bool(data=True))

    rclpy.init()
    node = Lidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario', nargs='?', choices=sorted(SCENARIOS))
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--fps', type=float, default=15.0, help='카메라 영상 빠르기')
    ap.add_argument('--start-lane', type=int, default=2, choices=(1, 2))
    ap.add_argument('--vmax', type=float, default=V_MAX, help='linear.x 1.0일 때 속도(m/s)')
    ap.add_argument('--length', type=float, help='시험 시간(s)')
    ap.add_argument('--cmd', default='/cmd_auto', help='차를 움직일 명령 토픽(cmd_mux까지 켜면 /cmd_out)')
    ap.add_argument('--csv')
    ap.add_argument('--lidar', action='store_true', help='라이다 쪽만 돌림(본 실행과 함께 따로 켬)')
    a = ap.parse_args()
    if a.list or not a.scenario:
        for k in sorted(SCENARIOS):
            print(f'{k:6s} {SCENARIOS[k]["note"]}')
        return
    sc = SCENARIOS[a.scenario]
    if a.lidar:
        run_lidar(sc)
        return
    length = a.length or sc['length']

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import Bool, Float32MultiArray, UInt8

    track = ls.Track([('S', 40.0)])
    grid = ls.ground_grid()

    class Sim(Node):
        def __init__(self):
            super().__init__('evade_sim')
            self.p_img = self.create_publisher(Image, '/cam_lane/image_raw', qos_profile_sensor_data)
            self.p_pose = self.create_publisher(Float32MultiArray, '/evade_sim/pose', 10)
            self.p_mode = self.create_publisher(UInt8, '/drive_mode', 10)
            self.p_light = self.create_publisher(Bool, '/light_stop', 10)
            self.p_green = self.create_publisher(Bool, '/light_green', 10)
            self.create_subscription(Twist, a.cmd, self.on_auto, 10)
            self.create_subscription(Bool, '/lane_changing', lambda m: setattr(self, 'changing', m.data), 10)
            self.create_subscription(Bool, '/lane_change_flag', lambda m: setattr(self, 'flag', m.data), 10)
            self.create_subscription(Twist, '/cmd_obs', lambda m: setattr(self, 'obs_t', self.now()), 10)
            self.create_subscription(Bool, '/crosswalk_active', lambda m: setattr(self, 'cw', m.data), 10)
            self.cw = False
            self.n_scan = 0
            self.changing, self.flag, self.obs_t = False, a.start_lane == 1, -1.0
            self.x, self.y, self.h = 0.0, (LANE1_Y if a.start_lane == 1 else 0.0), 0.0
            self.auto = (0.0, 0.0)
            self.stn, self.speed, self.a_nom, self.active = 0, 0.0, 0.0, False
            self.rng = np.random.default_rng(1)
            self.t0 = time.monotonic()
            self.last = 0.0
            self.next_mux = 0.0
            self.rows = []
            self.min_clear = [1e9] * len(sc['obs'])
            self.create_timer(0.02, self.physics)
            self.create_timer(1.0 / a.fps, self.camera)
            self.create_subscription(Bool, '/evade_sim/scan_sent', lambda m: setattr(self, 'n_scan', self.n_scan + 1), 10)
            self.create_timer(0.5, self.slow)

        def now(self):
            return time.monotonic() - self.t0

        def on_auto(self, msg):
            self.auto = (float(msg.linear.x), float(msg.angular.z))

        def state(self):
            if self.changing:
                return 'TO_LANE1' if self.flag else 'TO_LANE2'
            return 'LANE1' if self.flag else 'LANE2'

        def physics(self):
            t = self.now()
            dt, self.last = t - self.last, t
            # cmd_mux를 안 켰으면 그 20 Hz 고르기를 여기서 흉내 냄. 켰으면(/cmd_out) 받은 명령을 바로 씀
            # (둘 다 하면 20 Hz 고르기가 두 번 들어가 늦어짐이 최대 0.05초 더 생김 — 20장)
            if a.cmd != '/cmd_auto' or t >= self.next_mux:
                self.next_mux += 0.05
                stn = int(np.clip(round(self.auto[1]), -1000, 1000))
                self.stn = 0 if abs(stn) < STN_DEAD else stn
                self.speed = a.vmax * max(0.0, min(1.0, self.auto[0]))
            target = self.stn * 30.0 / 1000.0             # 펌웨어 목표각(명목 °)
            err = target - self.a_nom
            if not self.active and abs(err) > 4.0:
                self.active = True
            elif self.active and abs(err) <= 3.0:
                self.active = False
            if self.active:
                self.a_nom += max(-STEER_RATE * dt, min(STEER_RATE * dt, err))
            delta = math.radians(self.a_nom * DMAX / 30.0)
            self.x += self.speed * math.cos(self.h) * dt
            self.y += self.speed * math.sin(self.h) * dt
            self.h += self.speed * math.tan(delta) / ls.WHEELBASE * dt
            cs = car_corners(self.x, self.y, self.h)
            for i, (ox, oy) in enumerate(sc['obs']):
                self.min_clear[i] = min(self.min_clear[i], box_dist(cs, ox, oy))
            self.p_pose.publish(Float32MultiArray(data=[self.x, self.y, self.h]))
            if t > length:
                raise SystemExit

        def camera(self):
            img = ls.render(track, (self.x, self.y, self.h), grid, self.rng)
            img = cv2.resize(img, (320, 240), interpolation=cv2.INTER_AREA)   # 실차처럼 320x240으로 보냄(11장)
            msg = Image()                              # cv_bridge 없이 bgr8 영상 메시지를 만듦
            msg.height, msg.width = img.shape[:2]
            msg.encoding, msg.is_bigendian, msg.step = 'bgr8', 0, img.shape[1] * 3
            msg.data = img.tobytes()
            msg.header.stamp = self.get_clock().now().to_msg()
            self.p_img.publish(msg)
            cs = car_corners(self.x, self.y, self.h)
            ys = [p[1] for p in cs]
            self.rows.append((round(self.now(), 3), round(self.x, 3), round(self.y, 3), round(math.degrees(self.h), 2),
                              round(self.speed, 3), self.stn, self.state(), int(self.now() - self.obs_t < 0.2),
                              round(min(ys), 3), round(max(ys), 3), int(self.cw), self.n_scan))

        def slow(self):
            if a.cmd == '/cmd_auto':                  # cmd_mux를 안 켰을 때만 자동 모드를 대신 알림
                self.p_mode.publish(UInt8(data=1))
            self.p_light.publish(Bool(data=False))
            self.p_green.publish(Bool(data=False))

    rclpy.init()
    node = Sim()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass
    rows, clear = node.rows, node.min_clear
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    print(f'시나리오 {a.scenario}: {sc["note"]}, linear.x 1.0 = {a.vmax:.2f} m/s')
    print(f'  {len(rows)}장 보냄(영상 {a.fps:.0f} Hz), 끝 위치 X {rows[-1][1]:.2f} m, Y {rows[-1][2]:+.2f} m')
    last = None
    for r in rows:
        if r[6] != last:
            print(f'  {r[0]:6.2f} s  X {r[1]:5.2f} m  Y {r[2]:+.2f} m  방향 {r[3]:+6.1f}°  → {r[6]}')
            last = r[6]
    for i, ((ox, oy), c) in enumerate(zip(sc['obs'], clear)):
        lane = '1차선' if oy > 0.4 else '2차선'
        print(f'  장애물 {i + 1}({lane}, X {ox:.1f} m): 가장 가까이 {c:.2f} m' + ('  ← 부딪침' if c <= 0 else ''))
    ymin, ymax = min(r[8] for r in rows), max(r[9] for r in rows)
    print(f'  차체 Y 범위 {ymin:+.2f} ~ {ymax:+.2f} m (바깥 실선 안쪽 가장자리 {LINE_R:+.2f} / {LINE_L:+.2f})'
          + ('  ← 바깥 실선 침범' if ymin < LINE_R or ymax > LINE_L else ''))
    stopped = [r for r in rows if r[4] == 0.0 and r[0] > 1.0]
    if stopped:
        print(f'  속도 0인 영상 {len(stopped)}장(처음 {stopped[0][0]:.2f} s, X {stopped[0][1]:.2f} m)')
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'X', 'Y', 'heading_deg', 'speed', 'stn', 'state', 'obs_cmd', 'car_ymin', 'car_ymax', 'crosswalk_active', 'n_scan'])
            w.writerows(rows)


if __name__ == '__main__':
    main()
