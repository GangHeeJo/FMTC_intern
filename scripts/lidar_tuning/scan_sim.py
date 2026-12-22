#!/usr/bin/env python3
"""scan_sim: 차 앞의 상자 모양 장애물을 2D 라이다로 본 스캔을 만든다(교재 14장).

sllidar_ros2(angle_compensate 끔)가 내는 것과 같은 꼴의 LaserScan을 만든다: 각도는 반시계 + (ROS 약속),
장치의 0°(정면 표시) 방향이 스캔 좌표의 −x, 반사가 없으면 inf. obs_evade처럼 차 앞 = −x, 차 오른쪽 = +y로 본다.

    python3 scan_sim.py count --dist 1.0 1.3 1.6 2.0         # 거리마다 감지 구역 안 점 수(ROS 필요 없음)
    python3 scan_sim.py count --dist 1.3 --width 0.48 --lat 0.2 --points 800
    python3 scan_sim.py pub --start 3.0 --v 0.47              # ROS: /scan을 10 Hz로 보냄(장애물이 v로 다가옴)

가정: 한 바퀴 800점(8000점/초, 10 Hz), 거리 잡음 1 cm(표준편차), 장애물은 축에 나란한 직사각형(기본 1.03 × 0.48 m).
"""
import argparse
import math

import numpy as np


def ray_box(theta, box):
    """스캔 좌표에서 각 theta 방향 반직선이 직사각형(xmin, xmax, ymin, ymax)에 닿는 거리(없으면 inf)"""
    dx, dy = np.cos(theta), np.sin(theta)
    xmin, xmax, ymin, ymax = box
    with np.errstate(divide='ignore', invalid='ignore'):
        tx1, tx2 = xmin / dx, xmax / dx
        ty1, ty2 = ymin / dy, ymax / dy
    t_near = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    t_far = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    hit = (t_far >= t_near) & (t_near > 0)
    return np.where(hit, t_near, np.inf)


def make_scan(obstacles, points=800, noise=0.01, dropout=0.0, max_range=12.0, rng=None):
    """obstacles: [(앞 거리, 오른쪽 거리, 길이, 폭)] (차 기준, 장애물의 라이다 쪽 면까지의 앞 거리)
    반환: angle_min, angle_increment, ranges(float32)"""
    rng = rng or np.random.default_rng(0)
    raw = np.arange(points) * 360.0 / points              # 장치 각도(시계 방향, 0 = 정면 표시)
    raw_min, raw_max = raw[0], raw[-1]
    angle_min = math.pi - math.radians(raw_max)          # sllidar_node.cpp publish_scan과 같은 변환
    angle_max = math.pi - math.radians(raw_min)
    inc = (angle_max - angle_min) / (points - 1)
    theta = angle_min + inc * np.arange(points)
    r = np.full(points, np.inf)
    for ahead, right, length, width in obstacles:
        # 차 앞 = 스캔 −x, 차 오른쪽 = 스캔 +y
        box = (-(ahead + length), -ahead, right - width / 2, right + width / 2)
        r = np.minimum(r, ray_box(theta, box))
    finite = np.isfinite(r)
    r[finite] += rng.normal(0.0, noise, finite.sum())
    r[finite & (rng.random(points) < dropout)] = np.inf
    r[r > max_range] = np.inf
    return angle_min, inc, r.astype(np.float32)


def zone_count(angle_min, inc, ranges, near=1.3, far=1.6, half_w=0.4):
    """obs_evade.scan_callback 전방 구역과 같은 계산"""
    ranges = np.asarray(ranges, float)
    angles = np.linspace(angle_min, angle_min + inc * (len(ranges) - 1), len(ranges))
    ok = (ranges > 0.1) & (ranges < 5.0)
    x = ranges[ok] * np.cos(angles[ok])
    y = ranges[ok] * np.sin(angles[ok])
    ahead, right = -x, y
    return int(np.sum((ahead > near) & (ahead < far) & (np.abs(right) < half_w))), int(ok.sum())


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('count', 'pub'):
        s = sub.add_parser(name)
        s.add_argument('--width', type=float, default=0.48, help='장애물 폭(m)')
        s.add_argument('--length', type=float, default=1.03, help='장애물 길이(m)')
        s.add_argument('--lat', type=float, default=0.0, help='장애물 가운데가 차 가운데에서 오른쪽으로 떨어진 거리(m)')
        s.add_argument('--points', type=int, default=800, help='한 바퀴 점 수')
        s.add_argument('--noise', type=float, default=0.01)
        s.add_argument('--dropout', type=float, default=0.0, help='점이 빠질 확률')
        s.add_argument('--near', type=float, default=1.3)
        s.add_argument('--far', type=float, default=1.6)
        s.add_argument('--half', type=float, default=0.4)
    sub.choices['count'].add_argument('--dist', type=float, nargs='+', required=True, help='장애물의 가까운 면까지 앞 거리(m)')
    sub.choices['count'].add_argument('--repeat', type=int, default=20, help='거리마다 스캔 수(잡음 다르게)')
    pb = sub.choices['pub']
    pb.add_argument('--start', type=float, default=3.0, help='처음 장애물까지 앞 거리(m)')
    pb.add_argument('--v', type=float, default=0.47, help='차가 다가가는 속도(m/s)')
    pb.add_argument('--hz', type=float, default=10.0)
    a = ap.parse_args()

    if a.cmd == 'count':
        rng = np.random.default_rng(1)
        res = math.degrees(2 * math.pi / a.points)
        print(f'장애물 {a.length:.2f} × {a.width:.2f} m, 오른쪽 {a.lat:+.2f} m, 한 바퀴 {a.points}점(약 {res:.2f}°), '
              f'구역 앞 {a.near}~{a.far} m, 좌우 ±{a.half} m')
        print('  앞 거리(m) | 구역 안 점 수(최소~최대) | 유효한 점 전체')
        for d in a.dist:
            cs = [zone_count(*make_scan([(d, a.lat, a.length, a.width)], a.points, a.noise, a.dropout, rng=rng),
                             a.near, a.far, a.half) for _ in range(a.repeat)]
            c = [q[0] for q in cs]
            print(f'  {d:9.2f} | {int(np.median(c)):5d} ({min(c)}~{max(c)}) | {cs[0][1]}')
        return

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = Node('scan_sim')
    pub = node.create_publisher(LaserScan, '/scan', 10)          # sllidar_node와 같은 QoS(신뢰성, 10개)
    rng = np.random.default_rng(2)
    t0 = node.get_clock().now()
    state = {'k': 0}

    def tick():
        t = state['k'] / a.hz
        state['k'] += 1
        d = a.start - a.v * t
        amin, inc, r = make_scan([(d, a.lat, a.length, a.width)] if d > 0.05 else [], a.points, a.noise, a.dropout, rng=rng)
        m = LaserScan()
        m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = 'laser'
        m.angle_min, m.angle_increment = float(amin), float(inc)
        m.angle_max = float(amin + inc * (a.points - 1))
        m.scan_time = 1.0 / a.hz
        m.time_increment = m.scan_time / (a.points - 1)
        m.range_min, m.range_max = 0.05, 12.0
        m.ranges = r.tolist()
        pub.publish(m)
        n_in = zone_count(amin, inc, r, a.near, a.far, a.half)[0]
        node.get_logger().info(f't={t:4.1f}s 앞 거리 {d:4.2f} m, 구역 안 {n_in}점')

    node.create_timer(1.0 / a.hz, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                   # Ctrl+C: 오류 메시지 없이 끝냄
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
