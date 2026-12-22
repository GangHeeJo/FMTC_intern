#!/usr/bin/env python3
"""scan_peek: /scan을 받아 차 기준으로 가장 가까운 점과 전방 감지 구역 안 점 수를 1초에 한 번 보여 준다(교재 14장).

obs_evade와 같은 계산(차 앞 = 스캔 −x, 차 오른쪽 = 스캔 +y, 0.1 < 거리 < 5.0 m만 씀)을 한다.
라이다 방향 확인, 장애물이 구역에 들어오는 거리 확인에 쓴다. 차를 움직이지 않는다.

    python3 scan_peek.py                                   # 구역 1.3~1.6 m, 좌우 ±0.4 m
    python3 scan_peek.py --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml
"""
import argparse

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def zone_from_yaml(path):
    """설정 파일의 obs_evade 부분에서 roi_near, roi_far, roi_half_width를 읽는다(없으면 obs_evade 기본값)"""
    import yaml
    with open(path, encoding='utf-8') as f:
        p = (yaml.safe_load(f).get('obs_evade') or {}).get('ros__parameters') or {}
    return p.get('roi_near', 1.0), p.get('roi_far', 1.15), p.get('roi_half_width', 0.4)


class Peek(Node):
    def __init__(self, near, far, half):
        super().__init__('scan_peek')
        self.zone = (near, far, half)
        self.last = None
        self.n_msgs = 0
        self.create_subscription(LaserScan, '/scan', self.cb, 10)
        self.create_timer(1.0, self.report)
        self.get_logger().info(f'구역: 앞 {near}~{far} m, 좌우 ±{half} m')

    def cb(self, msg):
        r = np.array(msg.ranges, dtype=float)
        a = np.linspace(msg.angle_min, msg.angle_max, len(r))
        ok = (r > 0.1) & (r < 5.0)
        ahead, right = -r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        near, far, half = self.zone
        n_zone = int(np.sum((ahead > near) & (ahead < far) & (np.abs(right) < half)))
        i = int(np.argmin(r[ok])) if ok.any() else None
        self.last = (len(r), int(ok.sum()), n_zone,
                     None if i is None else (r[ok][i], ahead[i], right[i]))
        self.n_msgs += 1

    def report(self):
        if self.last is None:
            self.get_logger().warn('/scan이 오지 않음')
            return
        n, n_ok, n_zone, nearest = self.last
        s = f'{self.n_msgs}개/초, 점 {n}개 중 쓸 만한 점 {n_ok}개, 구역 안 {n_zone}점'
        if nearest:
            s += f', 가장 가까운 점: 거리 {nearest[0]:.2f} m (앞 {nearest[1]:+.2f}, 오른쪽 {nearest[2]:+.2f})'
        self.get_logger().info(s)
        self.n_msgs = 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', help='obs_evade 설정이 든 yaml(구역 값을 읽음)')
    ap.add_argument('--near', type=float)
    ap.add_argument('--far', type=float)
    ap.add_argument('--half', type=float)
    a, ros_args = ap.parse_known_args()
    near, far, half = zone_from_yaml(a.params) if a.params else (1.3, 1.6, 0.4)
    near = a.near if a.near is not None else near
    far = a.far if a.far is not None else far
    half = a.half if a.half is not None else half
    rclpy.init(args=ros_args)
    node = Peek(near, far, half)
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
