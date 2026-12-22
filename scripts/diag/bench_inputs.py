#!/usr/bin/env python3
"""bench_inputs: 고장 진단 연습용 입력 흉내 노드(교재 25장). 카메라·차선·신호 노드 대신 토픽만 보낸다.

    python3 bench_inputs.py --auto-at 3                       # 3초에 A(자동) 버튼, 차선 30 Hz, 신호 10 Hz
    python3 bench_inputs.py --auto-at 3 --sign-stall 1.5      # 5초마다 신호가 1.5초씩 끊김(sign_detect 멈춤 흉내)
    python3 bench_inputs.py --no-joy --lane-steer -400        # 두 번째 차선 노드(남은 시험 노드 흉내)
    python3 bench_inputs.py --manual-at 3 --joy-lost-at 15    # 수동으로 스틱을 민 채 패드가 빠짐

보내는 것: /joy(30 Hz, joy_node처럼), /cmd_lane(Twist, linear.x 0.5), /light_stop·/cross_stop(Bool False).
"""
import argparse
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class Inputs(Node):
    def __init__(self, a):
        super().__init__('bench_inputs')
        self.a = a
        self.t0 = time.monotonic()
        self.pub_lane = None if a.no_lane else self.create_publisher(Twist, '/cmd_lane', 10)
        if not a.no_sign:
            self.pub_light = self.create_publisher(Bool, '/light_stop', 10)
            self.pub_cross = self.create_publisher(Bool, '/cross_stop', 10)
        self.pub_joy = None if a.no_joy else self.create_publisher(Joy, '/joy', 10)
        self.create_timer(1.0 / 30.0, self.on_fast)
        self.create_timer(0.1, self.on_sign)

    def t(self):
        return time.monotonic() - self.t0

    def on_fast(self):
        t = self.t()
        lane = Twist()
        lane.linear.x = self.a.lane_speed
        lane.angular.z = self.a.lane_steer
        if self.pub_lane is not None:
            self.pub_lane.publish(lane)
        if self.pub_joy is not None and not (0 <= self.a.joy_lost_at <= t):   # 패드가 빠지면 /joy가 멈춤
            j = Joy()
            j.axes = [0.0] * 8
            j.buttons = [0] * 12
            for btn, at in ((0, self.a.auto_at), (1, self.a.manual_at), (3, self.a.stop_at)):   # A 자동, B 수동, Y 정지
                if at >= 0 and at <= t < at + 0.2:
                    j.buttons[btn] = 1
            if 0 <= self.a.manual_at and self.a.manual_at + 1.0 <= t:
                j.axes[1] = self.a.stick                  # 왼쪽 스틱 위(axis_drive 1)
            self.pub_joy.publish(j)

    def on_sign(self):
        if self.a.no_sign:
            return
        t = self.t()
        if self.a.sign_stall > 0 and t >= self.a.stall_from and (t - self.a.stall_from) % self.a.stall_every < self.a.sign_stall:
            return                                   # sign_detect가 멈춘 동안
        self.pub_light.publish(Bool(data=False))
        self.pub_cross.publish(Bool(data=False))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seconds', type=float, default=60.0)
    ap.add_argument('--auto-at', type=float, default=-1.0, help='이 시각(초)에 A 버튼')
    ap.add_argument('--stop-at', type=float, default=-1.0, help='이 시각(초)에 Y 버튼')
    ap.add_argument('--manual-at', type=float, default=-1.0, help='이 시각(초)에 B 버튼, 1초 뒤부터 왼쪽 스틱을 --stick만큼 밂')
    ap.add_argument('--stick', type=float, default=0.5)
    ap.add_argument('--joy-lost-at', type=float, default=-1.0, help='이 시각(초)부터 /joy를 보내지 않음(패드 빠짐)')
    ap.add_argument('--lane-speed', type=float, default=0.5)
    ap.add_argument('--lane-steer', type=float, default=100.0)
    ap.add_argument('--no-joy', action='store_true')
    ap.add_argument('--no-lane', action='store_true')
    ap.add_argument('--no-sign', action='store_true')
    ap.add_argument('--sign-stall', type=float, default=0.0, help='신호가 끊기는 시간(초)')
    ap.add_argument('--stall-every', type=float, default=5.0)
    ap.add_argument('--stall-from', type=float, default=6.0)
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=['bench_inputs'] + ros_args)
    node = Inputs(a)
    end = time.monotonic() + a.seconds
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
