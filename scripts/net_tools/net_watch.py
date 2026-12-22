#!/usr/bin/env python3
"""net_watch: 켜져 있는 steer_net이 지금 무엇을 내는지 0.5초마다 한 줄로 보여 준다(읽기만 한다).

    python3 net_watch.py

정지(Y)나 수동(B) 모드에서 차를 손으로 밀거나 조이스틱으로 몰며 본다. steer_net은 모드와 상관없이 계산하므로
출발시키기 전에 '왼쪽 커브에서 왼쪽, 직선에서 가운데'가 나오는지 확인할 수 있다. Ctrl+C로 끝내면 합계를 보여 준다.

    P 왼 0.02 가운데 0.97 오른 0.01 | 모델 +0 보정 +2 → 조향 +2 | 차선 x 531 각 1.15 | 21 ms | 영상 29.8장/초 | 정지

'차선 x·각'은 오른쪽 차선이 화면 y = 300에서 지나는 x(픽셀)와 화면 가로줄과 이루는 각(rad)이다. 2024년 코드의 기준은
차가 차로 가운데일 때 x 550, 각 1.11이다. 카메라를 달 때 직선 구간 차로 가운데에 차를 세우고 이 값이 기준 근처인지 본다.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt8

MODE_NAMES = {0: '수동', 1: '자동', 2: '정지'}
CLASS_KO = ('왼쪽', '가운데', '오른쪽')


class NetWatch(Node):
    def __init__(self):
        super().__init__('net_watch')
        self.last = None            # 가장 새 /steer_net/state
        self.count = 0              # 지난 줄 뒤로 받은 개수
        self.total = [0, 0, 0]      # 분류별 누적
        self.slowest = 0.0
        self.mode = None
        self.create_subscription(Float32MultiArray, '/steer_net/state', self.on_state, 10)
        self.create_subscription(UInt8, '/drive_mode', self.on_mode, 10)
        self.period = 0.5
        self.create_timer(self.period, self.on_timer)

    def on_state(self, msg):
        d = list(msg.data)
        if len(d) != 9:
            return
        self.last = d
        self.count += 1
        self.total[max(range(3), key=lambda k: d[k])] += 1
        self.slowest = max(self.slowest, d[6])

    def on_mode(self, msg):
        self.mode = int(msg.data)

    def line(self):
        if self.last is None or self.count == 0:
            return '(steer_net의 출력이 없음: 노드가 꺼졌거나 카메라 영상이 오지 않음)'
        p_left, p_mid, p_right, net, corr, steer, ms, lane_x, lane_angle = self.last
        lane = f'차선 x {lane_x:.0f} 각 {lane_angle:.2f}' if lane_x >= 0 else '차선 못 찾음'
        return (f'P 왼 {p_left:.2f} 가운데 {p_mid:.2f} 오른 {p_right:.2f} | 모델 {net:+.0f} 보정 {corr:+.0f} → 조향 {steer:+.0f} | '
                f'{lane} | {ms:.0f} ms | 영상 {self.count / self.period:.1f}장/초 | {MODE_NAMES.get(self.mode, "모드 모름")}')

    def on_timer(self):
        print(self.line(), flush=True)
        self.count = 0

    def summary(self):
        n = sum(self.total)
        if n == 0:
            return '받은 것 없음'
        parts = ', '.join(f'{CLASS_KO[k]} {self.total[k]}장({100.0 * self.total[k] / n:.0f} %)' for k in range(3))
        return f'합계 {n}장: {parts}. 모델 계산이 가장 길었던 것 {self.slowest:.0f} ms'


def main():
    rclpy.init()
    node = NetWatch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(node.summary())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
