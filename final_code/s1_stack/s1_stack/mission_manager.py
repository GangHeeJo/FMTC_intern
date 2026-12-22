#!/usr/bin/env python3
"""mission_manager: 지금 어떤 경기를 하는지 정하고 알리는 노드.

경기 규정(ver.4.1): 시간 측정 경기와 미션 경기(① 장애물 회피·횡단보도, ② 수직 주차)는 따로 진행하고,
미션 경기 사이에는 프로그램·파라미터를 고칠 수 없다. 그래서 한 프로그램 안에서 '어떤 미션인지'를
노트북 키(key_control)로 고르게 했다.

  mode 파라미터(launch의 mode:=)  time_trial | mission
  /mission_select (String, key_control)  'obstacle' | 'parking'   — 차가 자동(A)으로 달리는 중에는 무시
  /drive_mode     (UInt8,  cmd_mux)
  → /parking_enable (Bool, 2Hz)  주차 미션을 고른 동안 True: serial_sender가 초음파를 켜고, park_mission이 움직임
  → /mission_status (String, 1Hz) 화면 표시용 "mode=mission mission=parking drive=STOP"
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8

MODE_NAMES = {0: 'MANUAL', 1: 'AUTO', 2: 'STOP'}
MISSIONS = ('obstacle', 'parking')


def decide(mode, current, request, drive_mode):
    """고른 미션을 바꿀지 결정(순수 함수, 시험용). 반환 (새 미션, 알림 문구 또는 None)"""
    if request not in MISSIONS:
        return current, f"unknown mission '{request}' (use {'/'.join(MISSIONS)})"
    if mode != 'mission':
        return current, f"mode={mode}: mission select ignored"
    if drive_mode == 1:
        return current, 'car is in AUTO: stop first (any key), then select'
    if request == current:
        return current, None
    return request, f'mission -> {request}'


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('mode', 'mission')               # time_trial | mission
        self.declare_parameter('initial_mission', 'obstacle')   # obstacle | parking
        self.mode = str(self.get_parameter('mode').value)
        if self.mode not in ('time_trial', 'mission'):
            self.get_logger().error(f"unknown mode '{self.mode}', using time_trial")
            self.mode = 'time_trial'
        init = str(self.get_parameter('initial_mission').value)
        self.mission = init if init in MISSIONS else 'obstacle'
        self.drive_mode = None

        self.pub_enable = self.create_publisher(Bool, '/parking_enable', 10)
        self.pub_status = self.create_publisher(String, '/mission_status', 10)
        self.create_subscription(String, '/mission_select', self.on_select, 10)
        self.create_subscription(UInt8, '/drive_mode', self.on_mode, 10)
        self.create_timer(0.5, self.on_timer)
        self.n = 0
        self.get_logger().info(f'mode={self.mode}, mission={self.mission}')

    def parking_enabled(self):
        return self.mode == 'mission' and self.mission == 'parking'

    def on_select(self, msg: String):
        old = self.mission
        new, note = decide(self.mode, old, msg.data.strip().lower(), self.drive_mode)
        self.mission = new
        if note and new != old:
            self.get_logger().info(note)
        elif note:
            self.get_logger().warn(note)
        self.on_timer()      # 바뀐 값을 바로 알림

    def on_mode(self, msg: UInt8):
        self.drive_mode = int(msg.data)

    def status_text(self):
        drive = MODE_NAMES.get(self.drive_mode, '?')
        if self.mode == 'time_trial':
            return f'mode=time_trial drive={drive}'
        return f'mode=mission mission={self.mission} drive={drive}'

    def on_timer(self):
        self.pub_enable.publish(Bool(data=self.parking_enabled()))
        self.n += 1
        if self.n % 2 == 0:
            self.pub_status.publish(String(data=self.status_text()))


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C로 끌 때 오류 메시지 없이 끝냄
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
