#!/usr/bin/env python3
"""key_control: 노트북 키로 출발·정지하고 미션을 고르는 노드(경기 규정: 리모콘 금지, 노트북 키로 출발·종료).

  실행: 터미널 하나에서  ros2 run s1_stack key_control   (launch로 켜면 키를 못 받으므로 꼭 따로)

  키 (멈춰 있을 때)
    Space 또는 Enter : 출발(자동 모드, 조이스틱 A와 같음)
    o                : 미션 = 장애물 회피·횡단보도      (mode:=mission일 때만)
    p                : 미션 = 수직 주차                  (mode:=mission일 때만)
    q                : 끝내기
  키 (달리는 중, 수동 모드, 모드를 아직 모를 때)
    아무 키나        : 정지(조이스틱 Y와 같음). 모드를 모르거나 수동일 때도 Space/Enter·o·p 말고는 정지

  동작: 조이스틱 버튼을 누른 것과 같은 /joy 메시지를 보낸다(비상 정지 스크립트 s1stop과 같은 방식).
  그래서 cmd_mux는 고칠 필요가 없고, 조이스틱이 꽂혀 있어도 둘 다 쓸 수 있다.
  Ctrl+C(SIGINT), 터미널 창 닫기(SIGHUP), kill(SIGTERM)로 끝날 때도 먼저 정지를 보낸다(교재 27장).
  그래서 rclpy의 신호 처리기는 끄고(rclpy는 Ctrl+C를 받으면 곧바로 ROS를 닫아 정지를 보낼 수 없게 됨) 직접 처리한다.
"""
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy
from std_msgs.msg import String, UInt8

MODE_AUTO = 1
MODE_STOP = 2
HELP = ("[Space/Enter] 출발   [o] 장애물·횡단보도   [p] 주차   [q] 끝내기   "
        "(달리는 중에는 아무 키나 = 정지)")


def key_action(key, drive_mode):
    """눌린 키 → 할 일(순수 함수, 시험용). 'start' | 'stop' | 'select:obstacle' | 'select:parking' | 'quit' | None"""
    if key in ('q', 'Q', '\x03'):            # q 또는 Ctrl+C
        return 'quit'
    if drive_mode == MODE_AUTO:
        return 'stop'                        # 달리는 중에는 어떤 키든 정지
    if key in (' ', '\r', '\n'):
        return 'start'
    if key in ('o', 'O'):
        return 'select:obstacle'
    if key in ('p', 'P'):
        return 'select:parking'
    if drive_mode != MODE_STOP:
        # 수동 모드(조이스틱으로 움직일 수 있음)이거나 모드를 아직 모를 때(cmd_mux는 모드가 바뀔 때만
        # /drive_mode를 보내므로, 달리는 중에 이 노드를 다시 켜면 모름)는 정지를 보낸다(교재 27장)
        return 'stop'
    return None


class KeyControl(Node):
    def __init__(self):
        super().__init__('key_control')
        self.declare_parameter('btn_auto', 0)       # cmd_mux와 같은 번호
        self.declare_parameter('btn_stop', 3)
        self.declare_parameter('n_buttons', 12)
        self.btn_auto = int(self.get_parameter('btn_auto').value)
        self.btn_stop = int(self.get_parameter('btn_stop').value)
        self.n_buttons = int(self.get_parameter('n_buttons').value)
        self.pub_joy = self.create_publisher(Joy, '/joy', 10)
        self.pub_sel = self.create_publisher(String, '/mission_select', 10)
        self.create_subscription(UInt8, '/drive_mode', self.on_mode, 10)
        self.create_subscription(String, '/mission_status', self.on_status, 10)
        self.create_subscription(String, '/park_state', self.on_park, 10)
        self.drive_mode = None
        self.status = ''
        self.park = ''
        self.shown = None

    def on_mode(self, m):
        self.drive_mode = int(m.data)

    def on_status(self, m):
        self.status = m.data

    def on_park(self, m):
        self.park = m.data

    def press(self, btn):
        """버튼 btn을 눌렀다 뗀 /joy 두 개(cmd_mux는 0→1로 바뀌는 순간만 봄)"""
        for pressed in (True, False):
            j = Joy()
            j.header.stamp = self.get_clock().now().to_msg()
            j.axes = [0.0] * 8
            j.buttons = [1 if (pressed and i == btn) else 0 for i in range(self.n_buttons)]
            self.pub_joy.publish(j)
            time.sleep(0.1)

    def do(self, action):
        if action == 'start':
            self.press(self.btn_auto)
            print('\r\n>>> 출발 (AUTO)', flush=True)
        elif action == 'stop':
            self.press(self.btn_stop)
            print('\r\n>>> 정지 (STOP)', flush=True)
        elif action and action.startswith('select:'):
            self.pub_sel.publish(String(data=action.split(':', 1)[1]))
        elif action is None:
            print('\r\n' + HELP, flush=True)

    def show(self):
        line = f"{self.status or 'mission_manager 기다리는 중'}" + (f'  park={self.park}' if self.park else '')
        if line != self.shown:
            print('\r' + line + ' ' * 10, end='', flush=True)
            self.shown = line


def read_key(timeout):
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    return os.read(sys.stdin.fileno(), 1).decode(errors='ignore') if r else None


def _hangup(signum, frame):
    """Ctrl+C·창 닫기·kill → KeyboardInterrupt로 바꿔, 아래 except에서 정지를 보내고 끝나게 함"""
    raise KeyboardInterrupt


def main():
    if not sys.stdin.isatty():
        print('key_control은 터미널에서 직접 실행해야 합니다: ros2 run s1_stack key_control')
        return
    for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, _hangup)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = KeyControl()
    old = termios.tcgetattr(sys.stdin)
    print(HELP, flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())     # Enter 없이 한 글자씩 읽음
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            node.show()
            k = read_key(0.03)
            if k is None:
                continue
            a = key_action(k, node.drive_mode)
            if a == 'quit':
                node.press(node.btn_stop)
                print('\r\n>>> 정지 후 끝냄', flush=True)
                break
            node.do(a)
    except KeyboardInterrupt:
        node.press(node.btn_stop)
    finally:
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        except (termios.error, OSError):      # 터미널이 이미 닫힘
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
