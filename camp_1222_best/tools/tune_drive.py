#!/usr/bin/env python3
# 자동 튜닝용 주행 한 번: AUTO 출발 신호(/joy A)를 보내고, 정해진 시간이 지나거나 차선을 오래 놓치면 STOP(/joy Y)을 보낸다.
# 사용: python3 tune_drive.py <최대초> [차선 놓침 허용초=2.5]   끝낼 때 종료코드 0=시간 다 채움, 3=차선 놓쳐 중단, 130=사람이 Ctrl+C
import sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

T = float(sys.argv[1]); LOST = float(sys.argv[2]) if len(sys.argv) > 2 else 2.5
rclpy.init(); n = Node('tune_drive'); pub = n.create_publisher(Joy, '/joy', 10)
det = {'v': True, 't': time.time()}
def on_det(m):
    if m.data != det['v']: det['t'] = time.time()
    det['v'] = m.data
n.create_subscription(Bool, '/lane_detected', on_det, 10)

def press(btn):
    for pr in (True, False):
        j = Joy(); j.header.stamp = n.get_clock().now().to_msg(); j.axes = [0.0] * 8
        j.buttons = [1 if (pr and i == btn) else 0 for i in range(12)]
        pub.publish(j); time.sleep(0.1)

code = 0
try:
    time.sleep(1.0)
    press(0)                      # A = 출발(AUTO)
    t0 = time.time(); det['t'] = t0
    while time.time() - t0 < T:
        rclpy.spin_once(n, timeout_sec=0.05)
        if not det['v'] and time.time() - det['t'] > LOST:
            print('차선을 %.1f초 넘게 놓침 -> 중단' % LOST); code = 3; break
except KeyboardInterrupt:
    code = 130
finally:
    for _ in range(3): press(3)   # Y = 정지
    print('정지 신호 보냄, 주행 %.1f초' % (time.time() - t0 if 't0' in dir() else 0))
sys.exit(code)
