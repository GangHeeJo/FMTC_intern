#!/usr/bin/env python3
"""park_mission: 수직 주차 미션 노드. 판단은 park_logic.ParkFSM이 하고, 이 노드는 ROS와 이어 주기만 한다.

  /us/lf ... /us/rr (sensor_msgs/Range, serial_sender) ─┐
  /parking_enable   (Bool, mission_manager)             ─┼→ park_mission → /cmd_park (Twist) → decision_auto
  /drive_mode       (UInt8, cmd_mux)                     ─┘              → /park_state (String)

  - /parking_enable이 True인 동안만 /cmd_park를 20Hz로 보낸다(멈춰 있을 때도 0을 보내 decision_auto가
    차선 추종으로 넘어가지 않게). False면 아무것도 보내지 않는다(다른 경기에 영향 없음).
  - cmd_mux가 자동(A, /drive_mode = 1)이 되는 순간 주차를 처음부터 시작하고, 자동이 아니게 되면(정지·수동)
    처음 상태로 돌아간다. 다시 하려면 차를 출발 위치에 놓고 다시 출발 키를 누른다.
  - /cmd_park 형식: linear.x = 속도(0~1, 음수 후진, serial_sender가 × th_scale), angular.z = 조향 STN(+ 왼쪽)
"""
import math
from dataclasses import fields

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String, UInt8

from s1_stack.park_logic import SENSORS, ParkFSM, ParkParams

MODE_AUTO = 1   # cmd_mux.MODE_AUTO


class ParkMission(Node):
    def __init__(self):
        super().__init__('park_mission')
        # ParkParams의 모든 값을 같은 이름의 ROS 파라미터로 받는다(기본값도 같음)
        defaults = ParkParams()
        for f in fields(ParkParams):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        self.declare_parameter('enable_timeout_s', 1.5)   # /parking_enable이 이만큼 끊기면 꺼진 것으로 봄
        self.declare_parameter('rate_hz', 20.0)

        vals = {}
        for f in fields(ParkParams):
            v = self.get_parameter(f.name).value
            vals[f.name] = list(v) if not isinstance(v, (str, bool, int, float)) else v   # 배열 파라미터 → list
        self.params = ParkParams.from_dict(vals)
        self.fsm = ParkFSM(self.params)
        self.enable_timeout = float(self.get_parameter('enable_timeout_s').value)

        self.enabled = False
        self.last_enable_t = None
        self.drive_mode = None
        self.running = False
        self.log_n = 0
        self.last_state = None
        self.us = {}            # 이름 → (stamp ns, 값 m 또는 None)
        self.last_line_ns = None

        self.pub_cmd = self.create_publisher(Twist, '/cmd_park', 10)
        self.pub_state = self.create_publisher(String, '/park_state', 10)
        self.create_subscription(Bool, '/parking_enable', self.on_enable, 10)
        self.create_subscription(UInt8, '/drive_mode', self.on_mode, 10)
        for name in SENSORS:
            self.create_subscription(Range, f'/us/{name}', lambda m, n=name: self.on_range(n, m), 10)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.on_timer)

        p = self.params
        self.get_logger().info(
            f"park_mission ready: v_park={p.v_park} m/s, R={p.turning_radius} m, "
            f"turn {self.fsm.turn_time(False):.1f}/{self.fsm.turn_time(True):.1f} s (rev/fwd), "
            f"park_speed={p.park_speed}")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ---------------- 입력
    def on_enable(self, msg: Bool):
        self.enabled = bool(msg.data)
        self.last_enable_t = self.now()

    def on_mode(self, msg: UInt8):
        self.drive_mode = int(msg.data)

    def on_range(self, name, msg: Range):
        r = msg.range
        v = float(r) if (math.isfinite(r) and msg.min_range <= r <= msg.max_range) else None
        ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.us[name] = (ns, v)
        # serial_sender는 한 줄의 6개를 같은 시각으로 보냄 → 6개가 다 모이면 한 번에 넘김
        stamps = {self.us[n][0] for n in SENSORS if n in self.us}
        if len(self.us) == len(SENSORS) and len(stamps) == 1 and ns != self.last_line_ns:
            self.last_line_ns = ns
            if self.running:
                self.fsm.on_ranges(self.now(), {n: self.us[n][1] for n in SENSORS})

    # ---------------- 20Hz
    def on_timer(self):
        t = self.now()
        enabled = self.enabled and self.last_enable_t is not None and t - self.last_enable_t < self.enable_timeout
        if not enabled:
            if self.running:
                self.get_logger().warn('parking disabled -> reset')
            self.running = False
            self.fsm.reset()
            return

        auto = self.drive_mode == MODE_AUTO
        if auto and not self.running:
            self.fsm.start(t)
            self.running = True
            self.log_n = 0
            self.get_logger().warn('AUTO -> parking start')
        elif not auto and self.running:
            self.running = False
            self.fsm.reset()
            self.get_logger().warn('not AUTO -> parking reset (put the car back at the start to retry)')

        if self.running:
            speed, stn = self.fsm.step(t)
        else:
            speed, stn = 0.0, self.params.stn_trim
        cmd = Twist()
        cmd.linear.x = float(speed)
        cmd.angular.z = float(stn)
        self.pub_cmd.publish(cmd)

        # 상태 기계가 남긴 기록을 화면에
        while self.log_n < len(self.fsm.log):
            lt, msg = self.fsm.log[self.log_n]
            self.get_logger().info(f'[park] {msg}')
            self.log_n += 1
        if self.fsm.state != self.last_state or int(t * 2) != int((t - 0.05) * 2):
            self.pub_state.publish(String(data=self.fsm.state))
            self.last_state = self.fsm.state


def main():
    rclpy.init()
    node = ParkMission()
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
