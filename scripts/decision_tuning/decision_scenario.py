#!/usr/bin/env python3
"""decision_scenario: decision_auto에 정해진 순서대로 입력을 넣고 /cmd_auto를 기록한다(교재 15장).

차선(/cmd_lane), 장애물(/cmd_obs), 주차(/cmd_park), 신호(/light_stop, /light_green, /cross_stop),
정지선(/stop_line_y)을 시나리오의 시간표대로 실제 노드와 같은 빠르기로 보낸다. 받은 /cmd_auto마다
'누구의 명령이 나갔는지'를 값으로 알아내어 CSV로 남긴다. 모터 노드는 켜지 않으므로 차는 움직이지 않는다.

    python3 decision_scenario.py --list
    python3 decision_scenario.py priority --csv priority.csv     # decision_auto를 먼저 켜 둔다

입력마다 값이 달라 출력만 보고 출처를 안다: 차선 (1.0, 120), 장애물 (0.7, 1000), 주차 (0.3, -333).
속도 0이면 '정지'(STALE 또는 신호 정지, 노드 로그로 구별).
"""
import argparse
import csv
import time

LANE = (1.0, 120.0)
OBS = (0.7, 1000.0)
PARK = (0.3, -333.0)

# 시나리오: 길이(초)와 입력별 [시작, 끝) 구간. 신호 값은 (시작, 끝, 값)
SCENARIOS = {
    'priority': dict(
        length=10.0,
        note='경기 설정(front_1019)용: 차선 → +장애물 → 차선 → 차선 끊김 → +주차 → 차선',
        lane=[(1.0, 6.0), (7.5, 10.0)],
        obs=[(3.0, 5.0)],
        park=[(7.5, 9.0)],
        light_stop=[(0.0, 10.0, False)], light_green=[(0.0, 10.0, False)], cross_stop=[(0.0, 10.0, False)],
    ),
    'signals': dict(
        length=10.0,
        note='노드 기본값(정지선 모드 꺼짐)용: 빨간불 → +장애물 → 빨간불만 → 신호 끊김 → 초록',
        lane=[(0.0, 10.0)],
        obs=[(3.0, 5.0)],
        light_stop=[(1.0, 6.5, True), (8.5, 10.0, False)],
        light_green=[(0.0, 6.5, False), (8.5, 10.0, True)],
        cross_stop=[(0.0, 6.5, False), (8.5, 10.0, False)],
    ),
    'stopline': dict(
        length=10.0,
        note='경기 설정용: 정지선에 다가감(빨간불) → 서 있는 동안 장애물 명령 → 초록불',
        lane=[(0.0, 10.0)],
        obs=[(4.0, 6.0)],
        stop_line=[(1.0, 3.0, 'ramp')],
        light_stop=[(0.0, 7.0, True), (7.0, 10.0, False)],
        light_green=[(0.0, 7.0, False), (7.0, 10.0, True)],
        cross_stop=[(0.0, 10.0, False)],
    ),
}

RATES = {'lane': 30.0, 'obs': 10.0, 'park': 20.0, 'signal': 9.2, 'stop_line': 30.0, 'mode': 2.0}


def active(intervals, t):
    return any(a <= t < b for a, b, *_ in intervals)


def value_at(intervals, t):
    for a, b, v in intervals:
        if a <= t < b:
            return v
    return None


def source_of(lin, ang):
    for name, (l0, a0) in (('LANE', LANE), ('OBS', OBS), ('PARK', PARK)):
        if abs(lin - l0) < 1e-6 and abs(ang - a0) < 1e-6:
            return name
    if abs(lin) < 1e-9:
        return 'STOP'
    return '?'


def make_node(sc):
    """ROS 노드를 만든다(시나리오 표만 쓸 때는 ROS가 없어도 되도록 여기서 불러옴)"""
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32, UInt8

    class Scenario(Node):
        def __init__(self, sc):
            super().__init__('decision_scenario')
            self.sc = sc
            self.pub = {
                'lane': self.create_publisher(Twist, '/cmd_lane', 10),
                'obs': self.create_publisher(Twist, '/cmd_obs', 10),
                'park': self.create_publisher(Twist, '/cmd_park', 10),
                'light_stop': self.create_publisher(Bool, '/light_stop', 10),
                'light_green': self.create_publisher(Bool, '/light_green', 10),
                'cross_stop': self.create_publisher(Bool, '/cross_stop', 10),
                'stop_line': self.create_publisher(Float32, '/stop_line_y', 10),
                'mode': self.create_publisher(UInt8, '/drive_mode', 10),
            }
            self.rows = []
            self.cw = None
            self.create_subscription(Twist, '/cmd_auto', self.on_auto, 10)
            self.create_subscription(Bool, '/crosswalk_active', self.on_cw, 10)
            self.t0 = None
            self.next_t = {k: 0.0 for k in RATES}
            self.create_timer(0.002, self.tick)

        def now(self):
            return time.monotonic() - self.t0

        def due(self, key, t):
            if t >= self.next_t[key]:
                self.next_t[key] = t + 1.0 / RATES[key]
                return True
            return False

        @staticmethod
        def twist(v):
            m = Twist()
            m.linear.x, m.angular.z = v
            return m

        def tick(self):
            if self.t0 is None:
                self.t0 = time.monotonic()
            t = self.now()
            sc = self.sc
            if t > sc['length']:
                raise SystemExit
            for key, val in (('lane', LANE), ('obs', OBS), ('park', PARK)):
                if self.due(key, t) and active(sc.get(key, []), t):
                    self.pub[key].publish(self.twist(val))
            if self.due('signal', t):
                for key in ('light_stop', 'light_green', 'cross_stop'):
                    v = value_at(sc.get(key, []), t)
                    if v is not None:
                        self.pub[key].publish(Bool(data=bool(v)))
            if self.due('stop_line', t) and 'stop_line' in sc:
                seg = [s for s in sc['stop_line'] if s[0] <= t < s[1]]
                if seg:                                   # 'ramp': 화면 y 200 → 300으로 내려오다 사라짐
                    a, b, _ = seg[0]
                    y = 200.0 + 100.0 * (t - a) / (b - a)
                    self.pub['stop_line'].publish(Float32(data=y))
                else:
                    self.pub['stop_line'].publish(Float32(data=-1.0))
            if self.due('mode', t):
                self.pub['mode'].publish(UInt8(data=1))

        def on_auto(self, msg):
            if self.t0 is None:
                return
            lin, ang = float(msg.linear.x), float(msg.angular.z)
            self.rows.append((round(self.now(), 3), lin, ang, source_of(lin, ang), self.cw))

        def on_cw(self, msg):
            self.cw = bool(msg.data)

    return Scenario(sc)


def summarize(rows):
    """출처가 바뀐 시각만 뽑는다"""
    out, last = [], None
    for t, lin, ang, src, cw in rows:
        if src != last:
            out.append((t, src, lin, ang))
            last = src
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario', nargs='?', choices=sorted(SCENARIOS))
    ap.add_argument('--csv', help='받은 /cmd_auto를 모두 적을 CSV 파일')
    ap.add_argument('--list', action='store_true')
    a, ros_args = ap.parse_known_args()
    if a.list or not a.scenario:
        for k in sorted(SCENARIOS):
            print(f'{k:9s} {SCENARIOS[k]["note"]}')
        return
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=ros_args)
    node = make_node(SCENARIOS[a.scenario])
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass
    rows = node.rows
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    print(f'시나리오 {a.scenario}: /cmd_auto {len(rows)}개 받음')
    print('  시각(s) | 나간 명령 | 속도  | 조향')
    for t, src, lin, ang in summarize(rows):
        print(f'  {t:7.2f} | {src:9s} | {lin:4.2f} | {ang:6.0f}')
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'linear_x', 'angular_z', 'source', 'crosswalk_active'])
            w.writerows(rows)


if __name__ == '__main__':
    main()
