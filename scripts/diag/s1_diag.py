#!/usr/bin/env python3
"""s1_diag: 차가 안 움직이거나 가다 서다 할 때, 명령이 바퀴까지 가는 길을 앞에서부터 점검한다(교재 25장).

    python3 s1_diag.py                    # 5초 동안 듣고 보고서
    python3 s1_diag.py --seconds 10 --no-dev
    python3 s1_diag.py --mission          # 미션 경기: /scan도 사슬에 넣음

바꾸는 것은 없다(읽기만). 결과 줄 머리: OK = 정상, !! = 고장(또는 설계대로 멈춘 상태), ?? = 확인 못 함, -- = 참고.
토픽마다 '가장 긴 간격'을 받는 노드의 허용 시간과 비교한다. 빠르기(Hz)가 충분해도 간격 한 번이 길면 받는 쪽은 멈춘다.
"""
import argparse
import json
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool, UInt8

DEVICES = ('/dev/arduino_mega', '/dev/cam_lane', '/dev/cam_front', '/dev/rplidar', '/dev/input/js0')
# 반드시 하나씩 있어야 하는 노드(시간 측정 경기 기준)
NODES = ('joy_to_twist', 'cmd_mux', 'decision_auto', 'serial_sender', 'lane_masking_node')
# (토픽, 형식, 받는 노드, 허용 간격 s, 근거) — 명령이 바퀴로 가는 순서. 허용 간격 None = 간격은 참고만
CHAIN = (
    ('/joy', Joy, 'cmd_mux·joy_to_twist', 1.0, 'joy_node는 평소 30 Hz'),
    ('/cmd_manual', Twist, 'cmd_mux', 0.5, 'manual_timeout_s'),
    ('/cmd_lane', Twist, 'decision_auto', 0.5, 'lane_timeout_s'),
    ('/light_stop', Bool, 'decision_auto', 1.0, 'signal_timeout_s'),
    ('/cross_stop', Bool, 'decision_auto', 1.0, 'signal_timeout_s'),
    ('/cmd_auto', Twist, 'cmd_mux', 0.3, 'auto_timeout_s'),
    ('/cmd_out', Twist, 'serial_sender→아두이노', 2.0, '아두이노 끊김 정지 2초'),
)
SCAN = ('/scan', LaserScan, 'obs_evade', 0.5, '참고(라이다 약 10 Hz)')
SINGLE_PUB = ('/cmd_lane', '/cmd_auto', '/cmd_out')   # 둘이 보내면 명령이 섞인다
MODE_NAME = {0: '수동(B)', 1: '자동(A)', 2: '정지(Y)'}
HINT = {
    '/joy': '패드 전원·USB(/dev/input/js0), joy_node. 수동 모드라면 joy_to_twist가 마지막 스틱 값을 계속 보내므로 곧바로 Y(또는 노트북 키)',
    '/cmd_lane': '차선 노드·차선 카메라(/cam_lane/image_raw 이름, 해상도, 밝기) — 25.6절 표',
    '/light_stop': 'sign_detect·전방 카메라, CPU(taskset) — 신호 없이 시험이면 require_signals:=false',
    '/cross_stop': 'sign_detect·전방 카메라, CPU(taskset)',
    '/cmd_auto': 'decision_auto가 꺼졌거나 멈춤. cmd_mux는 0.3초 뒤 자동 → 수동으로 바꾼다',
    '/cmd_out': 'cmd_mux. 정지 모드에서는 1초 뒤 보내지 않는 것이 정상(아두이노가 2초 뒤 정지)',
    'CPU·노트북': 'top으로 CPU를 많이 쓰는 프로세스, apt·snapd, 절전 설정(25.6절 표 ①)',
}


def value_of(p):
    return {1: p.bool_value, 2: p.integer_value, 3: p.double_value, 4: p.string_value}.get(p.type)


class Listener(Node):
    def __init__(self, chain):
        super().__init__('s1_diag')
        self.stamps = {t: [] for t, *_ in chain}
        self.last = {}
        self.mode_seen = []
        for topic, typ, *_ in chain:
            qos = qos_profile_sensor_data if typ is LaserScan else 10
            self.create_subscription(typ, topic, lambda m, t=topic: self.on_msg(t, m), qos)
        self.create_subscription(UInt8, '/drive_mode', lambda m: self.mode_seen.append(int(m.data)), 10)
        self.calib = []
        self.create_subscription(Bool, '/arduino/calib_ok', lambda m: self.calib.append(bool(m.data)), 10)

    def on_msg(self, topic, msg):
        self.stamps[topic].append(time.monotonic())
        self.last[topic] = msg

    def get_param(self, node, name, timeout=1.5):
        cli = self.create_client(GetParameters, f'/{node}/get_parameters')
        if not cli.wait_for_service(timeout_sec=timeout):
            return '??'
        fut = cli.call_async(GetParameters.Request(names=[name]))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done() or not fut.result().values:
            return '??'
        return value_of(fut.result().values[0])


def gaps(stamps, t0, t1):
    """받은 시각 목록 → (개수, 빠르기 Hz, 가장 긴 간격 s). 처음 받기 전과 마지막 뒤의 빈 시간도 간격에 넣는다"""
    if not stamps:
        return 0, 0.0, t1 - t0
    edges = [t0] + stamps + [t1]
    return len(stamps), len(stamps) / (t1 - t0), max(b - a for a, b in zip(edges, edges[1:]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seconds', type=float, default=5.0, help='토픽을 듣는 시간')
    ap.add_argument('--no-dev', action='store_true', help='장치 파일 점검을 건너뜀(시뮬레이터로 연습할 때)')
    ap.add_argument('--mission', action='store_true', help='미션 경기: /scan과 obs_evade·sign_detect도 봄')
    ap.add_argument('--nodes', nargs='+', help='있어야 할 노드 목록을 바꿈(시뮬레이터로 연습할 때)')
    ap.add_argument('--dump', help='토픽별 받은 시각(측정 시작 기준 s)을 이 json 파일로 저장')
    a = ap.parse_args()
    chain = CHAIN + ((SCAN,) if a.mission else ())
    nodes_need = NODES + (('obs_evade', 'sign_detect', 'sllidar_node') if a.mission else ())
    if a.nodes:
        nodes_need = tuple(a.nodes)
    bad = []                                     # 사슬 순서대로 고장 난 곳

    print('[1] 장치 파일(udev 이름)')
    if a.no_dev:
        print('  -- 건너뜀(--no-dev)')
    else:
        for d in DEVICES:
            if os.path.exists(d):
                print(f'  OK {d} -> {os.path.realpath(d)}')
            else:
                print(f'  !! {d} 없음 — 선·허브·전원, journalctl -k의 "disabled by hub", udev 규칙')
                bad.append(d)

    rclpy.init()
    node = Listener(chain)
    # 서로 찾는 시간: 보내는 노드가 있는 토픽은 하나라도 받을 때까지(최대 6초). 안 기다리면 늦게 찾은
    # 토픽의 '처음 받기 전 빈 시간'이 간격으로 잡혀 끊긴 것처럼 보인다
    t_end = time.monotonic() + 6.0
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
        waiting = [t for t, *_ in chain if node.count_publishers(t) > 0 and not node.stamps[t]]
        if time.monotonic() > t_end - 4.5 and not waiting:
            break
    t_end = time.monotonic() + 2.0               # 찾은 뒤에도 잠깐 흔들리므로 2초 더 듣고 버림
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)

    for st in node.stamps.values():              # 여기부터 잰다(노드 목록도 그동안 다 모임)
        st.clear()
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    t1 = time.monotonic()
    if a.dump:
        with open(a.dump, 'w') as f:
            json.dump({t: [round(x - t0, 4) for x in v] for t, v in node.stamps.items()}, f)

    print('[2] 노드')
    names = [n for n, ns in node.get_node_names_and_namespaces() if n != 's1_diag']
    for n in nodes_need:
        k = names.count(n)
        if k == 1:
            print(f'  OK {n}')
        elif k == 0:
            print(f'  !! {n} 없음')
            bad.append(n)
        else:
            print(f'  !! {n} {k}개 — 같은 노드가 둘 이상(남은 시험 노드). PID로 하나만 남김')
            bad.append(n)
    for n in sorted(set(names) - set(nodes_need)):
        k = names.count(n)
        print(f'  -- {n}' + (f' {k}개 !!' if k > 1 else ''))
        if k > 1:
            bad.append(n)

    print('[3] 설정')
    for nd, p in (('serial_sender', 'port'), ('serial_sender', 'th_scale'), ('decision_auto', 'require_signals'),
                  ('decision_auto', 'stop_line_mode'), ('decision_auto', 'lane_timeout_s')):
        print(f'  -- {nd}.{p} = {node.get_param(nd, p)}')

    print(f'[4] 명령 사슬({a.seconds:.0f}초 동안 받은 것)')
    print('     토픽          보내는 노드              개수   Hz    가장 긴 간격 / 허용')
    for topic, _typ, to, limit, why in chain:
        pubs = [i.node_name for i in node.get_publishers_info_by_topic(topic)]
        n, hz, gmax = gaps(node.stamps[topic], t0, t1)
        who = ','.join(sorted(pubs)) or '(없음)'
        mark = 'OK'
        note = ''
        if not pubs:
            mark, note = '!!', '보내는 노드 없음'
        elif topic in SINGLE_PUB and len(pubs) > 1:
            mark, note = '!!', '보내는 노드가 둘 이상'
        elif topic == '/joy' and gmax >= limit:
            mark, note = '!!', '패드 입력 끊김(키 조작만 쓰면 정상)'
        elif limit is not None and gmax >= limit:
            mark, note = '!!', f'{to}가 멈춤({why})'
        lim = f'{limit:.1f} s' if limit is not None else '  -  '
        print(f'  {mark} {topic:13s} {who[:22]:22s} {n:5d} {hz:5.1f}  {gmax:5.2f} s / {lim}  {note}')
        if mark == '!!':
            bad.append(topic)

    together = [t for t, _typ, *_r in chain
                if len(node.stamps[t]) / (t1 - t0) >= 2.0 and gaps(node.stamps[t], t0, t1)[2] >= 1.0]
    if len(together) >= 3:
        print(f'  !! 평소 빠른 토픽 {len(together)}개가 함께 1초 넘게 끊김({", ".join(together)})'
              ' — 보내는 노드보다 노트북(CPU, 절전, 자동 업데이트)을 먼저 본다')
        bad.insert(0, 'CPU·노트북')
    print('[5] 모드와 마지막 명령')
    if node.mode_seen:
        print('  -- /drive_mode: ' + ' → '.join(MODE_NAME.get(m, str(m)) for m in node.mode_seen))
    else:
        print('  -- /drive_mode: 듣는 동안 바뀌지 않음(cmd_mux는 바뀔 때만 보냄)')
    for topic in ('/cmd_auto', '/cmd_out'):
        m = node.last.get(topic)
        if m is not None:
            print(f'  -- {topic} 마지막: linear.x {m.linear.x:+.2f}, angular.z {m.angular.z:+.0f}')
        else:
            print(f'  -- {topic} 마지막: 받은 것 없음')

    if node.calib:
        print('  !! /arduino/calib_ok: ' + ', '.join(map(str, node.calib))
              + ' — 듣는 동안 아두이노가 다시 켜져 조향 보정을 함(USB 끊김·리셋). False면 조향 보정 실패(가변저항 A4)')
        bad.append('/arduino/calib_ok')
    print('[6] 판정')
    if not bad:
        print('  OK 사슬이 끝까지 이어짐. 차가 안 움직이면 아두이노 LED, 전원·모터 드라이버(25.6절 표)')
    else:
        first = bad[0]
        print(f'  !! 처음 끊긴 곳: {first}')
        if first in HINT:
            print(f'     볼 곳: {HINT[first]}')
        if len(bad) > 1:
            print('     그 뒤: ' + ', '.join(bad[1:]) + ' (앞을 고치면 함께 풀리는지 다시 잰다)')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
