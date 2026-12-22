#!/usr/bin/env python3
"""match_check: 경기 직전 점검(교재 21장). 노드·설정·토픽이 고른 경기에 맞는지 한 번에 본다.

    python3 match_check.py --mode time_trial
    python3 match_check.py --mode mission --mission obstacle      # 다음 경기가 장애물·횡단보도
    python3 match_check.py --mode mission --mission parking

모든 노드와 key_control을 켜고 차를 출발 자리에 세운 뒤(정지 모드) 실행한다. 바꾸는 것은 없다(읽기만).
결과 줄 머리: OK = 맞음, !! = 고쳐야 함, ?? = 확인 못 함(노드가 없거나 응답 없음)
"""
import argparse
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, String

# 경기마다 켜져 있어야 하는 노드 / 꺼져 있어야 하는 노드
COMMON = ('cmd_mux', 'decision_auto', 'mission_manager', 'park_mission', 'serial_sender',
          'joy_to_twist', 'lane_masking_node', 'key_control')
NEED = {'time_trial': COMMON, 'mission': COMMON + ('obs_evade', 'sign_detect', 'sllidar_node')}
AVOID = {'time_trial': ('obs_evade', 'sign_detect'), 'mission': ()}
# (노드, 파라미터) → 경기별 기대값. None이면 값만 보여 줌
PARAMS = {
    ('mission_manager', 'mode'): {'time_trial': 'time_trial', 'mission': 'mission'},
    ('decision_auto', 'require_signals'): {'time_trial': False, 'mission': None},
    ('decision_auto', 'stop_line_mode'): {'time_trial': False, 'mission': True},
    ('serial_sender', 'th_scale'): {'time_trial': None, 'mission': None},
    ('cmd_mux', 'btn_auto'): {'time_trial': None, 'mission': None},
    ('cmd_mux', 'btn_stop'): {'time_trial': None, 'mission': None},
    ('key_control', 'btn_auto'): {'time_trial': None, 'mission': None},
    ('key_control', 'btn_stop'): {'time_trial': None, 'mission': None},
}
# 토픽, 형식, 경기별 최소 빠르기(Hz). 0이면 보기만
RATES = (
    ('/cmd_lane', Twist, {'time_trial': 20, 'mission': 20}),
    ('/cmd_auto', Twist, {'time_trial': 8, 'mission': 8}),
    ('/cam_lane/image_raw', Image, {'time_trial': 20, 'mission': 20}),
    ('/scan', LaserScan, {'time_trial': 0, 'mission': 8}),
    ('/light_stop', Bool, {'time_trial': 0, 'mission': 5}),
)


def value_of(p):
    """rcl_interfaces/ParameterValue → 파이썬 값"""
    return {1: p.bool_value, 2: p.integer_value, 3: p.double_value, 4: p.string_value}.get(p.type)


class Checker(Node):
    def __init__(self):
        super().__init__('match_check')
        self.count = {t: 0 for t, _, _ in RATES}
        for topic, typ, _ in RATES:
            qos = qos_profile_sensor_data if typ in (Image, LaserScan) else 10
            self.create_subscription(typ, topic, lambda m, t=topic: self.count.__setitem__(t, self.count[t] + 1), qos)
        self.status = None
        self.parking = None
        self.create_subscription(String, '/mission_status', lambda m: setattr(self, 'status', m.data), 10)
        self.create_subscription(Bool, '/parking_enable', lambda m: setattr(self, 'parking', m.data), 10)

    def get_param(self, node, name, timeout=2.0):
        cli = self.create_client(GetParameters, f'/{node}/get_parameters')
        if not cli.wait_for_service(timeout_sec=timeout):
            return '??'
        fut = cli.call_async(GetParameters.Request(names=[name]))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done() or not fut.result().values:
            return '??'
        return value_of(fut.result().values[0])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=('time_trial', 'mission'), required=True)
    ap.add_argument('--mission', choices=('obstacle', 'parking'), default='obstacle')
    ap.add_argument('--seconds', type=float, default=3.0, help='토픽 빠르기를 재는 시간')
    a = ap.parse_args()
    rclpy.init()
    n = Checker()
    bad = 0

    def line(mark, text):
        nonlocal bad
        bad += mark == '!!'
        print(f'  {mark} {text}')

    # 다른 노드를 알아보는 데 시간이 걸린다: 목록이 1.5초 동안 그대로일 때까지(최대 6초) 기다림
    names, since, t_start = [], time.time(), time.time()
    while time.time() - t_start < 6.0 and time.time() - since < 1.5:
        rclpy.spin_once(n, timeout_sec=0.1)
        now_names = sorted(nm for nm, _ns in n.get_node_names_and_namespaces())
        if now_names != names:
            names, since = now_names, time.time()
    print(f'[노드] 경기 = {a.mode}')
    for want in NEED[a.mode]:
        k = names.count(want)
        if k == 1:
            line('OK', want)
        elif k == 0:
            line('!!', f'{want} 없음')
        else:
            line('!!', f'{want} {k}개 — 같은 노드가 두 번 켜짐(앞의 것을 끔)')
    for avoid in AVOID[a.mode]:
        if avoid in names:
            line('!!', f'{avoid} 켜져 있음 — 이 경기에서는 끔')

    print('[설정]')
    got = {}
    for (node, pname), expect in PARAMS.items():
        v = n.get_param(node, pname) if node in names else '??'
        got[(node, pname)] = v
        e = expect[a.mode]
        if v == '??':
            line('??', f'{node}.{pname} 읽지 못함')
        elif e is None or v == e:
            line('OK', f'{node}.{pname} = {v}')
        else:
            line('!!', f'{node}.{pname} = {v} (이 경기는 {e})')
    for b in ('btn_auto', 'btn_stop'):
        x, y = got[('cmd_mux', b)], got[('key_control', b)]
        if '??' not in (x, y) and x != y:
            line('!!', f'{b}: cmd_mux {x} ≠ key_control {y} — 키가 다른 버튼을 누름')

    print(f'[토픽] {a.seconds:.0f}초 동안 셈')
    for k in n.count:                               # 앞에서 기다리는 동안 센 것은 버림
        n.count[k] = 0
    t0 = time.time()
    while time.time() - t0 < a.seconds:
        rclpy.spin_once(n, timeout_sec=0.05)
    for topic, _typ, need in RATES:
        hz = n.count[topic] / a.seconds
        lim = need[a.mode]
        if lim == 0:
            if hz > 0:
                line('OK', f'{topic} {hz:.1f} Hz')
        elif hz >= lim:
            line('OK', f'{topic} {hz:.1f} Hz')
        else:
            line('!!', f'{topic} {hz:.1f} Hz (최소 {lim})')

    print('[상태]')
    if n.status is None:
        line('!!', '/mission_status 없음(mission_manager)')
    else:
        st = dict(kv.split('=', 1) for kv in n.status.split() if '=' in kv)
        drive = st.get('drive')
        if drive == 'STOP':
            line('OK', f'정지 모드 ({n.status})')
        elif drive == '?':
            line('??', f'모드를 아직 모름 — cmd_mux는 모드가 바뀔 때만 알린다. 바퀴를 띄운 채 출발·정지를 '
                       f'한 번 해 보면 알게 됨 ({n.status})')
        else:
            line('!!', f'정지 모드가 아님 ({n.status}) — 출발 전에는 정지 모드')
        if a.mode == 'mission':
            if 'mission' not in st:
                line('!!', f'고른 미션 없음 — mission_manager가 미션 경기 모드가 아님 ({n.status})')
            elif st.get('mission') == a.mission:
                line('OK', f'고른 미션 = {a.mission}')
            else:
                line('!!', f"고른 미션 = {st.get('mission')} (다음 경기는 {a.mission}: key_control에서 "
                           f"{'o' if a.mission == 'obstacle' else 'p'})")
    want_park = a.mode == 'mission' and a.mission == 'parking'
    if n.parking is None:
        line('??', '/parking_enable 받지 못함')
    elif n.parking != want_park:
        line('!!', f'/parking_enable = {n.parking} (이 경기는 {want_park})')
    else:
        line('OK', f'/parking_enable = {n.parking}')
    print('결과:', '모두 맞음' if bad == 0 else f'고칠 것 {bad}개')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
