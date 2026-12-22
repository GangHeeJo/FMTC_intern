#!/usr/bin/env python3
"""mode_timeline: 경기 bag에서 출발·정지 조작과 차의 반응을 시간 순서로 보여 준다(교재 21장).

    python3 mode_timeline.py ~/bags/bag_full_1412
    python3 mode_timeline.py ~/bags/bag_full_1412 --btn 0 1 3      # cmd_mux의 btn_auto, btn_manual, btn_stop

보여 주는 것(녹화할 토픽: /joy /drive_mode /cmd_out /mission_select /parking_enable /mission_status /rosout):
  · /joy 버튼이 눌린 순간(A 자동, B 수동, Y 정지). key_control·s1stop·조이스틱 모두 같은 /joy로 들어온다
  · /drive_mode가 바뀐 순간과, 누른 뒤 몇 초 만에 바뀌었는지
  · 자동이 된 뒤 바퀴 명령(/cmd_out linear.x)이 처음 0이 아니게 된 순간(= 실제로 움직이기 시작)
  · /cmd_out이 0.3초 넘게 끊긴 순간(정지 모드 1초 뒤부터 cmd_mux는 아무것도 안 보냄 → 아두이노 시간 초과로 정지)
  · 미션 고르기(/mission_select), /parking_enable 변화, mission_manager·cmd_mux 로그
마지막에 '누름 → 모드 → 움직임' 지연 표를 낸다. 시각은 bag 첫 메시지부터 잰 초.
"""
import argparse
import os
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'bag_tools'))
from bag_events import LEVELS, MODE_NAMES, open_bag   # noqa: E402

LOG_NODES = ('mission_manager', 'cmd_mux', 'key_control', 'park_mission')


def read(cur, topics, t0):
    """bag의 모든 메시지를 (초, 토픽, 메시지)로. 관심 없는 토픽은 건너뜀"""
    want = {'/joy', '/drive_mode', '/cmd_out', '/mission_select', '/parking_enable', '/mission_status', '/rosout'}
    types = {tid: get_message(typ) for tid, (name, typ) in topics.items() if name in want}
    names = {tid: topics[tid][0] for tid in types}
    for tid, ts, data in cur.execute('select topic_id, timestamp, data from messages order by timestamp'):
        if tid in types:
            yield (ts - t0) / 1e9, names[tid], deserialize_message(data, types[tid])


def timeline(msgs, btn_auto, btn_manual, btn_stop):
    """사건 목록 [(초, 글)]과 지연 표 [(누른 시각, 버튼, 모드 바뀐 시각, 움직인 시각)]"""
    label = {btn_auto: 'A(자동)', btn_manual: 'B(수동)', btn_stop: 'Y(정지)'}
    ev, presses = [], []
    prev_buttons, mode, parking, status = [], None, None, None
    waiting_move = None          # 자동이 된 뒤 첫 움직임을 기다리는 지연 표 줄
    last_out, silent = None, False
    orphan = None                # 누름과 짝이 없는 모드 변화 (시각, 모드)
    for t, topic, m in msgs:
        if topic == '/joy':
            b = list(m.buttons)
            if len(prev_buttons) != len(b):
                prev_buttons = [0] * len(b)
            for i in (btn_stop, btn_manual, btn_auto):
                if 0 <= i < len(b) and b[i] == 1 and prev_buttons[i] == 0:
                    ev.append((t, f'/joy  {label[i]} 누름'))
                    presses.append([t, label[i], None, None])
                    # 녹화기는 토픽마다 따로 받으므로, 모드 변화가 누름보다 아주 조금 먼저 적힐 수 있다
                    if orphan is not None and t - orphan[0] < 0.1:
                        presses[-1][2] = orphan[0]
                        if orphan[1] == 1:
                            waiting_move = presses[-1]
                    orphan = None
                    break                # cmd_mux처럼 한 메시지에서 하나만(정지가 먼저)
            prev_buttons = b
        elif topic == '/drive_mode':
            if m.data != mode:
                ago = ''
                if presses and presses[-1][2] is None and t - presses[-1][0] < 1.0:
                    presses[-1][2] = t
                    ago = f'  (누른 뒤 {t - presses[-1][0]:.2f} s)'
                    waiting_move = presses[-1] if m.data == 1 else None
                else:
                    orphan = (t, m.data)     # 누름 없이 바뀜(시간 초과로 수동 전환 등) 또는 누름이 곧 적힘
                    waiting_move = None
                ev.append((t, f'/drive_mode = {MODE_NAMES.get(m.data, m.data)}{ago}'))
                mode = m.data
        elif topic == '/cmd_out':
            if silent:
                ev.append((t, f'/cmd_out 다시 옴({t - last_out:.2f} s 끊긴 뒤)'))
                silent = False
            last_out = t
            if waiting_move is not None and abs(m.linear.x) > 1e-6:
                waiting_move[3] = t
                ev.append((t, f'움직이기 시작: /cmd_out linear.x {m.linear.x:.2f}, angular.z {m.angular.z:.0f}'
                              f'  (누른 뒤 {t - waiting_move[0]:.2f} s)'))
                waiting_move = None
        elif topic == '/mission_select':
            ev.append((t, f"/mission_select '{m.data}'"))
        elif topic == '/parking_enable':
            if m.data != parking:
                ev.append((t, f'/parking_enable = {m.data}'))
                parking = m.data
        elif topic == '/mission_status':
            if m.data != status:
                ev.append((t, f'/mission_status "{m.data}"'))
                status = m.data
        elif topic == '/rosout':
            if m.name in LOG_NODES:
                ev.append((t, f'[{LEVELS.get(m.level, m.level)}] {m.name}: {m.msg}'))
        # 명령이 끊기기 시작한 것은 다음 메시지가 올 때가 아니라 끊긴 시점에 적는다
        if last_out is not None and not silent and t - last_out > 0.3:
            ev.append((last_out, '/cmd_out 끊김 시작(마지막 메시지)'))
            silent = True
    ev.sort(key=lambda e: e[0])
    return ev, presses


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--btn', nargs=3, type=int, default=[0, 1, 3], metavar=('AUTO', 'MANUAL', 'STOP'))
    a = ap.parse_args()
    cur, topics, t0 = open_bag(a.bag)
    ev, presses = timeline(read(cur, topics, t0), *a.btn)
    for t, text in ev:
        print(f'  {t:7.2f} s  {text}')
    print('\n  누름              | 모드 바뀜(s 뒤) | 움직임(s 뒤)')
    for t, lab, tm, tv in presses:
        ms = f'{max(0.0, tm - t):5.2f}' if tm is not None else '  -  '
        mv = f'{tv - t:5.2f}' if tv is not None else '  -  '
        print(f'  {t:7.2f} s {lab:8s} |      {ms}      |    {mv}')


if __name__ == '__main__':
    main()
