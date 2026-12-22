#!/usr/bin/env python3
"""lane_live: 차선 카메라를 실시간으로 받아 lane_trace(방식 3)의 인식 결과를 창에 보여 준다. 보기 전용(명령을 보내지 않음).

    python3 lane_live.py [설정 yaml]      # 기본 front_1222_team3.yaml. 끄기: 창에서 q 또는 Ctrl+C
왼쪽: 흰색으로 걸러진 덩어리(덩어리마다 다른 색). 오른쪽: 빨강 = 오른쪽 차선, 파랑 = 왼쪽 차선, 주황 = 커브로 이어 붙인 부분,
회색 = 후보였지만 안 쓴 덩어리. 초록 점 = 계산한 차로 중앙, 흰 동그라미 = 목표 위치.
"""
import ast
import os
import re
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

import lane_trace.lane_trace as L

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
cfg = sys.argv[1] if len(sys.argv) > 1 else ROOT + '/s1_stack/config/front_1222_team3.yaml'
y = yaml.safe_load(open(cfg))['lane_masking_node']['ros__parameters']
src = open(ROOT + '/lane_trace/lane_trace/lane_trace.py').read()
v = {a: ast.literal_eval(b) for a, b in re.findall(r"\('(\w+_v3(?:_l1)?)',\s*(-?[\d.]+|'[^']*')\)", src)}
v.update({k: x for k, x in y.items() if '_v3' in k})


def opt(k, f=int):
    return f(v[k]) if v[k] >= 0 else None


def detect(img):
    return L.lane_detect(
        img, float(v['guide_x_v3']), float(v['guide_vp_v3']), a_rad=v['a_rad_v3'], b_rad=v['b_rad_v3'],
        l_min=y['l_min'], s_max=y['s_max'], open_k=int(v['open_k_v3']), detector=3, roi_top=int(v['roi_top_v3']),
        roi_bot=int(v['roi_bot_v3']), y_eval=int(v['y_eval_v3']), lane_width=v['lane_width_v3'], vp_y=v['vp_y_v3'],
        l_rel=v['l_rel_v3'], l_floor=int(v['l_floor_v3']), steer_max=v['steer_max_v3'], sides=v['sides_v3'],
        k_min=v['k_min_v3'], max_thick=v['max_thick_v3'], fit_top=opt('fit_top_v3'), y_look=opt('y_look_v3'),
        track_frames=int(v['track_frames_v3']), y_look_curve=opt('y_look_curve_v3'), single_k_max=9.0,
        min_bottom=opt('min_bottom_v3'), a_rad_curve=opt('a_rad_curve_v3', float), h_run=int(v.get('h_run_v3', 0)))


def text(img, s, yy, col=(0, 255, 255)):
    cv2.putText(img, s, (10, yy), 0, .7, (0, 0, 0), 5)
    cv2.putText(img, s, (10, yy), 0, .7, col, 2)


def main():
    cv2.setNumThreads(2)
    pal = np.array([[0, 0, 0]] + [cv2.cvtColor(np.uint8([[[i * 47 % 180, 220, 255]]]), cv2.COLOR_HSV2BGR)[0, 0]
                                  for i in range(255)], np.uint8)
    rclpy.init()
    node = rclpy.create_node('lane_live_view')
    box = {}
    node.create_subscription(Image, '/cam_lane/image_raw', lambda m: box.update(m=m, t=time.time()), qos_profile_sensor_data)
    hist, last_print = [], time.time()
    snap = os.path.expanduser('~/bags/lane_live.png')
    cv2.namedWindow('lane_live', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('lane_live', 1280, 480)
    cv2.setWindowProperty('lane_live', cv2.WND_PROP_TOPMOST, 1)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            m = box.pop('m', None)
            if m is not None:
                a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
                if m.encoding == 'rgb8':
                    a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
                a = cv2.resize(a, (640, 480))
                over, mask, steer = detect(a.copy())
                n, lab, st, _ = cv2.connectedComponentsWithStats((mask > 0).astype(np.uint8))
                blob = cv2.addWeighted(a, .35, np.zeros_like(a), .65, 0)
                blob[lab > 0] = pal[(lab[lab > 0] - 1) % 255 + 1]
                big = sum(1 for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= 100)
                side = L.last_metrics.get('sides', '')
                hist = (hist + [side])[-30:]
                text(blob, f'WHITE BLOBS: {big}', 28)
                if steer is None:
                    text(over, 'LANE LOST', 28, (0, 0, 255))
                else:
                    d = -np.degrees(steer)
                    text(over, f"LANE {'RIGHT' if side == 'R' else 'LEFT' if side == 'L' else side}  steer "
                               f"{'LEFT' if d > 0 else 'RIGHT'} {abs(d):.0f}deg", 28)
                view = np.hstack([blob, over])
                cv2.imshow('lane_live', view)
                if time.time() - last_print > 1.0:
                    cv2.imwrite(snap, view)
                    print(time.strftime('%H:%M:%S'), f'blobs={big} found={100 * sum(map(bool, hist)) // len(hist)}% '
                          f'side={side or "-"} steer={"LOST" if steer is None else f"{-np.degrees(steer):+.0f}(+left)"}', flush=True)
                    last_print = time.time()
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
