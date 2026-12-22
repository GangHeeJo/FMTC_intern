#!/usr/bin/env python3
# 차선 카메라 각도 맞추기(2026-12-22 team3). 보닛 위 검은 거치대가 잘 달린 14:17 영상(cam_ref_1417.png)과 얼마나 다른지 보여 준다.
# 보기만 하고 명령은 내지 않는다. 실행: python3 cam_align.py   (끄기: 창에서 q)
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

REF = cv2.imread(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cam_ref_1417.png'))
X, Y = 360, 290
TP = cv2.cvtColor(REF, cv2.COLOR_BGR2GRAY)[Y:425, X:480]


def measure(im):
    """(가로 차이, 세로 차이, 일치 정도). + = 화면에서 오른쪽·아래로 어긋남"""
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)[230:480, 250:600]
    _, score, _, p = cv2.minMaxLoc(cv2.matchTemplate(g, TP, cv2.TM_CCOEFF_NORMED))
    return p[0] + 250 - X, p[1] + 230 - Y, score


def draw(im):
    dx, dy, sc = measure(im)
    seen = sc > 0.75
    matched = seen and abs(dx) <= 2 and abs(dy) <= 2      # 2 px 이내면 맞은 것으로 봄(0 0까지 안 맞춰도 됨)
    ok = seen and abs(dx) <= 6 and abs(dy) <= 6
    c = (0, 220, 0) if ok else (0, 0, 255)
    word = 'MATCHED' if matched else ('OK' if ok else 'MOVE')
    txt = 'CANNOT SEE MOUNT' if not seen else f"{word}  dx {dx:+d}  dy {dy:+d}"
    cv2.rectangle(im, (X, Y), (480, 425), (0, 220, 0), 2)
    if sc > 0.75:
        cv2.rectangle(im, (X + dx, Y + dy), (480 + dx, 425 + dy), c, 2)
    cv2.putText(im, txt, (10, 45), 0, 1.3, c, 3)
    return txt


def main():
    rclpy.init()
    n = rclpy.create_node('cam_align')
    last = [None]

    def cb(m):
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        last[0] = cv2.resize(cv2.cvtColor(a, cv2.COLOR_RGB2BGR), (640, 480))
    n.create_subscription(Image, '/cam_lane/image_raw', cb, qos_profile_sensor_data)
    once = '--once' in sys.argv
    if not once:
        cv2.namedWindow('cam_align', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('cam_align', 960, 720)
        cv2.setWindowProperty('cam_align', cv2.WND_PROP_TOPMOST, 1)
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.05)
        if last[0] is None:
            continue
        im = last[0].copy()
        txt = draw(im)
        if once:
            print(txt)
            cv2.imwrite(sys.argv[-1], im)
            break
        cv2.imshow('cam_align', im)
        if cv2.waitKey(30) & 0xFF == ord('q'):
            break
    n.destroy_node()


if __name__ == '__main__':
    main()
