#!/usr/bin/env python3
# 차선 카메라 각도 맞추기(2026-12-22 team3). 보기만 하고 명령은 내지 않는다. 실행: python3 cam_align.py   (끄기: 창에서 q)
#   기준 사진과 비교해 보닛 위 검은 거치대가 얼마나 어긋났는지(dx, dy) 보여 준다. 기준은 cam_ref_local.png(이 차에서 저장한 것),
#   없으면 cam_ref_1417.png(3조 차). 다른 차에서는 3조 차 기준이 안 맞으므로 처음 한 번 새로 만든다:
#     1) 차를 직선 구간 2차선 가운데에 차선과 나란히 세운다  2) python3 cam_align.py --lane
#     3) 바닥의 점선·오른쪽 실선이 하늘색 선에 겹치게 카메라를 돌리고 고정한다  4) 창에서 s → 이 차의 기준으로 저장
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

HERE = os.path.dirname(os.path.abspath(__file__))
LOCAL = os.path.join(HERE, 'cam_ref_local.png')      # 차마다 다르므로 깃에 올리지 않음
X, Y = 360, 290


def load_ref():
    """(기준 사진, 비교할 부분, 이 차에서 저장한 기준인지)"""
    own = os.path.isfile(LOCAL)
    ref = cv2.imread(LOCAL if own else os.path.join(HERE, 'cam_ref_1417.png'))
    return ref, cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY)[Y:425, X:480], own


REF, TP, OWN = load_ref()


def draw_lane(im):
    """차가 직선 2차선 가운데에 나란히 서 있을 때 점선(왼쪽)과 실선(오른쪽)이 보여야 할 자리(하늘색)"""
    from obs_evade.lane_gate import LIDAR_AHEAD, to_pixel
    from obs_evade.lane_pose import LANE_W, WIDE0, WIDE1
    for right in (-LANE_W / 2.0, LANE_W / 2.0):
        pts = []
        for a in np.linspace(0.0, 1.8, 30):
            u, v = to_pixel(a, right * (WIDE0 + WIDE1 * (a + LIDAR_AHEAD)))
            pts.append((int(round(float(u))), int(round(float(v)))))
        cv2.polylines(im, [np.array(pts, np.int32)], False, (255, 255, 0), 3)
    cv2.putText(im, 'match lane lines to CYAN, then press s', (10, 105), 0, 0.7, (255, 255, 0), 2)


SCALES = (1.0, 0.9, 1.1, 0.8, 1.2)       # 카메라 높이가 다르면 크기가 달라 보임
SEE, GUESS = 0.75, 0.5                   # 확실히 찾음 / 비슷한 곳은 있음


def measure(im):
    """(가로 차이, 세로 차이, 일치 정도, 크기). + = 화면에서 오른쪽·아래로 어긋남. 평소 범위에서 못 찾으면 화면 전체에서 찾음"""
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    _, score, _, p = cv2.minMaxLoc(cv2.matchTemplate(g[230:480, 250:600], TP, cv2.TM_CCOEFF_NORMED))
    best = (p[0] + 250 - X, p[1] + 230 - Y, score, 1.0)
    if score > SEE:
        return best
    for s in SCALES:
        t = cv2.resize(TP, None, fx=s, fy=s)
        _, score, _, p = cv2.minMaxLoc(cv2.matchTemplate(g, t, cv2.TM_CCOEFF_NORMED))
        if score > best[2]:
            cx, cy = p[0] + t.shape[1] / 2, p[1] + t.shape[0] / 2
            best = (round(cx - X - TP.shape[1] / 2), round(cy - Y - TP.shape[0] / 2), score, s)
    return best


def draw(im):
    dx, dy, sc, scale = measure(im)
    ok = sc > SEE and abs(dx) <= 6 and abs(dy) <= 6 and scale == 1.0
    c = (0, 220, 0) if ok else (0, 0, 255) if sc > SEE else (0, 165, 255)
    matched = ok and abs(dx) <= 2 and abs(dy) <= 2     # 2 px 이내면 MATCHED(0 0까지 안 맞춰도 됨), 3~6 px는 OK
    if sc > SEE:
        txt = f"{'MATCHED' if matched else 'OK' if ok else 'MOVE'}  dx {dx:+d}  dy {dy:+d}"
    elif sc > GUESS:
        txt = f'MAYBE  dx {dx:+d}  dy {dy:+d}'      # 확실하지 않음: 주황 네모가 검은 카메라에 있는지 눈으로 확인
    else:
        txt = 'CANNOT SEE MOUNT'
    cv2.rectangle(im, (X, Y), (480, 425), (0, 220, 0), 2)
    if sc > GUESS:
        cv2.rectangle(im, (X + dx, Y + dy), (480 + dx, 425 + dy), c, 2)
    cv2.putText(im, txt, (10, 45), 0, 1.3, c, 3)
    cv2.putText(im, f'match {sc:.2f} (need {SEE})  size x{scale:.1f}  ref: {"this car" if OWN else "team3 car"}', (10, 75), 0, 0.6, c, 2)
    return txt if sc > SEE else f'{txt}  match {sc:.2f} size x{scale:.1f}'


def main():
    global REF, TP, OWN
    lane = '--lane' in sys.argv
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
        if lane:
            draw_lane(im)
        if once:
            print(txt)
            cv2.imwrite(sys.argv[-1], im)
            break
        cv2.imshow('cam_align', im)
        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            break
        if key == ord('s') and lane:
            if os.path.isfile(LOCAL):
                os.replace(LOCAL, LOCAL + '.bak')
            cv2.imwrite(LOCAL, last[0])
            REF, TP, OWN = load_ref()
            print('이 차의 기준으로 저장:', LOCAL)
    n.destroy_node()


if __name__ == '__main__':
    main()
