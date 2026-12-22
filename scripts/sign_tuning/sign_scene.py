#!/usr/bin/env python3
"""sign_scene: sign_probe 시험용 그림을 그린다(교재 13장). 실제 경기장 신호등을 흉내 낸 것이 아니라
'불빛 색·칸 위치·크기를 하나씩 바꿔 볼 수 있는' 단순한 그림이다.

    python3 sign_scene.py --lit red --width 180 --out red.png
    python3 sign_scene.py --lit green --order GYR --out green_left.png      # 칸 순서를 초록·노랑·빨강으로
    python3 sign_scene.py --lit none --out off.png                          # 불이 모두 꺼진 신호등
    python3 sign_scene.py --lit red --width 80 --out far.png                # 멀리 있는(작게 보이는) 신호등
"""
import argparse

import cv2
import numpy as np

LAMP = {'R': (40, 40, 235), 'Y': (30, 200, 245), 'G': (90, 220, 40)}      # BGR


def scene(width=180, lit='R', order='RYG', cx=340, top=120, seed=0):
    rng = np.random.default_rng(seed)
    img = np.empty((480, 640, 3), np.float32)
    img[:] = (150, 150, 152)                     # 벽
    img[300:] = (100, 104, 106)                  # 바닥
    h = int(width * 0.39)
    x0, x1 = cx - width // 2, cx + width // 2
    cv2.rectangle(img, (cx - 5, top + h), (cx + 5, 300), (60, 60, 60), -1)        # 기둥
    cv2.rectangle(img, (x0, top), (x1, top + h), (25, 25, 25), -1)                 # 몸체
    r = int(h * 0.34)
    for k, name in enumerate(order):
        c = (x0 + int(width * (0.17 + 0.33 * k)), top + h // 2)
        cv2.circle(img, c, r, LAMP[name] if name == lit else (55, 55, 55), -1)
    img = img + rng.normal(0, 3, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lit', default='red', choices=['red', 'yellow', 'green', 'none'])
    ap.add_argument('--order', default='RYG', help='왼쪽부터 칸 색(R, Y, G)')
    ap.add_argument('--width', type=int, default=180, help='신호등 몸체 폭(px)')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    cv2.imwrite(a.out, scene(a.width, {'red': 'R', 'yellow': 'Y', 'green': 'G', 'none': '-'}[a.lit], a.order.upper()))
    print(f'저장: {a.out}')


if __name__ == '__main__':
    main()
