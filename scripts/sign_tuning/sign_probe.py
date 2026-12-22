#!/usr/bin/env python3
"""sign_probe: 그림 파일에 sign_detect와 같은 YOLO 모델·판단 기준을 돌려 상자와 판단을 보여 준다(교재 13장).

사용(ROS를 켤 필요 없음):
    python3 sign_probe.py red.png green.png --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml
    python3 sign_probe.py frame.png --conf 0.05 --save probe_out     # 확신도 0.05 이상 상자를 모두 보고 그림 저장

출력: 상자마다 종류·확신도·넓이(px²)·가운데 x와, sign_detect의 한 프레임 판단(횡단보도/빨강·노랑/초록).
판단 기준(sign_detect.py 92~107행): 횡단보도 확신도 > 0.5이고 가운데가 화면 폭 10~90 %,
초록·빨강·노랑은 확신도 > light_conf이고 넓이 ≥ min_bbox_size.
"""
import argparse
import os
from pathlib import Path

import cv2
import yaml
from ultralytics import YOLO

HERE = Path(__file__).resolve().parent
DEFAULT_MODEL = HERE.parent.parent / 'sign_detect' / 'best_0808.pt'
NODE_DEFAULTS = {'light_conf': 0.3, 'min_bbox_size': 15500}     # sign_detect.py 36·54행
NAMES_KO = {0: '횡단보도', 1: '초록불', 2: '빨간불', 3: '노란불'}


def load_params(path):
    p = dict(NODE_DEFAULTS)
    if path:
        with open(os.path.expanduser(path), encoding='utf-8') as f:
            doc = yaml.safe_load(f) or {}
        p.update({k: v for k, v in doc.get('sign_detect', {}).get('ros__parameters', {}).items() if k in p})
    return p


def frame_flags(boxes, light_conf, min_bbox, img_w=640):
    """sign_detect.image_callback 한 프레임 판단과 같은 규칙. boxes = [(cls, conf, (x1, y1, x2, y2)), ...]"""
    cw = red = green = False
    for cls, conf, (x1, y1, x2, y2) in boxes:
        area = (x2 - x1) * (y2 - y1)
        if cls == 0 and conf > 0.5:
            if 0.1 * img_w < (x1 + x2) / 2 < 0.9 * img_w:
                cw = True
        elif cls == 1 and conf > light_conf:
            if area >= min_bbox:
                green = True
        elif cls in (2, 3) and conf > light_conf:
            if area >= min_bbox:
                red = True
    return cw, red, green


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('images', nargs='+')
    ap.add_argument('--params', default='', help='sign_detect에 주는 파라미터 파일(front_1019.yaml 등)')
    ap.add_argument('--model', default=str(DEFAULT_MODEL))
    ap.add_argument('--conf', type=float, default=0.25, help='모델이 내놓는 상자의 최소 확신도(노드는 기본값 0.25)')
    ap.add_argument('--save', default='', help='상자를 그린 그림을 저장할 폴더')
    a = ap.parse_args()
    p = load_params(a.params)
    model = YOLO(a.model)
    print(f"판단 기준: 신호 확신도 > {p['light_conf']}, 넓이 ≥ {p['min_bbox_size']} px², 횡단보도 확신도 > 0.5")
    if a.save:
        os.makedirs(a.save, exist_ok=True)
    for path in a.images:
        img = cv2.imread(path)
        if img is None:
            print(f'{path}: 읽지 못함')
            continue
        r = model(img, verbose=False, conf=a.conf)[0]
        boxes = [(int(b.cls[0]), float(b.conf[0]), tuple(float(v) for v in b.xyxy[0].tolist())) for b in r.boxes]
        print(f'{os.path.basename(path)} ({img.shape[1]}x{img.shape[0]}, 추론 {r.speed["inference"]:.0f} ms)')
        if not boxes:
            print('  상자 없음')
        for cls, conf, (x1, y1, x2, y2) in sorted(boxes, key=lambda q: -q[1]):
            print(f'  {NAMES_KO.get(cls, cls)}({model.names[cls]}) 확신도 {conf:.2f}, 넓이 {(x2 - x1) * (y2 - y1):.0f}, '
                  f'가운데 x {(x1 + x2) / 2:.0f}')
        cw, red, green = frame_flags(boxes, float(p['light_conf']), float(p['min_bbox_size']), img.shape[1])
        print(f'  → 이 프레임: 횡단보도 {"예" if cw else "아니오"}, 빨강·노랑 {"예" if red else "아니오"}, '
              f'초록 {"예" if green else "아니오"}')
        if a.save:
            out = os.path.join(a.save, Path(path).stem + '_boxes.png')
            cv2.imwrite(out, r.plot())
    if a.save:
        print(f'그림 저장: {a.save}/')


if __name__ == '__main__':
    main()
