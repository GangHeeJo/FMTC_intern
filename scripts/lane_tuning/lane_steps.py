#!/usr/bin/env python3
"""lane_steps: 사진 한 장에 lane_trace 방식 3(정면 카메라, 좌우 선)을 단계별로 돌려 보고 중간 그림을 저장한다(교재 11장).

사용(ROS를 켤 필요 없음, 워크스페이스를 source한 터미널):
    python3 lane_steps.py frame.png --params ~/s1_ws/src/S1/s1_stack/config/front_1019.yaml --out steps

저장하는 그림: 1_L.png(밝기 L), 2_mask.png(흰 선 마스크), 3_cands.png(선 후보), 4_result.png(lane_trace 결과 그림)
선을 고르고 맞추는 일은 lane_trace의 lane_detect를 그대로 부른다. 1~3은 같은 기준으로 중간 단계를 보여 주기만 한다.
"""
import argparse
import os

import cv2
import numpy as np
import yaml

import lane_trace.lane_trace as lt

# lane_trace 노드의 방식 3 기본값(lane_trace.py 690~697행)과 같은 이름·값
DEFAULTS = {'l_min': 100, 's_max': 255, 'guide_x_v3': 289.0, 'guide_vp_v3': 296.0, 'a_rad_v3': 0.003, 'b_rad_v3': 0.004,
            'open_k_v3': 7, 'roi_top_v3': 40, 'roi_bot_v3': 320, 'y_eval_v3': 300, 'lane_width_v3': 459.0,
            'vp_y_v3': -137.0, 'l_rel_v3': 0.6, 'l_floor_v3': 60, 'steer_max_v3': 0.4, 'sides_v3': 'LR',
            'k_min_v3': 0.25, 'max_thick_v3': 45.0, 'fit_top_v3': -1, 'y_look_v3': -1, 'track_frames_v3': 15,
            'y_look_curve_v3': -1, 'single_k_max_v3': 9.0, 'min_bottom_v3': -1, 'a_rad_curve_v3': -1.0}


def load_params(path):
    p = dict(DEFAULTS)
    if path:
        with open(os.path.expanduser(path), encoding='utf-8') as f:
            doc = yaml.safe_load(f)
        p.update({k: v for k, v in doc.get('lane_masking_node', {}).get('ros__parameters', {}).items() if k in p})
    return p


def opt(v):
    """lane_trace 노드처럼 음수는 '안 씀'(None)"""
    return None if v < 0 else v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('image')
    ap.add_argument('--params', default='', help='lane_trace에 주는 파라미터 파일(front_1019.yaml 등)')
    ap.add_argument('--sides', default='LR', help="볼 선: LR(양쪽, 기본) 또는 파라미터 파일 값(file)")
    ap.add_argument('--out', default='steps')
    a = ap.parse_args()
    p = load_params(a.params)
    sides = str(p['sides_v3']) if a.sides == 'file' else a.sides

    img = cv2.imread(a.image)
    if img is None:
        raise SystemExit(f'그림을 읽지 못함: {a.image}')
    h0, w0 = img.shape[:2]
    if (w0, h0) != (640, 480):          # lane_trace와 같게 640x480 좌표로
        img = cv2.resize(img, (640, 480), interpolation=cv2.INTER_LINEAR)
    os.makedirs(a.out, exist_ok=True)
    top, bot, y_eval = int(p['roi_top_v3']), int(p['roi_bot_v3']), int(p['y_eval_v3'])

    # 1. 밝기와 흰색 기준(lane_detect_v3 303~306행과 같은 식)
    L = cv2.cvtColor(img, cv2.COLOR_BGR2HLS)[..., 1]
    med, p99 = float(np.median(L[top:bot])), float(np.percentile(L[top:bot], 99))
    l_min = int(max(p['l_floor_v3'], med + p['l_rel_v3'] * (p99 - med))) if p['l_rel_v3'] > 0 else int(p['l_min'])
    print(f'영상 {w0}x{h0} → 640x480, 보는 줄 y {top}~{bot}')
    print(f'밝기 L: 바닥(중앙값) {med:.0f}, 상위 1% {p99:.0f} → 흰색 기준 l_min {l_min}')
    cv2.imwrite(os.path.join(a.out, '1_L.png'), L)

    # 2. 흰 선 마스크(307~309행)
    mask = lt.remove_thin(lt.color_filter(img, l_min, int(p['s_max'])), int(p['open_k_v3']))
    mask[:top, :] = 0
    mask[bot:, :] = 0
    cv2.imwrite(os.path.join(a.out, '2_mask.png'), mask)

    # 3. 덩어리 → 선 후보(310~329행과 같은 기준). 걸러진 까닭도 적는다
    n, lab, st, _ = cv2.connectedComponentsWithStats(mask)
    dt = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    cand_img = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) // 3
    rows = []
    for i in range(1, n):
        area = int(st[i, cv2.CC_STAT_AREA])
        ys, xs = np.nonzero(lab == i)
        why = ''
        if area < 120:
            why = '작음'
        elif np.ptp(ys) < 10:
            why = '납작함'
        else:
            (_, _), (w, hh), _ = cv2.minAreaRect(np.column_stack([xs, ys]).astype(np.float32))
            k, b = np.polyfit(ys, xs, 1)
            d = dt[ys, xs]
            thick = 2.0 * float(np.median(d[d >= np.percentile(d, 80)]))
            if max(w, hh) < 3.0 * max(1.0, min(w, hh)):
                why = '길쭉하지 않음'
            elif not (p['k_min_v3'] <= abs(k) <= 2.0):
                why = f'기울기 {k:+.2f}'
            elif thick > p['max_thick_v3']:
                why = f'굵기 {thick:.0f}'
        if why:
            rows.append(f'  덩어리 {i}: 넓이 {area}, 버림({why})')
            continue
        side = 'L' if k < 0 else 'R'
        cand_img[ys, xs] = (255, 0, 0) if side == 'L' else (0, 0, 255)
        rows.append(f'  덩어리 {i}: 넓이 {area}, 후보 {"왼쪽" if side == "L" else "오른쪽"} '
                    f'x = {k:+.2f}·y {b:+.0f} (y={y_eval}에서 {k * y_eval + b:.0f}), 굵기 {thick:.0f} px')
    print(f'흰 덩어리 {n - 1}개')
    print('\n'.join(rows))
    cv2.imwrite(os.path.join(a.out, '3_cands.png'), cand_img)

    # 4. lane_trace의 lane_detect를 그대로 불러 선을 고르고 맞춤(처음 보는 영상이므로 추적 기록을 지움)
    lt._v3_track.clear()
    lt.last_metrics.clear()
    overlay, _, steer = lt.lane_detect(
        img, float(p['guide_x_v3']), float(p['guide_vp_v3']), a_rad=float(p['a_rad_v3']), b_rad=float(p['b_rad_v3']),
        l_min=int(p['l_min']), s_max=int(p['s_max']), open_k=int(p['open_k_v3']), detector=3, roi_top=top,
        roi_bot=bot, y_eval=y_eval, lane_width=float(p['lane_width_v3']), vp_y=float(p['vp_y_v3']),
        l_rel=float(p['l_rel_v3']), l_floor=int(p['l_floor_v3']), steer_max=float(p['steer_max_v3']), sides=sides,
        k_min=float(p['k_min_v3']), max_thick=float(p['max_thick_v3']), fit_top=opt(int(p['fit_top_v3'])),
        y_look=opt(int(p['y_look_v3'])), track_frames=int(p['track_frames_v3']),
        y_look_curve=opt(int(p['y_look_curve_v3'])), single_k_max=float(p['single_k_max_v3']),
        min_bottom=opt(int(p['min_bottom_v3'])), a_rad_curve=opt(float(p['a_rad_curve_v3'])))
    cv2.imwrite(os.path.join(a.out, '4_result.png'), overlay)
    m = lt.last_metrics
    if steer is None:
        print('결과: 선을 찾지 못함')
    else:
        print(f"결과: 찾은 선 {m['sides']}, y={y_eval} 차로 중앙 {m['x_value']:.1f} px, 소실점 x {m['x_vp']:.1f} px")
        for s, name in (('L', '왼쪽'), ('R', '오른쪽')):
            if s in m['sides']:
                print(f"  {name} 선 기울기 k {m['k_' + s]:+.3f}")
    print(f'그림 저장: {a.out}/1_L.png 2_mask.png 3_cands.png 4_result.png')


if __name__ == '__main__':
    main()
