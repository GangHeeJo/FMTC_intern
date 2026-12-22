#!/usr/bin/env python3
"""make_track: 규정집 도면 PDF(경기장 CAD)에서 lap_sim용 트랙 그림과 2차선 가운데 선을 만든다(교재 22장).

    pip install pymupdf      # 이 스크립트만 필요(lap_sim은 필요 없음)
    python3 make_track.py 규정집_트랙도면.pdf data/

만드는 것:
  data/track.png      위에서 본 트랙(1 px = 1 cm, 0 바깥, 1 바닥, 2 흰 선). 빨간 선 = 실선, 하늘색 = 점선,
                      초록 = 출발선·정지선·횡단보도(도면의 색 그대로 골라 칠함)
  data/track.json     그림의 원점·해상도, 2차선(바깥 차선) 가운데 선(반시계, 2 cm 간격), 출발선 위치
도면 치수: 바깥 실선 바깥 끝 가로 14 500 mm로 크기를 맞춤. 차선 폭 850 mm, 선 폭 50 mm(규정집 4.1).
"""
import json
import math
import os
import sys

import fitz
import numpy as np
from PIL import Image, ImageDraw

RED, CYAN, GREEN = (1.0, 0.0, 0.0), (0.0, 1.0, 1.0), (0.0, 1.0, 0.0)
RES = 0.01            # m/px
LANE_HALF = 0.425


def sample(it):
    k = it[0]
    if k == 'l':
        return [(it[1].x, -it[1].y), (it[2].x, -it[2].y)]
    if k == 'c':
        p0, p1, p2, p3 = it[1:5]
        out = []
        for t in np.linspace(0, 1, 25):
            out.append(((1 - t) ** 3 * p0.x + 3 * (1 - t) ** 2 * t * p1.x + 3 * (1 - t) * t * t * p2.x + t ** 3 * p3.x,
                        -((1 - t) ** 3 * p0.y + 3 * (1 - t) ** 2 * t * p1.y + 3 * (1 - t) * t * t * p2.y + t ** 3 * p3.y)))
        return out
    return None


def chain(items, tol=0.01):
    """끝점이 맞닿은 선 조각을 이어 고리로"""
    used, loops = [False] * len(items), []
    for i in range(len(items)):
        if used[i]:
            continue
        used[i], ch, grown = True, [items[i]], True
        while grown:
            grown = False
            for j, a in enumerate(items):
                if used[j]:
                    continue
                for cond, piece, front in ((ch[-1][-1], a, False), (ch[-1][-1], a[::-1], False),
                                           (ch[0][0], a, True), (ch[0][0], a[::-1], True)):
                    end = piece[-1] if front else piece[0]
                    if np.hypot(*(cond - end)) < tol:
                        ch.insert(0, piece) if front else ch.append(piece)
                        used[j] = grown = True
                        break
                if grown:
                    break
        loops.append(np.vstack(ch))
    return loops


def perimeter(L):
    return float(np.sum(np.hypot(*np.diff(L, axis=0).T)))


def main():
    pdf, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    dr = fitz.open(pdf)[0].get_drawings()

    def items(col, scale=1.0):
        res = []
        for x in dr:
            if x['color'] and tuple(round(c, 2) for c in x['color']) == col:
                for it in x['items']:
                    a = sample(it)
                    if a:
                        res.append(np.array(a) * scale)
        return res

    raw = np.vstack(items(RED))
    scale = 14.5 / (raw[:, 1].max() - raw[:, 1].min())        # 도면의 긴 쪽 = 14.5 m
    red = sorted(chain(items(RED, scale)), key=lambda L: -perimeter(L))
    cyan, green = chain(items(CYAN, scale)), chain(items(GREEN, scale))
    allp = np.vstack(red)
    x0, y0 = allp.min(0) - 0.6
    x1, y1 = allp.max(0) + 0.6
    W, H = int((x1 - x0) / RES) + 1, int((y1 - y0) / RES) + 1

    def px(L):
        return [((x - x0) / RES, (y1 - y) / RES) for x, y in L]

    img = Image.new('L', (W, H), 0)
    g = ImageDraw.Draw(img)
    for L, v in zip(red, (2, 1, 2, 0)):          # 바깥 실선 바깥 끝, 안 끝, 안쪽 실선 바깥 끝, 안 끝
        g.polygon(px(L), fill=v)
    closed = lambda L: len(L) > 3 and np.hypot(*(L[0] - L[-1])) < 0.02
    for L in cyan + green:
        if closed(L):
            g.polygon(px(L), fill=2)
    lines = []                                    # 양쪽 끝선만 그려진 가로선(출발선·정지선)
    opn = [L for L in green if not closed(L)]
    for i in range(len(opn)):
        for j in range(i + 1, len(opn)):
            A, B = opn[i], opn[j]
            if abs(A[:, 1].min() - B[:, 1].min()) < 0.01 and abs(A[:, 1].max() - B[:, 1].max()) < 0.01:
                xa, xb = sorted([A[:, 0].min(), B[:, 0].min()])
                ya, yb = A[:, 1].min(), A[:, 1].max()
                g.polygon(px([(xa, ya), (xb, ya), (xb, yb), (xa, yb)]), fill=2)
                lines.append(dict(x=[xa, xb], y=[ya, yb], width=xb - xa))
    img.save(os.path.join(out, 'track.png'))

    # 2차선 가운데 선 = 바깥 실선 안 끝에서 425 mm 안쪽. 반시계로 돌림
    E = red[1]
    E = E[np.r_[True, np.hypot(*np.diff(E, axis=0).T) > 1e-6]]
    area = 0.5 * np.sum(E[:-1, 0] * E[1:, 1] - E[1:, 0] * E[:-1, 1])
    if area < 0:
        E = E[::-1]
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(E, axis=0).T))]
    ss = np.arange(0, s[-1], 0.02)
    P = np.c_[np.interp(ss, s, E[:, 0]), np.interp(ss, s, E[:, 1])]
    T = np.gradient(P, axis=0)
    T /= np.linalg.norm(T, axis=1)[:, None]
    C = P + LANE_HALF * np.c_[-T[:, 1], T[:, 0]]
    start = max(lines, key=lambda d: d['width'])                # 출발선 폭 100 mm(정지선 50 mm)
    xm = sum(start['x']) / 2
    inside = (C[:, 1] >= start['y'][0]) & (C[:, 1] <= start['y'][1])
    i0 = int(np.argmin(np.abs(C[:, 0] - xm) + 100.0 * ~inside))
    C = np.roll(C, -i0, axis=0)                                   # 0번 점 = 출발선
    info = dict(x0=float(x0), y1=float(y1), res=RES, width=W, height=H,
                center=np.round(C, 4).tolist(), start_line=start, lines=lines,
                perimeters={'outer_outer': perimeter(red[0]), 'outer_inner': perimeter(red[1]),
                            'inner_outer': perimeter(red[2]), 'inner_inner': perimeter(red[3])})
    with open(os.path.join(out, 'track.json'), 'w') as f:
        json.dump(info, f)
    L2 = perimeter(np.vstack([C, C[:1]]))
    print(f'트랙 그림 {W}×{H} px, 점선 {sum(closed(L) for L in cyan)}개')
    for k, v in info['perimeters'].items():
        print(f'  {k:12s} {v:6.2f} m')
    print(f'  2차선 가운데 {L2:6.2f} m (한 바퀴), 1차선 가운데 약 {info["perimeters"]["inner_outer"] + 2 * math.pi * LANE_HALF:.2f} m')


if __name__ == '__main__':
    main()
