#!/usr/bin/env python3
"""park_score: 수직 주차 미션을 경기처럼 채점한다(교재 24장). park_sim.run()을 그대로 돌리고 규정집 5.2(g3~g7)로 벌점을 매긴다.

    python3 park_score.py                                  # 빈 칸 2·3 × 출발 1~4 = 8판(경기에서 가능한 모든 경우)
    python3 park_score.py --slots 2 3 --starts 1 4 --dmax 22
    python3 park_score.py --err-v 0.1                      # 잰 속도가 실제보다 10 % 빠르다고 넣은 차(배터리가 약해짐)

벌점(점): g3 다른 차와 충돌 회당 20 / g4 주차 중·후 선 침범 5(같은 때 여러 바퀴는 1회) / g5 칸 안에 주차 못 함 30 /
g6 주차 뒤 2~10초 사이에 빠져나오지 못함 30 / g7 OUT 미도달 40. 최대 감점 200.
성공(200점): 칸 안에 주차하고 OUT 선을 앞바퀴가 지남(5.3). 시간: OUT까지 4분(240초) 안.
'선 침범'은 바퀴 가운데가 정한 칸 밖의 바닥(선·다른 칸)에 놓인 것으로 본다(이 도구의 해석).
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import park_sim as ps    # noqa: E402

PEN = {'g3': 20, 'g4': 5, 'g5': 30, 'g6': 30, 'g7': 40}
PARK_STATES = ('REVERSE_TURN', 'STRAIGHT_PREP', 'REVERSE_IN', 'PARKED', 'EXIT_OUT', 'EXIT_PREP', 'EXIT_TURN')


def state_times(log):
    """park_logic 로그 [(t, '상태: …')] → {상태: 처음 들어간 시각}"""
    out = {}
    for t, msg in log:
        name = msg.split(':')[0]
        if name.isupper() and name not in out:
            out[name] = t
    return out


def intrusions(traj, slot):
    """주차 중·후(PARK_STATES) 바퀴가 정한 칸 밖 바닥(선·다른 칸)에 들어간 횟수. 여러 바퀴가 같이 들어가면 1회"""
    car = ps.Car()
    cx = ps.SLOT_CX[slot]
    n, inside = 0, False
    for t, x, y, th, st, _d in traj:
        if st not in PARK_STATES:
            inside = False
            continue
        c, s = math.cos(th), math.sin(th)
        bad = False
        for ax in (0.0, car.wheelbase):
            for sd in (car.track / 2, -car.track / 2):
                px, py = x + c * ax - s * sd, y + s * ax + c * sd
                if py <= 0 and not (abs(px - cx) <= ps.SLOT_W / 2 - ps.LINE_W / 2 and py >= -ps.SLOT_D):
                    bad = True
        if bad and not inside:
            n += 1
        inside = bad
    return n


def score(res, slot):
    pen = {}
    if res['collided']:
        pen['g3'] = 1
    k = intrusions(res['traj'], slot)
    if k:
        pen['g4'] = k
    parked = res['parked']
    if not (parked and parked['ok']):
        pen['g5'] = 1
    st = state_times(res['log'])
    hold = None
    if 'PARKED' in st and 'EXIT_OUT' in st:
        hold = st['EXIT_OUT'] - st['PARKED']
        if not 2.0 <= hold <= 10.0:
            pen['g6'] = 1
    elif 'PARKED' in st:
        pen['g6'] = 1
    t_out = res['out_cross'][0] if res['out_cross'] else None
    if t_out is None or t_out > 240.0:
        pen['g7'] = 1
    ok = bool(parked and parked['ok'] and 'g7' not in pen)
    total = 500 + (200 if ok else 0) - min(200, sum(PEN[c] * v for c, v in pen.items()))
    return dict(ok=ok, total=total, pen=pen, hold=hold, t_out=t_out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--slots', type=int, nargs='+', default=[2, 3],
                    help='빈 칸(IN 쪽부터 1~4). 규정상 두 차 사이이므로 2 또는 3(4.4: 주차 공간 2곳 중 당일 1곳)')
    ap.add_argument('--one-neighbor', action='store_true', help='양옆 칸에만 차(기본은 빈 칸 말고 세 칸 모두 차)')
    ap.add_argument('--starts', type=int, nargs='+', default=[1, 2, 3, 4], help='주사위로 정한 출발 위치 1~4')
    ap.add_argument('--dmax', type=float, default=25.0, help='실제 최대 조향각(°)')
    ap.add_argument('--bias', type=float, default=0.0, help='직진 명령에서 바퀴 치우침(°)')
    ap.add_argument('--err-v', type=float, default=0.0, help='제어기에 준 속도의 오차 비율(+ = 실제보다 빠르다고 앎)')
    ap.add_argument('--err-r', type=float, default=0.0, help='회전 반경 실측 오차(m)')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--set', action='append', default=[], help='주차 파라미터 바꾸기 name=value(예: out_margin=1.2)')
    ap.add_argument('--log', action='store_true', help='판마다 상태 기계 로그의 빈 칸 위치(gap found)와 OUT까지 거리(EXIT_RUN)도 찍음')
    a = ap.parse_args()
    print(f'수직 주차 채점: 최대 조향 {a.dmax:.0f}°, 치우침 {a.bias:+.1f}°, 속도 오차 {a.err_v:+.0%}, 반경 오차 {a.err_r:+.2f} m')
    if a.set:
        print('  바꾼 값: ' + ', '.join(a.set))
    print('  칸 출발 | 결과 | 주차(가로 cm, 방향 °) | 정차(s) | OUT(s) | 선 곳(OUT 뒤 m) | 벌점        | 점수')
    rows = []
    for slot in a.slots:
        for start in a.starts:
            cfg = ps.SimCfg(slot=slot - 1, start=start - 1, dmax_deg=a.dmax, steer_bias_deg=a.bias,
                            err_v=a.err_v, err_R=a.err_r, seed=a.seed, record=True, t_max=260.0,
                            other_slots_filled=not a.one_neighbor)
            params = ps.ParkParams()
            for kv in a.set:
                k, v = kv.split('=', 1)
                setattr(params, k, type(getattr(params, k))(v))
            res = ps.run(cfg, params)
            sc = score(res, slot - 1)
            pk = res['parked']
            where = f"{100 * pk['lat_err']:+5.1f}, {pk['heading_err']:+5.1f}" if pk else '   -      -  '
            pen = ', '.join(f'{k}×{v}' for k, v in sc['pen'].items()) or '없음'
            hold = f"{sc['hold']:4.1f}" if sc['hold'] is not None else '  - '
            tout = f"{sc['t_out']:5.0f}" if sc['t_out'] is not None else '   - '
            past = res['stop_x'] - ps.OUT_X                     # 키로 세우지 않으면 차 앞 끝이 OUT 선을 지나 선 거리
            print(f"   {slot}   {start}  | {'성공' if sc['ok'] else '실패'} | {where:20s} | {hold}    | {tout}  |"
                  f" {past:+6.2f}{' 경계 넘음' if res['stop_x'] > ps.TRACK_EDGE_X else '':9s} | {pen:11s} | {sc['total']}")
            if a.log:
                for t, msg in res['log']:
                    if msg.startswith(('gap found', 'EXIT_RUN:', 'FAIL')):
                        print(f'        {t:6.1f} s  {msg}')
            sc['past'] = past
            rows.append(sc)
    tot = [r['total'] for r in rows]
    touts = [r['t_out'] for r in rows if r['t_out']]
    pasts = [r['past'] for r in rows]
    print(f"  성공 {sum(r['ok'] for r in rows)}/{len(rows)}, 점수 평균 {sum(tot) / len(tot):.0f}, 가장 낮음 {min(tot)}"
          + f", 선 곳 OUT 뒤 {min(pasts):+.2f}~{max(pasts):+.2f} m"
          + (f", OUT까지 {min(touts):.0f}~{max(touts):.0f} s" if touts else ''))


if __name__ == '__main__':
    main()
