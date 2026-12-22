#!/usr/bin/env python3
"""park_sim: 주차 미션 오프라인 시뮬레이터 (ROS 없이 park_logic.ParkFSM을 그대로 돌림).

모형
  - 경기장: 규정집 ver.4.1 도면의 수직 주차 구간. IN 선 x=0, 칸 입구선 y=0(칸은 y<0, 깊이 1.5 m),
    칸 4개(폭 950 mm, 선 50 mm, 칸 가운데 x = 1.5, 2.5, 3.5, 4.5 m), OUT 선 x = 8.3 m.
    출발 4곳: 오른쪽 앞바퀴 가운데가 IN 선 뒤 0.215/0.545 m, 칸 입구선에서 0.756/1.086 m.
  - 차: 자전거 모형(뒷바퀴 축 기준), 103×48 cm, 축간 54 cm. 조향은 펌웨어처럼
    STN → 명목 각도(±30°) → 히스테리시스(4°에서 움직이기 시작, 3° 안에서 멈춤) → 실제 각도 = 명목 × δmax/30 + 치우침.
    구동은 1차 지연(τ), 명령 지연(cmd_latency).
  - 초음파: 옆면 6개(앞/가운데/뒤 × 좌/우), 반각 15° 원뿔을 광선 여러 개로 근사, 최대 1.64 m(10 ms),
    펌웨어 순서(lf, rf, lm, rm, lr, rr, 30 ms 간격)로 재고 rr을 잰 뒤 한 줄로 전달. 잡음·누락 포함.
사용
  python3 park_sim.py one --slot 2 --start 0 --dmax 25        # 한 번 + 그림
  python3 park_sim.py sweep                                    # 전체 조합
"""
import argparse
import math
import os
import random
import sys
from dataclasses import dataclass

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 's1_stack'))
from s1_stack.park_logic import ParkFSM, ParkParams  # noqa: E402

# ----------------------------------------------------------------------------- 경기장
SLOT_W, SLOT_D, LINE_W = 0.95, 1.50, 0.05
SLOT_CX = [1.5, 2.5, 3.5, 4.5]
OUT_X = 8.30
OUT_Y = (0.21, 1.66)          # OUT 선이 그려진 범위(입구선 위쪽)
TRACK_EDGE_X = OUT_X + 1.25   # OUT 선 너머 트랙 안쪽 경계
STARTS = [  # (오른쪽 앞바퀴 x, y)
    (-0.215, 0.756), (-0.545, 0.756), (-0.215, 1.086), (-0.545, 1.086)]


@dataclass
class Car:
    wheelbase: float = 0.54
    length: float = 1.03
    width: float = 0.48
    rear_overhang: float = 0.22
    track: float = 0.40           # 좌우 바퀴 가운데 간격


@dataclass
class SimCfg:
    slot: int = 2                 # 주차할 칸(0~3)
    start: int = 0                # STARTS 번호
    dmax_deg: float = 25.0        # 실제 최대 조향각
    steer_bias_deg: float = 0.0   # 직진 명령(명목 0°)일 때 실제 각도 치우침
    v_true: float = 0.15          # park_speed에서 실제 속도
    rev_speed_ratio: float = 1.0  # 후진 속도 / 전진 속도
    tau: float = 0.20             # 구동 1차 지연
    steer_rate: float = 40.0      # 조향 속도(명목 °/s)
    cmd_latency: float = 0.10
    neighbor_len: float = 1.03
    neighbor_w: float = 0.48
    neighbor_inset: float = 0.0   # 주차된 차 앞면이 입구선보다 안쪽
    other_slots_filled: bool = False
    heading0_deg: float = 0.0
    a0_deg: float = 0.0           # 출발 때 핸들 명목 각도(데드밴드 안 어딘가)
    us_noise: float = 0.01
    us_dropout: float = 0.02
    us_half_angle: float = 15.0
    seed: int = 0
    # 실측값 오차(제어기에 주는 값 = 참값 × (1+오차))
    err_v: float = 0.0
    err_R: float = 0.0            # m
    err_T: float = 0.0            # 90° 회전 시간 실측 오차(비율)
    t_max: float = 200.0
    record: bool = False


def rect_poly(cx, cy, th, front, back, half_w):
    """기준점(cx,cy), 방향 th, 기준점에서 앞 front, 뒤 back, 반폭 half_w인 사각형 꼭짓점"""
    c, s = math.cos(th), math.sin(th)
    pts = [(front, half_w), (front, -half_w), (-back, -half_w), (-back, half_w)]
    return [(cx + c * a - s * b, cy + s * a + c * b) for a, b in pts]


def polys_overlap(P, Q):
    """볼록 다각형 겹침(SAT)"""
    for poly in (P, Q):
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            ax, ay = y1 - y2, x2 - x1
            pa = [ax * x + ay * y for x, y in P]
            qa = [ax * x + ay * y for x, y in Q]
            if max(pa) < min(qa) or max(qa) < min(pa):
                return False
    return True


def poly_dist(P, Q):
    """두 다각형 꼭짓점-변 최소 거리(겹치면 0)"""
    if polys_overlap(P, Q):
        return 0.0
    best = 1e9
    for A, B in ((P, Q), (Q, P)):
        for (px, py) in A:
            n = len(B)
            for i in range(n):
                x1, y1 = B[i]
                x2, y2 = B[(i + 1) % n]
                dx, dy = x2 - x1, y2 - y1
                L2 = dx * dx + dy * dy
                u = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
                best = min(best, math.hypot(px - x1 - u * dx, py - y1 - u * dy))
    return best


def ray_hit(ox, oy, dx, dy, poly, rmax):
    """광선과 다각형 변의 가장 가까운 교점 거리, 입사각(rad), 모서리 근처 여부"""
    best = None
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
        if t <= 0 or t > rmax or u < 0 or u > 1:
            continue
        L = math.hypot(ex, ey)
        cosi = abs(dx * (-ey) + dy * ex) / L
        inc = math.acos(max(-1.0, min(1.0, cosi)))
        corner = min(u, 1 - u) * L < 0.03
        if best is None or t < best[0]:
            best = (t, inc, corner)
    return best


class World:
    def __init__(self, cfg: SimCfg, car: Car):
        self.cfg, self.car = cfg, car
        occ = {cfg.slot - 1, cfg.slot + 1}
        if cfg.other_slots_filled:
            occ = set(range(4)) - {cfg.slot}
        self.parked = []
        for k in sorted(occ):
            if 0 <= k < 4:
                cx = SLOT_CX[k]
                top = -cfg.neighbor_inset
                hw = cfg.neighbor_w / 2
                self.parked.append([(cx - hw, top), (cx + hw, top), (cx + hw, top - cfg.neighbor_len), (cx - hw, top - cfg.neighbor_len)])

    def sense(self, x, y, th, name, rng):
        """초음파 하나: 원뿔을 광선 9개로. 반사가 약한 비스듬한 면(입사각 > 70°)은 모서리가 아니면 무시"""
        car, cfg = self.car, self.cfg
        p = SENSOR_POS[name]
        side = 1.0 if name[0] == 'l' else -1.0
        sx = x + math.cos(th) * p - math.sin(th) * side * car.width / 2
        sy = y + math.sin(th) * p + math.cos(th) * side * car.width / 2
        base = th + side * math.pi / 2
        rmax = 1.64
        best = None
        N = 9
        for i in range(N):
            a = base + math.radians(cfg.us_half_angle) * (2 * i / (N - 1) - 1)
            dx, dy = math.cos(a), math.sin(a)
            for poly in self.parked:
                h = ray_hit(sx, sy, dx, dy, poly, rmax)
                if h is None:
                    continue
                d, inc, corner = h
                if inc > math.radians(70) and not corner:
                    continue
                if best is None or d < best:
                    best = d
        if best is None or rng.random() < cfg.us_dropout:
            return None
        d = best + rng.gauss(0, cfg.us_noise)
        return math.floor(d * 100) / 100.0     # 펌웨어: 정수 cm(버림)


SENSOR_POS = {}


def steer_settle(a_nom, target, steer_active, cfg, dt=0.005, t_end=3.0):
    """펌웨어 조향 루프(4° 넘으면 움직이기 시작, 3° 안이면 멈춤)를 t_end초 돌린 뒤의 명목 각도"""
    t = 0.0
    while t < t_end:
        err = target - a_nom
        if not steer_active:
            if abs(err) > 4.0:
                steer_active = True
        elif abs(err) <= 3.0:
            steer_active = False
        if steer_active:
            step = cfg.steer_rate * dt
            a_nom += max(-step, min(step, err))
        t += dt
    return a_nom


def effective_radius(cfg, car):
    """직진(0°)에서 오른쪽 끝(-30°) 명령을 줬을 때 실제로 멈추는 각도로 계산한 회전 반경(뒷바퀴 축)"""
    a = steer_settle(0.0, -30.0, False, cfg)
    delta = abs(a * cfg.dmax_deg / 30.0 + cfg.steer_bias_deg)   # 실제 차에서 재므로 치우침도 들어감
    return car.wheelbase / math.tan(math.radians(delta))


def run(cfg: SimCfg, params: ParkParams = None):
    car = Car()
    rng = random.Random(cfg.seed)
    p = params or ParkParams()
    # 제어기에 주는 '실측값': 학생이 STN -1000(오른쪽 끝) 명령으로 원을 그려 재는 것과 같게,
    # 펌웨어 히스테리시스 때문에 끝까지 다 안 돌아간 실제 각도로 반경을 정한다
    R_true = effective_radius(cfg, car)
    p.turning_radius = R_true + cfg.err_R
    p.v_park = cfg.v_true * (1 + cfg.err_v)
    p.v_park_rev = cfg.v_true * cfg.rev_speed_ratio * (1 + cfg.err_v)   # 후진 속도도 따로 잰 값
    # 90° 회전 시간도 따로 잰 값(참값 × (1+오차))을 준다. 후진은 후진 속도로
    t90 = R_true * math.pi / 2 / cfg.v_true
    p.turn_time_rev = t90 / cfg.rev_speed_ratio * (1 + cfg.err_T)
    p.turn_time_fwd = t90 * (1 + cfg.err_T)
    p.wheelbase, p.width = car.wheelbase, car.width
    p.front_overhang = car.length - car.wheelbase - car.rear_overhang
    p.rear_overhang = car.rear_overhang
    p.cmd_latency_s = cfg.cmd_latency
    p.neighbor_front_inset = cfg.neighbor_inset
    SENSOR_POS.update({'lf': p.us_x_front, 'rf': p.us_x_front, 'lm': p.us_x_mid, 'rm': p.us_x_mid,
                       'lr': p.us_x_rear, 'rr': p.us_x_rear})
    world = World(cfg, car)
    fsm = ParkFSM(p)

    # 출발 자세
    fx, fy = STARTS[cfg.start]
    th = math.radians(cfg.heading0_deg)
    x = fx - car.wheelbase * math.cos(th) - car.track / 2 * math.sin(th)
    y = fy + car.track / 2 * math.cos(th) - car.wheelbase * math.sin(th)
    v = 0.0
    a_nom = cfg.a0_deg          # 펌웨어 명목 조향각(°)
    steer_active = False
    dt = 0.005
    t = 0.0
    queue = []                  # (적용 시각, speed, stn)
    applied = (0.0, 0.0)
    fsm.start(0.0)
    next_ctrl = 0.0
    us_order = ['lf', 'rf', 'lm', 'rm', 'lr', 'rr']
    us_i = 0
    us_next = 0.03
    us_vals = {}
    pending_line = None
    min_clear = 9.9
    collided = False
    col_state = None
    traj = []
    slog = []
    parked_eval = None
    line_events = 0
    prev_in = None
    out_cross = None
    done_t = None
    front_from_rear = car.length - car.rear_overhang

    def wheels(x, y, th):
        c, s = math.cos(th), math.sin(th)
        res = []
        for ax in (0.0, car.wheelbase):
            for sd in (car.track / 2, -car.track / 2):
                res.append((x + c * ax - s * sd, y + s * ax + c * sd))
        return res

    def which_cell(px, py):
        if py > 0:
            return 'aisle'
        for k, cx in enumerate(SLOT_CX):
            if abs(px - cx) <= SLOT_W / 2 and py >= -SLOT_D:
                return k
        return 'line'

    while t < cfg.t_max:
        # --- 제어 20Hz
        if t >= next_ctrl - 1e-9:
            sp, stn = fsm.step(t)
            if cfg.record:
                slog.append((t, fsm.s, x, y, th))
            queue.append((t + cfg.cmd_latency + rng.uniform(0, 0.05), sp, stn))
            next_ctrl += 0.05
            if fsm.state in ('DONE', 'FAIL') and done_t is None:
                done_t = t
        while queue and queue[0][0] <= t:
            applied = (queue[0][1], queue[0][2])
            queue.pop(0)
        sp_cmd, stn_cmd = applied
        # --- 초음파 (30ms마다 하나)
        if t >= us_next - 1e-9:
            name = us_order[us_i]
            us_vals[name] = world.sense(x, y, th, name, rng)
            us_i += 1
            us_next += 0.03
            if us_i == 6:
                us_i = 0
                pending_line = (t + 0.005, dict(us_vals))
        if pending_line and t >= pending_line[0]:
            fsm.on_ranges(t, pending_line[1])
            pending_line = None
        # --- 조향: 펌웨어 히스테리시스
        target = max(-30.0, min(30.0, stn_cmd * 30.0 / 1000.0))
        err = target - a_nom
        if not steer_active:
            if abs(err) > 4.0:
                steer_active = True
        elif abs(err) <= 3.0:
            steer_active = False
        if steer_active:
            step = cfg.steer_rate * dt
            a_nom += max(-step, min(step, err))
        delta = math.radians(a_nom * cfg.dmax_deg / 30.0 + cfg.steer_bias_deg)
        # --- 구동
        v_tgt = sp_cmd / p.park_speed * cfg.v_true
        if v_tgt < 0:
            v_tgt *= cfg.rev_speed_ratio
        v += (v_tgt - v) * (dt / cfg.tau)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += v * math.tan(delta) / car.wheelbase * dt
        t += dt
        # --- 평가
        body = rect_poly(x, y, th, front_from_rear, car.rear_overhang, car.width / 2)
        for poly in world.parked:
            dd = poly_dist(body, poly)
            min_clear = min(min_clear, dd)
            if dd <= 0:
                if not collided:
                    col_state = fsm.state
                collided = True
        ws = wheels(x, y, th)
        cells = tuple(which_cell(px, py) for px, py in ws)
        if prev_in is not None:
            for a, b in zip(prev_in, cells):
                if a != b and 'aisle' not in (a, b):
                    line_events += 1
        prev_in = cells
        if fsm.state == 'PARKED' and parked_eval is None:
            corners = rect_poly(x, y, th, front_from_rear, car.rear_overhang, car.width / 2)
            cx = SLOT_CX[cfg.slot]
            wheels_in = all(abs(px - cx) <= SLOT_W / 2 and -SLOT_D <= py <= 0 for px, py in ws)
            front_in = all(py < 0 for px, py in corners[:2])
            rear_in = all(py > -SLOT_D - LINE_W for px, py in corners[2:])
            hd = math.degrees(th) - 90.0
            parked_eval = dict(ok=wheels_in and front_in and rear_in, wheels_in=wheels_in, front_in=front_in,
                               rear_in=rear_in, lat_err=x - cx, heading_err=hd,
                               front_depth=-max(py for _, py in corners[:2]), t=t)
        fax = x + car.wheelbase * math.cos(th)
        fay = y + car.wheelbase * math.sin(th)
        if out_cross is None and fax >= OUT_X:
            out_cross = (t, fay)
        if cfg.record and int(t / dt) % 10 == 0:
            traj.append((t, x, y, th, fsm.state, delta))
        if done_t is not None and t > done_t + 1.5:
            break

    front_end_x = x + front_from_rear * math.cos(th)
    res = dict(
        state=fsm.state, fail=fsm.fail_reason, t_end=done_t, collided=collided, col_state=col_state, min_clear=min_clear,
        parked=parked_eval, line_events=line_events, out_cross=out_cross,
        out_ok=out_cross is not None and OUT_Y[0] <= out_cross[1] <= OUT_Y[1],
        stop_x=front_end_x, overshoot_ok=front_end_x < TRACK_EDGE_X, gap=fsm.gap, log=fsm.log,
        traj=traj, world=world, R_true=R_true, slog=slog, fsm=fsm)
    # 성공 = 끝까지(DONE) + 충돌 없음 + 칸 안에 주차 + OUT 선 통과. 자동 정지 위치가 트랙 경계를 넘는지(overshoot_ok)는
    # 따로 센다(규정상 팀장이 OUT 통과 뒤 키로 세움)
    res['success'] = bool(fsm.state == 'DONE' and not collided and parked_eval and parked_eval['ok']
                          and res['out_ok'])
    return res


# ----------------------------------------------------------------------------- 그림
def plot(res, cfg, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    plt.rcParams['font.family'] = ['Noto Sans CJK KR', 'Noto Sans CJK JP', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    car = Car()
    fig, ax = plt.subplots(figsize=(11, 5.2))
    for k, cx in enumerate(SLOT_CX):
        ax.add_patch(Rectangle((cx - SLOT_W / 2, -SLOT_D), SLOT_W, SLOT_D, fill=False, ec='#999', lw=1))
        ax.text(cx, -SLOT_D - 0.12, f'칸 {k + 1}', ha='center', fontsize=9, color='#666')
    for poly in res['world'].parked:
        ax.add_patch(Polygon(poly, closed=True, fc='#bbb', ec='#555'))
    ax.axvline(0, color='#c0392b', lw=1); ax.text(0.03, 1.9, 'IN', color='#c0392b')
    ax.plot([OUT_X, OUT_X], list(OUT_Y), color='#2e86c1', lw=2); ax.text(OUT_X + 0.05, 1.7, 'OUT', color='#2e86c1')
    fr = car.length - car.rear_overhang
    tr = res['traj']
    xs = [r[1] for r in tr]; ys = [r[2] for r in tr]
    ax.plot(xs, ys, color='#1f77b4', lw=1.2, label='뒷바퀴 축 가운데')
    last = None
    for i, (t, x, y, th, st, d) in enumerate(tr):
        if st != last or i == len(tr) - 1:
            ax.add_patch(Polygon(rect_poly(x, y, th, fr, car.rear_overhang, car.width / 2), closed=True,
                                 fill=False, ec='#e67e22', lw=0.8))
            last = st
    ax.set_aspect('equal'); ax.set_xlim(-1.4, 9.8); ax.set_ylim(-1.9, 2.3)
    pe = res['parked'] or {}
    ax.set_title(f"칸 {cfg.slot + 1}, 출발 {cfg.start + 1}, δmax {cfg.dmax_deg:.0f}° (R {res['R_true']:.2f} m) — "
                 f"{'성공' if res['success'] else '실패'}; 가로 오차 {pe.get('lat_err', float('nan'))*100:.0f} cm, "
                 f"방향 오차 {pe.get('heading_err', float('nan')):.1f}°", fontsize=10)
    ax.set_xlabel('x (m, IN 선 기준)'); ax.set_ylabel('y (m, 칸 입구선 기준)')
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)


def _one(args):
    cfg, params_kw = args
    r = run(cfg, ParkParams(**(params_kw or {})))
    pe = r['parked'] or {}
    return dict(dmax=cfg.dmax_deg, slot=cfg.slot, start=cfg.start, bias=cfg.steer_bias_deg, ev=cfg.err_v,
                eR=cfg.err_R, eT=cfg.err_T, seed=cfg.seed, inset=cfg.neighbor_inset, filled=cfg.other_slots_filled,
                nw=cfg.neighbor_w, nl=cfg.neighbor_len, beam=cfg.us_half_angle, rev=cfg.rev_speed_ratio,
                tau=cfg.tau, lat_cmd=cfg.cmd_latency,
                ok=r['success'], state=r['state'], col=r['collided'], col_state=r['col_state'],
                out_y=(r['out_cross'][1] if r['out_cross'] else None),
                clear=r['min_clear'], lat=pe.get('lat_err'), hd=pe.get('heading_err'),
                depth=pe.get('front_depth'), park_ok=pe.get('ok'), out_ok=r['out_ok'],
                over_ok=r['overshoot_ok'], lines=r['line_events'], t=r['t_end'], stop_x=r['stop_x'])


def sweep_cfgs(n_seeds=2, insets=(0.0,), biases=(-0.5, 0.0, 0.5)):
    cfgs = []
    for dmax in (20.0, 25.0, 30.0):
        for slot in (1, 2):
            for start in range(4):
                for bias in biases:
                    for (ev, eR, eT) in ((0.0, 0.0, 0.0), (0.05, 0.0, 0.0), (-0.05, 0.0, 0.0), (0.0, 0.05, 0.0),
                                         (0.0, -0.05, 0.0), (0.0, 0.0, 0.03), (0.0, 0.0, -0.03)):
                        for inset in insets:
                            for seed in range(n_seeds):
                                rs = random.Random(seed * 1000 + start * 10 + slot)
                                cfgs.append(SimCfg(slot=slot, start=start, dmax_deg=dmax, steer_bias_deg=bias,
                                                   err_v=ev, err_R=eR, err_T=eT, seed=seed + 100 * start + 7 * slot,
                                                   heading0_deg=rs.uniform(-1.5, 1.5), neighbor_inset=inset,
                                                   a0_deg=rs.uniform(-3.0, 3.0),
                                                   other_slots_filled=bool(seed % 2)))
    return cfgs


def random_cfgs(n=300, seed=1):
    """방해 요소를 무작위로 섞은 조합: 주차 차량 크기, 초음파 퍼짐, 후진 속도 차이, 구동 지연, 누락 등"""
    rs = random.Random(seed)
    cfgs = []
    for i in range(n):
        dmax = rs.uniform(20, 30)
        cfgs.append(SimCfg(slot=rs.choice((1, 2)), start=rs.randrange(4), dmax_deg=dmax,
                           steer_bias_deg=rs.uniform(-0.5, 0.5), err_v=rs.uniform(-0.03, 0.03),
                           err_R=rs.uniform(-0.05, 0.05), err_T=rs.uniform(-0.02, 0.02),
                           neighbor_w=rs.uniform(0.40, 0.60), neighbor_len=rs.uniform(0.90, 1.20),
                           neighbor_inset=rs.uniform(0.0, 0.10), us_half_angle=rs.uniform(10, 20),
                           rev_speed_ratio=rs.uniform(0.92, 1.08), tau=rs.uniform(0.1, 0.4),
                           cmd_latency=rs.uniform(0.06, 0.15), us_dropout=0.05, us_noise=0.015,
                           heading0_deg=rs.uniform(-2, 2), a0_deg=rs.uniform(-3, 3),
                           other_slots_filled=rs.random() < 0.5, seed=10000 + i))
    return cfgs


def run_cfgs(cfgs, params_kw=None, procs=None, verbose=True):
    from multiprocessing import Pool
    with Pool(procs or os.cpu_count()) as pool:
        rows = pool.map(_one, [(c, params_kw) for c in cfgs], chunksize=4)
    if verbose:
        summarize(rows)
    return rows


def sweep(n_seeds=2, verbose=True, params_kw=None, insets=(0.0,), procs=None, biases=(-0.5, 0.0, 0.5)):
    from multiprocessing import Pool
    cfgs = sweep_cfgs(n_seeds, insets, biases)
    with Pool(procs or os.cpu_count()) as pool:
        rows = pool.map(_one, [(c, params_kw) for c in cfgs], chunksize=4)
    if verbose:
        summarize(rows)
    return rows


def summarize(rows):
    n = len(rows)
    ok = sum(r['ok'] for r in rows)
    print(f'성공 {ok}/{n}')
    keys = ('dmax', 'slot', 'start', 'bias', 'ev', 'eR', 'eT', 'inset', 'filled')
    for k in keys:
        vals = sorted({r[k] for r in rows})
        if len(vals) > 8:          # 연속값(무작위 시험)은 건너뜀
            continue
        s = ', '.join(f"{v}: {sum(r['ok'] for r in rows if r[k]==v)}/{sum(1 for r in rows if r[k]==v)}" for v in vals)
        print(f'  {k:6s} {s}')
    lat = [abs(r['lat']) for r in rows if r['lat'] is not None]
    hd = [abs(r['hd']) for r in rows if r['hd'] is not None]
    dep = [r['depth'] for r in rows if r['depth'] is not None]
    if lat:
        print(f"  가로 오차 |cm| 평균 {100*sum(lat)/len(lat):.1f}, 최대 {100*max(lat):.1f}")
        print(f"  방향 오차 |°|  평균 {sum(hd)/len(hd):.1f}, 최대 {max(hd):.1f}")
        print(f"  앞 끝 깊이 cm 최소 {100*min(dep):.0f}, 최대 {100*max(dep):.0f}")
    print(f"  최소 간격(cm) {100*min(r['clear'] for r in rows):.1f}, 충돌 {sum(r['col'] for r in rows)}")
    print(f"  자동 정지가 OUT 뒤 트랙 경계(1.25 m) 안: {sum(r['over_ok'] for r in rows)}/{n}")
    print(f"  선 밟음(바퀴가 다른 칸/선으로) 평균 {sum(r['lines'] for r in rows)/n:.2f}회")
    ts = [r['t'] for r in rows if r['t']]
    if ts:
        print(f"  걸린 시간 s 평균 {sum(ts)/len(ts):.0f}, 최대 {max(ts):.0f}")
    cats = {}
    for r in rows:
        if r['ok']:
            continue
        c = ('충돌@' + str(r['col_state'])) if r['col'] else (('멈춤:' + r['state']) if r['state'] != 'DONE' else
             ('주차칸' if not r['park_ok'] else ('OUT 미통과' if r['out_y'] is None else 'OUT 선 밖')))
        cats[c] = cats.get(c, 0) + 1
    print('  실패 원인', cats)
    fails = [r for r in rows if not r['ok']]
    for r in fails[:12]:
        print('  실패', ' '.join(f"{k}={round(r[k], 2) if isinstance(r[k], float) else r[k]}" for k in
                                ('dmax', 'slot', 'start', 'bias', 'ev', 'eR', 'eT', 'lat', 'hd', 'depth', 'out_y', 'stop_x', 'col_state')))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['one', 'sweep', 'random'])
    ap.add_argument('--slot', type=int, default=3, help='주차할 칸 1~4 (IN 쪽부터)')
    ap.add_argument('--start', type=int, default=1, help='출발 위치 1~4')
    ap.add_argument('--dmax', type=float, default=25.0)
    ap.add_argument('--bias', type=float, default=0.0)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--png', default='park_sim.png')
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--json', default='')
    a = ap.parse_args()
    if a.cmd == 'one':
        cfg = SimCfg(slot=a.slot - 1, start=a.start - 1, dmax_deg=a.dmax, steer_bias_deg=a.bias, seed=a.seed, record=True)
        r = run(cfg)
        for t, m in r['log']:
            print(f'{t:7.2f}  {m}')
        pe = r['parked'] or {}
        print(f"결과: {'성공' if r['success'] else '실패'} | 상태 {r['state']} | 충돌 {'있음' if r['collided'] else '없음'}"
              f" | 최소 간격 {r['min_clear'] * 100:.0f} cm")
        if pe:
            print(f"주차: 가로 오차 {pe['lat_err'] * 100:+.1f} cm, 방향 오차 {pe['heading_err']:+.1f}°, "
                  f"앞 끝 깊이 {pe['front_depth'] * 100:.0f} cm, 칸 안 {'예' if pe['ok'] else '아니오'}")
        if r['out_cross']:
            print(f"OUT 통과: {r['out_cross'][0]:.0f} s, 높이 {r['out_cross'][1]:.2f} m")
        plot(r, cfg, a.png)
        print('그림:', a.png)
    elif a.cmd == 'sweep':
        rows = sweep(a.seeds, insets=(0.0, 0.10))
    else:
        rows = run_cfgs(random_cfgs(300))
    if a.cmd != 'one' and a.json:
        import json
        with open(a.json, 'w') as f:
            json.dump(rows, f)
