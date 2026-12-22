#!/usr/bin/env python3
"""park_logic: 후진 수직 주차 상태 기계(ROS와 상관없는 순수 파이썬).

park_mission 노드가 이 파일의 ParkFSM을 20Hz로 돌린다. ROS 없이도 돌기 때문에
시뮬레이터(scripts/park_sim/park_sim.py)와 pytest로 그대로 시험할 수 있다.

좌표와 부호 (이 파일 전체에서 같음)
  - 차의 기준점은 '뒷바퀴 축 가운데'. 거리는 m, 각도는 rad, 시간은 s.
  - 주차 칸은 차가 IN에서 OUT으로 갈 때 '오른쪽'에 있다(경기 규정집 도면).
  - 조향 명령 STN: + = 왼쪽(S1 기본, obs_evade와 같은 약속). steer_left_sign으로 뒤집을 수 있다.
  - 속도 명령: 0~1 비율(linear.x). serial_sender가 × th_scale 해서 TH로 보낸다. 음수 = 후진.
  - s: 출발한 뒤 뒷바퀴 축이 간 거리(앞 +, 뒤 -). 바퀴 회전 센서가 없으므로 '명령 속도 × 시간'으로 계산.

하는 일(상태 순서)
  START_PREP    선 채로 핸들을 오른쪽으로 조금 돌렸다가 가운데로(아래 '조향 데드밴드' 참고)
  SEARCH        천천히 앞으로 가며 오른쪽 초음파로 '주차된 차 → 빈 칸 → 주차된 차'를 찾는다
  ALIGN_*       빈 칸 가운데 + 회전 반경만큼 지난 곳까지 더 가거나(지나쳤으면 물러나) 선다
  TURN_PREP     선 채로 핸들을 오른쪽 끝까지
  REVERSE_TURN  오른쪽 끝 조향으로 90°만큼 후진(시간으로)
  STRAIGHT_PREP 선 채로 핸들을 가운데로
  REVERSE_IN    양옆 차와의 거리로 가운데를 맞추며 곧게 후진
  PARKED        정차(규정: 2초 이상 서 있다가 10초 안에 출발). 서 있는 동안 핸들 가운데 다시 맞춤
  EXIT_OUT      칸에서 곧게 앞으로 나옴
  EXIT_PREP     선 채로 핸들 오른쪽 끝
  EXIT_TURN     오른쪽 끝 조향으로 90° 전진(OUT 쪽으로)
  EXIT_RUN_PREP 선 채로 핸들 가운데
  EXIT_RUN      OUT 선을 지날 때까지 곧게 전진
  DONE / FAIL   정지

조향 데드밴드(펌웨어 S1.ino)
  아두이노는 목표 각도와 4° 넘게 차이 나야 핸들을 움직이고, 3° 안으로 들어오면 멈춘다.
  그래서 오른쪽 끝에서 '가운데(0°)'로 오면 약 -3°(아직 오른쪽)에서 멈춘다. 곧게 가려면
  오른쪽에서 올 때는 center_comp만큼 왼쪽을 목표로 준다(STN 100 ≈ 3°). 늘 같은 쪽에서 가운데로
  오도록 START_PREP·PARKED에서 오른쪽으로 한 번 돌렸다가 가운데로 온다.
"""
import math
from collections import deque
from dataclasses import dataclass, field, fields

# 초음파 이름. 순서는 아두이노가 보내는 "US:lf,lm,lr,rf,rm,rr" 순서와 같다
SENSORS = ('lf', 'lm', 'lr', 'rf', 'rm', 'rr')


@dataclass
class ParkParams:
    # ---- 차량 치수 (m). 실측해서 맞춘다 ----
    wheelbase: float = 0.54          # 앞바퀴 축 ~ 뒷바퀴 축
    width: float = 0.48              # 차 폭 (초음파 센서는 옆면에 붙어 있다고 봄)
    front_overhang: float = 0.27     # 앞바퀴 축 ~ 차 앞 끝
    rear_overhang: float = 0.22      # 뒷바퀴 축 ~ 차 뒤 끝
    # 초음파 센서의 앞뒤 위치: 뒷바퀴 축에서 앞쪽(+)으로 잰 거리
    us_x_front: float = 0.76         # lf, rf
    us_x_mid: float = 0.30           # lm, rm
    us_x_rear: float = -0.17         # lr, rr
    beam_half_angle_deg: float = 15.0   # 초음파가 퍼지는 반각(HC-SR04 약 15°)

    # ---- 실측으로 맞추는 주행 값 ----
    park_speed: float = 0.7          # 주차 중 속도 명령(0~1). th_scale 450이면 TH 315 → PWM 57
    v_park: float = 0.15             # park_speed로 앞으로 달릴 때 실제 속도(m/s)
    v_park_rev: float = 0.0          # 같은 명령으로 후진할 때 속도(m/s). 0이면 v_park와 같다고 봄
    turning_radius: float = 0.94     # 오른쪽 끝(STN -1000)에서 뒷바퀴 축 가운데가 그리는 원의 반지름(m)
    turn_time_rev: float = 0.0       # 후진 90° 회전 시간(s). 0이면 R × π/2 ÷ v_park
    turn_time_fwd: float = 0.0       # 전진 90° 회전 시간(s). 0이면 같은 식
    steer_full: float = 1000.0       # 핸들 끝 STN
    steer_left_sign: float = 1.0     # +STN이 왼쪽이면 1, 오른쪽이면 -1
    stn_trim: float = 0.0            # 곧게 가는 STN(가운데에 정확히 섰을 때 기준)
    center_comp: float = 100.0       # 오른쪽에서 가운데로 올 때 더 주는 STN(데드밴드 3° ≈ 100)
    precenter_stn: float = 400.0     # 가운데 맞추기 전에 오른쪽으로 돌리는 크기(STN, 12°)
    steer_settle_s: float = 1.5      # 선 채로 핸들을 돌리고 기다리는 시간
    stop_settle_s: float = 0.5       # 멈추고(관성) 기다리는 시간
    cmd_latency_s: float = 0.10      # 명령이 바퀴까지 가는 지연(decision_auto 10Hz + cmd_mux 20Hz)

    # ---- 빈 칸 찾기 (SEARCH) ----
    detect_sensor: str = 'rr'        # 빈 칸을 찾는 센서. rr은 한 줄에서 마지막으로 재서 가장 최신
    near_max: float = 1.55           # 이보다 가까우면 '차 있음'(m). 반사파 없음(-1, 약 1.6 m 밖)은 '없음'
    row_band: float = 0.30           # 주차된 차 앞면 줄까지 거리 + 이 값보다 멀면 '없음'(칸 안쪽 깊은 곳·옆 차 뒤 모서리 반사)
    confirm_n: int = 2               # 상태가 바뀌었다고 보려면 연속으로 몇 번 같아야 하는지
    # 빈 칸 폭: 초음파가 퍼져서(반각 a) 양 끝에서 '거리 × tan a'씩 좁게 잰다 → 그만큼 더해서 판단.
    # 빈 칸 하나의 실제 폭은 약 1.4~1.6 m(양옆 차 사이), 주차된 차와 차 사이 틈은 0.6 m 이하
    gap_min: float = 1.00            # 보정한 폭이 이 이상이면 빈 칸(m)
    gap_max: float = 2.60
    align_offset: float = 0.0        # 회전 시작 위치 보정(+면 더 가서 돎). 현장 시험으로 맞춤
    clear_min: float = 0.20          # 후진 회전 때 OUT 쪽 옆 차 모서리와 둘 여유(m)
    clear_shift_max: float = 0.15    # 여유가 모자랄 때 일찍 돌 수 있는 최대 거리(m)
    search_max_dist: float = 7.0     # 이만큼 가도 못 찾으면 FAIL

    # ---- 칸 안으로 (REVERSE_IN) ----
    neighbor_front_inset: float = 0.0   # 양옆 주차 차량 앞면이 칸 입구선보다 안쪽으로 들어간 거리(m)
    front_inset_target: float = 0.23    # 주차 후 내 차 앞 끝이 입구선보다 안쪽에 있을 거리(m). 0~0.47 사이 가운데
    in_slot_near_max: float = 0.80      # 칸 안에서 옆 차까지 거리로 쓸 최대값(m)
    k_center: float = 2500.0            # 가운데 맞춤 이득(STN/m)
    k_heading: float = 5000.0           # 방향 맞춤 이득(STN/rad). 짧은 거리에서 방향을 먼저 바로잡도록 가운데 맞춤보다 크게
    center_max: float = 600.0           # 맞춤 조향 한도(STN)
    straight_max_extra: float = 0.20    # 계산 거리보다 더 후진할 수 있는 한도(m)

    # ---- 정차와 출차 ----
    park_hold_s: float = 3.0         # 규정: 2초 이상 정차, 2~10초 사이에 출발
    guard_dist: float = 0.10         # 움직이는 동안 옆 초음파가 이보다 가까우면 즉시 멈춤(FAIL). 0이면 안 씀
    out_target_y: float = 0.95       # 나갈 때 차 중심선이 지날 높이(입구선에서 m). OUT 선(길이 1.475 m)의 가운데
    exit_clearance: float = 0.15     # 나가며 돌 때 오른쪽 주차 차량 모서리와 둘 여유(m). guard_dist보다 크게
    # 경기장 배치(규정집 도면, IN 선 기준 m). 찾은 빈 칸을 가장 가까운 칸 가운데로 맞춰 OUT까지 거리를 계산
    slot_centers: list = field(default_factory=lambda: [1.5, 2.5, 3.5, 4.5])
    out_line_x: float = 8.30
    start_front_axle_x: float = -0.38   # 출발 때 앞바퀴 축의 x(출발 4곳 평균, IN 선 뒤가 -)
    snap_tol: float = 0.45           # 칸 가운데로 맞출 때 허용 차이(m). 출발 위치 ±0.165 + 속도 오차 5 %×4.5 m 안
    out_margin: float = 0.60         # 앞바퀴 축이 OUT 선을 이만큼 지나서 선다(m). 규정상 팀장이 OUT 통과 뒤 키로 세우므로 늦은 쪽으로

    @classmethod
    def from_dict(cls, d):
        """dict에서 아는 이름만 골라 만든다(모르는 이름은 무시)"""
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in d.items() if k in names})


class EdgeTracker:
    """센서 하나의 '가까움(near)/멂(far)' 상태. confirm_n번 연속 같은 값이 나와야 바꾸고,
    바뀐 위치는 '처음 다르게 나온 측정'의 위치로 기록한다(확인하느라 늦어진 만큼을 빼기 위해)."""

    def __init__(self, near_max, confirm_n):
        self.near_max = near_max
        self.confirm_n = max(1, int(confirm_n))
        self.state = None          # 'near' | 'far' | None(아직 모름)
        self.pending = []          # 새 상태 후보들 [(s, d)]

    def classify(self, d):
        return 'near' if (d is not None and 0.0 < d < self.near_max) else 'far'

    def update(self, s, d):
        """측정 하나를 넣는다. 상태가 바뀌면 (새 상태, 바뀐 위치 s, 그 측정 거리) 반환, 아니면 None"""
        c = self.classify(d)
        if self.state is None:
            self.state = c
            return None
        if c == self.state:
            self.pending = []
            return None
        self.pending.append((s, d))
        if len(self.pending) >= self.confirm_n:
            s0, d0 = self.pending[0]
            self.state = c
            self.pending = []
            return (c, s0, d0)
        return None


class ParkFSM:
    """주차 상태 기계. 사용법:
        fsm = ParkFSM(ParkParams())
        fsm.start(t)                       # 출발
        fsm.on_ranges(t, {'lf':0.3, ...})  # 초음파 한 줄 받을 때마다 (m, 반사파 없으면 None)
        speed, stn = fsm.step(t)           # 20Hz. speed: -1~1 (음수 후진), stn: 조향
    """

    # 한 줄 안에서 각 센서를 잰 순서(lf, rf, lm, rm, lr, rr, 30ms 간격) → 줄을 받은 시각보다 얼마나 전에 쟀는지
    SENSOR_AGE = {'lf': 0.15, 'rf': 0.12, 'lm': 0.09, 'rm': 0.06, 'lr': 0.03, 'rr': 0.0}

    def __init__(self, params: ParkParams):
        self.p = params
        self.reset()

    # ------------------------------------------------------------------ 공통
    def reset(self):
        self.state = 'IDLE'
        self.state_t0 = 0.0
        self.s = 0.0
        self.s_hist = deque(maxlen=200)
        self.last_t = None
        self.cmd_speed = 0.0
        self.cmd_stn = 0.0
        self.ranges = {k: None for k in SENSORS}
        self.edge = EdgeTracker(self.p.near_max, self.p.confirm_n)
        self.near_seen = False     # SEARCH: 빈 칸 앞에 '차 있음' 구간이 있었는지
        self.far_start_s = None
        self.row_pts = []          # SEARCH·ALIGN: (구간 번호, s, 거리) — 주차된 차 앞면까지 거리 기록
        self.row_seg = 0           # '차 있음' 구간 번호
        self.psi = 0.0             # 주차된 차 앞면 줄에 대한 내 차 방향(rad, + = 앞이 왼쪽=줄에서 멀어짐)
        self.side_d = 0.9          # 회전 시작 때 옆면 ~ 주차된 차 앞면 거리(m)
        self.gap = None            # 찾은 빈 칸 (s_start, s_end, 측정 폭)
        self.gap_half = 0.75       # 칸 가운데 ~ 옆 차 옆면(퍼짐 보정한 폭의 절반)
        self.gap_center_x = None   # 빈 칸 가운데 x(IN 선 기준, 도면 칸 가운데로 맞춘 값)
        self.s_turn0 = None        # 회전 시작 위치(s), 방향 보정 전
        self.s_turn = None         # 회전 시작 위치(s)
        self.turn_rev_t = None     # 방향 오차만큼 늘이거나 줄인 후진 회전 시간
        self.s_mark = 0.0          # 각 단계 시작 위치
        self.s_geo = None          # 계산으로 정한 곧은 후진 거리
        self.front_far_seen = False
        self.front_near_n = 0
        self.front_first = None
        self.s_in_end = None
        self.exit_out = None
        self.exit_run = None
        self.right_gap = []        # PARKED: 오른쪽 차까지 거리(rf·rm 중 가까운 값) 기록
        self.parked_psi = []       # PARKED: 방향 오차 기록
        self.exit_turn_t = None    # 방향 오차만큼 늘이거나 줄인 전진 회전 시간
        self.from_right = False    # 핸들이 오른쪽에서 가운데로 오는 중인지(center_comp 적용)
        self.log = []              # (t, 메시지) — 노드가 화면에 찍는다
        self.fail_reason = ''

    def turn_time(self, forward):
        t = self.p.turn_time_fwd if forward else self.p.turn_time_rev
        if t > 0:
            return t
        v = self.p.v_park if (forward or self.p.v_park_rev <= 0) else self.p.v_park_rev
        return self.p.turning_radius * (math.pi / 2.0) / max(v, 1e-3)

    def _to(self, t, state, msg=''):
        self.state = state
        self.state_t0 = t
        self.s_mark = self.s
        self.log.append((t, f'{state}' + (f': {msg}' if msg else '')))

    def _right(self, stn=None):
        """오른쪽 조향 STN. stn을 안 주면 끝까지"""
        self.from_right = True
        return -self.p.steer_left_sign * (self.p.steer_full if stn is None else stn)

    def _straight(self):
        """곧게 가는 STN. 오른쪽에서 왔으면 데드밴드만큼 왼쪽을 목표로"""
        comp = self.p.steer_left_sign * self.p.center_comp if self.from_right else 0.0
        return self.p.stn_trim + comp

    def _clamp_u(self, u):
        return max(-self.p.center_max, min(self.p.center_max, u))

    def s_at(self, t):
        """시각 t의 s. 기록 사이는 직선으로 잇는다"""
        if not self.s_hist or t >= self.s_hist[-1][0]:
            return self.s
        prev = None
        for tt, ss in reversed(self.s_hist):
            if tt <= t:
                if prev is None:
                    return ss
                (t1, s1) = prev
                a = (t - tt) / max(t1 - tt, 1e-9)
                return ss + a * (s1 - ss)
            prev = (tt, ss)
        return self.s_hist[0][1]

    def start(self, t):
        self.reset()
        self.last_t = t
        self.s_hist.append((t, 0.0))
        self._to(t, 'START_PREP')

    def on_ranges(self, t, ranges):
        """초음파 한 줄. ranges: 이름 → 거리(m) 또는 None(반사파 없음)"""
        self.ranges = {k: ranges.get(k) for k in SENSORS}
        if self.state == 'SEARCH':
            self._search_edge(t)
        elif self.state == 'ALIGN_FWD':
            self._row_sample(t)
        elif self.state == 'REVERSE_IN':
            self._front_edge(t)

    # ------------------------------------------------------------------ SEARCH
    def _sensor_x(self, name):
        return {'f': self.p.us_x_front, 'm': self.p.us_x_mid, 'r': self.p.us_x_rear}[name[1]]

    def _search_edge(self, t):
        name = self.p.detect_sensor
        d = self.ranges.get(name)
        # 이 센서를 실제로 잰 순간 차가 있던 위치(측정 순서 + 명령 지연만큼 앞당김)
        s_meas = self.s_at(t - self.SENSOR_AGE.get(name, 0.0) - self.p.cmd_latency_s)
        # '차 있음' 기준을 줄까지 거리에 맞춰 좁힘: 빈 칸 안쪽으로 비스듬히 보이는 옆 차의 뒤 모서리(더 멂)는 '없음'으로
        if self.row_pts:
            self.edge.near_max = min(self.p.near_max, self._recent_side(include_current=True) + self.p.row_band)
        ev = self.edge.update(s_meas, d)
        if ev is not None and ev[0] == 'near':
            self.row_seg += 1
        if self.edge.state == 'near' and d is not None and d < self.edge.near_max:
            self.row_pts.append((self.row_seg, s_meas, d))
        if ev is None:
            if self.edge.state == 'near':       # 처음부터 '차 있음'이었던 경우도 '앞에 차가 있었다'로 침
                self.near_seen = True
            return
        kind, s_ev, _ = ev
        if kind == 'far':
            self.far_start_s = s_ev
            return
        # far → near: 빈 칸이 끝남
        if self.far_start_s is not None and self.near_seen:
            width = s_ev - self.far_start_s
            d_side = self._recent_side()
            width_corr = width + 2.0 * d_side * math.tan(math.radians(self.p.beam_half_angle_deg))
            if self.p.gap_min <= width_corr <= self.p.gap_max:
                self.gap_half = 0.5 * width_corr      # 칸 가운데 ~ 옆 차 옆면(대략)
                self._gap_found(t, self.far_start_s, s_ev, width)
            else:
                self.log.append((t, f'gap rejected: measured {width:.2f} m, corrected {width_corr:.2f} m'))
        self.near_seen = True
        self.far_start_s = None

    def _recent_side(self, include_current=False):
        """가장 최근 '차 있음' 구간에서 잰 옆 거리(중앙값). include_current가 False면 지금 구간은 빼고. 없으면 0.9 m"""
        prev = [seg for seg, _, _ in self.row_pts if include_current or seg < self.row_seg]
        if not prev:
            return 0.9
        last = [d for seg, _, d in self.row_pts if seg == prev[-1]]
        return sorted(last)[len(last) // 2]

    def _gap_found(self, t, s0, s1, width):
        p = self.p
        x_s = self._sensor_x(p.detect_sensor)
        center_s = 0.5 * (s0 + s1)      # 센서가 칸 가운데를 지날 때의 s (초음파가 퍼진 효과는 양쪽이 같아 지워짐)
        self.gap = (s0, s1, width)
        self.gap_center_s = center_s
        self.s_turn0 = center_s + x_s + p.turning_radius + p.align_offset
        self._update_turn_point()
        # 빈 칸 가운데의 x(IN 선 기준). OUT까지 남은 거리 계산에만 쓴다. 출발 위치(4곳 중 어디인지 모름)와
        # 속도 오차가 쌓여 있으므로, 도면의 칸 가운데와 snap_tol 안으로 가까울 때만 그 값으로 맞춘다
        # (멀면 1칸을 잘못 고를 수 있어 계산값을 그대로 씀)
        x_est = p.start_front_axle_x - p.wheelbase + x_s + center_s \
            + (p.width / 2.0 + self.side_d) * math.sin(self.psi)
        self.gap_center_x = x_est
        if p.slot_centers:
            near = min(p.slot_centers, key=lambda c: abs(c - x_est))
            if abs(near - x_est) <= p.snap_tol:
                self.gap_center_x = near
        self.log.append((t, f'gap found: width {width:.2f} m, x≈{x_est:.2f} → slot {self.gap_center_x:.2f}, '
                            f'turn at s={self.s_turn:.2f} (now {self.s:.2f}), side {self.side_d:.2f} m, '
                            f'heading {math.degrees(self.psi):+.1f} deg'))

    def _row_sample(self, t):
        """빈 칸을 찾은 뒤(ALIGN_FWD)에도 다음 주차 차량 앞면까지 거리를 계속 모아 방향 추정을 다듬는다"""
        name = self.p.detect_sensor
        d = self.ranges.get(name)
        if d is not None and 0.0 < d < self.p.near_max:
            s_meas = self.s_at(t - self.SENSOR_AGE.get(name, 0.0) - self.p.cmd_latency_s)
            self.row_pts.append((self.row_seg, s_meas, d))
            self._update_turn_point()

    def _row_line(self):
        """주차된 차들의 앞면은 한 줄(칸 입구선)이므로, 차마다 가장 가까운 거리를 이으면 내 차가 그 줄과
        얼마나 비스듬히 가는지 알 수 있다. 반환 (방향 rad, 마지막 점 s, 그 점의 거리)"""
        segs = {}
        for seg, s, d in self.row_pts:
            segs.setdefault(seg, []).append((s, d))
        pts = []
        for seg in sorted(segs):
            v = segs[seg]
            if len(v) < 3:
                continue
            dmin = min(d for _, d in v)
            flat = [(s, d) for s, d in v if d <= dmin + 0.03]      # 정면으로 본 값(모서리를 비스듬히 본 값은 더 김)
            pts.append((sum(s for s, _ in flat) / len(flat), sum(d for _, d in flat) / len(flat)))
        if not pts:
            return 0.0, None, None
        if len(pts) < 2 or pts[-1][0] - pts[-2][0] < 0.6:
            return 0.0, pts[-1][0], pts[-1][1]
        (s1, d1), (s2, d2) = pts[-2], pts[-1]
        psi = math.atan2(d2 - d1, s2 - s1)
        return max(-0.2, min(0.2, psi)), s2, d2

    def _update_turn_point(self):
        """방향 오차(psi)를 반영해 회전 시작 위치와 회전 시간을 다시 계산"""
        p = self.p
        psi, s_last, d_last = self._row_line()
        self.psi = psi
        if d_last is not None:
            # 회전 시작 위치에서의 옆 거리(줄을 따라 비스듬히 가는 만큼 바뀜)
            self.side_d = d_last + (self.s_turn0 - s_last) * math.tan(psi) if self.s_turn0 is not None else d_last
        if self.s_turn0 is None:
            return
        # 비스듬하면 (1) 옆으로 쏜 초음파가 칸 가운데를 앞쪽에서 보고, (2) 90° 돌고 난 x가 R·sin(psi)만큼 밀린다
        self.s_turn = self.s_turn0 + (p.width / 2.0 + self.side_d - p.turning_radius) * math.sin(psi)
        self.s_turn += self._clearance_shift()
        # 후진 회전: 차 방향을 psi에서 90°로 → (90° - psi)만큼만 돈다
        self.turn_rev_t = self.turn_time(False) * (1.0 - psi / (math.pi / 2.0))

    def _clearance_shift(self):
        """후진 회전 동안 OUT 쪽 옆 차의 앞 모서리는 회전 중심(ICR)에서 '안쪽 옆면 반지름(R - 폭/2)'보다
        가까워야 부딪히지 않는다. 회전 반경이 크고 차가 줄에 가까우면 여유가 줄어드므로,
        여유가 clear_min보다 작으면 조금 일찍(최대 clear_shift_max) 돌기 시작한다(대신 칸 가운데에서 IN 쪽으로 약간 치우침).
        반환: s_turn에 더할 값(0 또는 음수)"""
        p = self.p
        R = p.turning_radius
        a = max(0.6, min(0.9, self.gap_half))   # 칸 가운데 ~ OUT 쪽 차 옆면
        dy = R - (self.side_d + p.width / 2.0)          # 회전 중심 ~ 옆 차 앞면 높이 차(옆 거리는 그 앞면까지 잰 값)
        r_lim = R - p.width / 2.0 - p.clear_min
        if r_lim <= abs(dy):
            return -p.clear_shift_max
        dx_ok = math.sqrt(r_lim ** 2 - dy ** 2)          # 모서리가 이 안쪽 x 거리여야 안전
        need = (R - a) - dx_ok                          # >0 이면 그만큼 일찍
        return -min(p.clear_shift_max, max(0.0, need))

    # ------------------------------------------------------------------ REVERSE_IN
    def _front_edge(self, t):
        """곧은 후진 중: 앞 센서(lf/rf)가 처음으로 옆 차를 보면 그때 차 앞 끝이 옆 차 앞면 근처에 온 것"""
        fl, fr = self.ranges.get('lf'), self.ranges.get('rf')
        near = [d for d in (fl, fr) if d is not None and d < self.p.in_slot_near_max]
        if not near:
            self.front_far_seen = True
            self.front_near_n = 0
            return
        if self.s_in_end is not None or not self.front_far_seen:
            return
        age = min(self.SENSOR_AGE['lf'], self.SENSOR_AGE['rf'])
        self.front_near_n += 1
        if self.front_near_n == 1:
            self.front_first = (self.s_at(t - age - self.p.cmd_latency_s), min(near))
        if self.front_near_n < self.p.confirm_n:
            return
        s_ev, d = self.front_first
        p = self.p
        lead = d * math.tan(math.radians(p.beam_half_angle_deg))   # 퍼진 초음파가 옆 차 모서리를 먼저 봄
        front_end_from_sensor = p.wheelbase + p.front_overhang - p.us_x_front
        extra = p.front_inset_target - p.neighbor_front_inset + lead + front_end_from_sensor
        done = self.s_mark - s_ev          # 후진이라 s가 줄어듦 → 신호 때까지 후진한 거리
        self.s_in_end = min(done + extra, self.s_geo + p.straight_max_extra)
        self.log.append((t, f'front sensors see neighbors (d={d:.2f}); reverse {self.s_in_end:.2f} m in total '
                            f'(geo {self.s_geo:.2f})'))

    def _center_u(self):
        """칸 안 곧은 후진의 조향 보정(+ = 왼쪽). 뒤 센서로 가운데, 앞(또는 가운데) 센서와의 차이로 방향.
        후진할 때 왼쪽으로 꺾으면 차 뒤가 왼쪽으로 간다."""
        lim = self.p.in_slot_near_max

        def g(k):
            v = self.ranges.get(k)
            return v if (v is not None and v < lim) else None
        lr, rr = g('lr'), g('rr')
        if lr is None or rr is None:
            return 0.0
        e = 0.5 * (lr - rr)                 # +: 오른쪽 차에 더 가까움 → 뒤를 왼쪽으로
        psi = None                          # +: 차 앞이 왼쪽으로 돌아감 → 뒤는 오른쪽으로 가는 중 → 왼쪽으로
        for pos, x in (('f', self.p.us_x_front), ('m', self.p.us_x_mid)):
            lf, rf = g('l' + pos), g('r' + pos)
            if lf is not None and rf is not None:
                psi = 0.5 * ((lr - lf) + (rf - rr)) / (x - self.p.us_x_rear)
                break
        u = self.p.k_center * e + (self.p.k_heading * psi if psi is not None else 0.0)
        return self._clamp_u(u)

    def _parked_heading(self):
        """선 채로 양옆 차의 긴 옆면을 같은 쪽 센서 두 개로 재서 차의 방향 오차(rad, + = 앞이 왼쪽으로 돎)를 구한다.
        깊이 주차하면 뒤 센서가 옆 차 뒤 끝을 지나 반사가 없을 수 있으므로 앞·가운데, 가운데·뒤 순으로도 본다"""
        lim = self.p.in_slot_near_max
        g = {k: self.ranges.get(k) for k in SENSORS}
        g = {k: v for k, v in g.items() if v is not None and v < lim}
        xs = {'f': self.p.us_x_front, 'm': self.p.us_x_mid, 'r': self.p.us_x_rear}
        for a, b in (('f', 'r'), ('f', 'm'), ('m', 'r')):
            if all(k in g for k in ('l' + a, 'l' + b, 'r' + a, 'r' + b)):
                return 0.5 * ((g['l' + b] - g['l' + a]) + (g['r' + a] - g['r' + b])) / (xs[a] - xs[b])
        return None

    def exit_turn_depth(self):
        """나갈 때 오른쪽으로 돌기 시작할 뒷바퀴 축 깊이(입구선에서 안쪽 +, m).
        돌고 나면 차 중심선 높이 = R - 깊이 이므로 OUT 선 가운데(out_target_y)에 맞추되,
        오른쪽 주차 차량 앞 모서리가 안쪽 옆면이 그리는 원(반지름 R - 폭/2 - 여유) 밖으로 나오지 않을 만큼만 깊게.
        차가 비스듬히(psi) 서 있으면 회전 중심이 그만큼 옮겨지는 것도 넣는다."""
        p = self.p
        R = p.turning_radius
        want = R - p.out_target_y
        g = sorted(self.right_gap)[len(self.right_gap) // 2] if self.right_gap else 0.52
        psi = sorted(self.parked_psi)[len(self.parked_psi) // 2] if self.parked_psi else 0.0
        a = p.width / 2.0 + g                          # 내 중심선 ~ 오른쪽 차 옆면
        r_in = R - p.width / 2.0 - p.exit_clearance    # 안쪽 옆면이 그리는 원(여유 뺌)
        dx = R * math.cos(psi) - a                     # 회전 중심 ~ 옆 차 모서리 가로 거리
        if r_in > abs(dx):
            limit = p.neighbor_front_inset + R * math.sin(psi) + math.sqrt(r_in ** 2 - dx ** 2)
        else:
            limit = p.neighbor_front_inset - 0.05      # 옆 차 앞면보다 바깥에서 돌아야 함
        return max(-0.3, min(want, limit))

    def _guard_hit(self):
        """움직이는 중 옆 센서 중 하나라도 guard_dist보다 가까우면 True(부딪히기 직전)"""
        if self.p.guard_dist <= 0 or self.cmd_speed == 0.0:
            return False
        return any(d is not None and 0.0 < d < self.p.guard_dist for d in self.ranges.values())

    def step(self, t):
        """20Hz로 부른다. 반환 (speed, stn)"""
        if self.last_t is None:
            self.last_t = t
        dt = max(0.0, t - self.last_t)
        self.last_t = t
        # 지난 주기 명령으로 이동 거리 적분(명령 기준)
        v = self.p.v_park if self.cmd_speed >= 0 or self.p.v_park_rev <= 0 else self.p.v_park_rev
        self.s += self.cmd_speed / max(self.p.park_speed, 1e-6) * v * dt
        self.s_hist.append((t, self.s))
        if self.state not in ('IDLE', 'DONE', 'FAIL') and self._guard_hit():
            self.fail_reason = 'too close to a parked car'
            self._to(t, 'FAIL', self.fail_reason)
        sp, stn = self._decide(t)
        stn = max(-self.p.steer_full, min(self.p.steer_full, stn))
        self.cmd_speed, self.cmd_stn = sp, stn
        return sp, stn

    def _precenter(self, el, t0):
        """선 채로: t0~t0+0.8초 오른쪽으로 조금, 그 뒤 가운데(오른쪽에서 오므로 보정 포함)"""
        if el < t0:
            return self._straight()
        if el < t0 + 0.8:
            return self._right(self.p.precenter_stn)
        return self._straight()

    def _decide(self, t):
        p = self.p
        el = t - self.state_t0
        trav = abs(self.s - self.s_mark)     # 이번 단계에서 간 거리
        fwd, rev = p.park_speed, -p.park_speed
        st = self.state
        settle = p.stop_settle_s + p.steer_settle_s

        if st in ('IDLE', 'DONE', 'FAIL'):
            return 0.0, self._straight()

        if st == 'START_PREP':
            if el >= 0.8 + p.steer_settle_s:
                self._to(t, 'SEARCH')
            return 0.0, self._precenter(el, 0.0)

        if st == 'SEARCH':
            if self.s_turn is not None:
                if self.s_turn >= self.s:
                    self._to(t, 'ALIGN_FWD', f'{self.s_turn - self.s:.2f} m more')
                else:
                    self._to(t, 'ALIGN_STOP', f'passed by {self.s - self.s_turn:.2f} m, back up')
                return self._decide(t)
            if self.s > p.search_max_dist:
                self.fail_reason = 'no gap found'
                self._to(t, 'FAIL', self.fail_reason)
                return 0.0, self._straight()
            return fwd, self._straight()

        if st == 'ALIGN_FWD':
            if self.s >= self.s_turn:
                self._to(t, 'TURN_PREP')
                return 0.0, self._straight()
            return fwd, self._straight()

        if st == 'ALIGN_STOP':
            if el >= p.stop_settle_s:
                self._to(t, 'ALIGN_BACK')
            return 0.0, self._straight()

        if st == 'ALIGN_BACK':
            if self.s <= self.s_turn:
                self._to(t, 'TURN_PREP')
                return 0.0, self._straight()
            return rev, self._straight()

        if st == 'TURN_PREP':
            if el >= settle:
                self._to(t, 'REVERSE_TURN', f'{self.turn_rev_t:.1f} s (heading {math.degrees(self.psi):+.1f} deg, '
                                            f'side {self.side_d:.2f} m)')
            return 0.0, (self._right() if el >= p.stop_settle_s else self._straight())

        if st == 'REVERSE_TURN':
            if el >= self.turn_rev_t:
                self._to(t, 'STRAIGHT_PREP')
                return 0.0, self._right()
            return rev, self._right()

        if st == 'STRAIGHT_PREP':
            if el >= settle:
                # 계산 거리: 회전을 마친 뒷바퀴 축 깊이 → 목표 깊이
                c = math.cos(self.psi)
                mouth = (self.side_d + p.width / 2.0) * c - p.neighbor_front_inset   # 회전 시작 때 뒷바퀴 축 ~ 입구선
                depth_after_turn = p.turning_radius * c - mouth
                target_depth = p.front_inset_target + p.front_overhang + p.wheelbase
                self.s_geo = max(0.1, target_depth - depth_after_turn)
                self.front_far_seen = False
                self.front_near_n = 0
                self.s_in_end = None
                self._to(t, 'REVERSE_IN', f'geo {self.s_geo:.2f} m')
            return 0.0, (self._straight() if el >= p.stop_settle_s else self._right())

        if st == 'REVERSE_IN':
            goal = self.s_in_end if self.s_in_end is not None else self.s_geo
            if trav >= goal:
                self._to(t, 'PARKED', f'reversed {trav:.2f} m')
                return 0.0, self._straight()
            u = self._center_u()
            if u != 0.0:
                self.from_right = False      # 보정으로 핸들이 움직였으면 어느 쪽에서 오는지 모름
            return rev, self._straight() + p.steer_left_sign * u

        if st == 'PARKED':
            right = [d for d in (self.ranges.get('rf'), self.ranges.get('rm')) if d is not None and d < p.in_slot_near_max]
            if right:
                self.right_gap.append(min(right))      # 오른쪽 차까지 가장 가까운 거리(앞이 기울었으면 앞쪽이 더 가까움)
            psi = self._parked_heading()
            if psi is not None:
                self.parked_psi.append(psi)
            if el >= p.park_hold_s:
                depth_now = p.front_inset_target + p.front_overhang + p.wheelbase
                turn_depth = self.exit_turn_depth()
                self.exit_out = max(0.0, depth_now - turn_depth)
                self._to(t, 'EXIT_OUT', f'{self.exit_out:.2f} m (turn at depth {turn_depth:.2f})')
            return 0.0, self._precenter(el, p.stop_settle_s)

        if st == 'EXIT_OUT':
            if trav >= self.exit_out:
                self._to(t, 'EXIT_PREP')
                return 0.0, self._straight()
            return fwd, self._straight()

        if st == 'EXIT_PREP':
            if el >= settle:
                # 주차한 차가 칸과 비스듬하면(psi) 그만큼 더/덜 돌아서 OUT 쪽으로 똑바로 향하게
                psi = sorted(self.parked_psi)[len(self.parked_psi) // 2] if self.parked_psi else 0.0
                psi = max(-0.25, min(0.25, psi))
                self.exit_turn_t = self.turn_time(True) * (1.0 + psi / (math.pi / 2.0))
                self._to(t, 'EXIT_TURN', f'{self.exit_turn_t:.1f} s (parked heading {math.degrees(psi):+.1f} deg)')
            return 0.0, (self._right() if el >= p.stop_settle_s else self._straight())

        if st == 'EXIT_TURN':
            if el >= self.exit_turn_t:
                self._to(t, 'EXIT_RUN_PREP')
                return 0.0, self._right()
            return fwd, self._right()

        if st == 'EXIT_RUN_PREP':
            if el >= settle:
                # 전진 회전을 마치면 뒷바퀴 축 x ≈ 칸 가운데 + R, 앞바퀴 축은 + 축간거리(빈 칸을 찾은 위치로 계산)
                x_front = self.gap_center_x + p.turning_radius + p.wheelbase
                self.exit_run = min(8.0, max(0.5, p.out_line_x + p.out_margin - x_front))
                self._to(t, 'EXIT_RUN', f'{self.exit_run:.2f} m (front axle x≈{x_front:.2f})')
            return 0.0, (self._straight() if el >= p.stop_settle_s else self._right())

        if st == 'EXIT_RUN':
            if trav >= self.exit_run:
                self._to(t, 'DONE')
                return 0.0, self._straight()
            return fwd, self._straight()

        return 0.0, self._straight()
