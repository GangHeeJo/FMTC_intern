import math

from s1_stack.park_logic import EdgeTracker, ParkFSM, ParkParams


def test_edge_tracker_confirm_and_first_position():
    e = EdgeTracker(near_max=1.4, confirm_n=2)
    assert e.update(0.0, None) is None          # 처음 상태 = far
    assert e.update(0.1, 0.8) is None           # 후보 1
    ev = e.update(0.2, 0.8)                     # 후보 2 → 확정, 위치는 첫 후보
    assert ev == ('near', 0.1, 0.8)
    assert e.update(0.3, None) is None
    assert e.update(0.4, 0.9) is None           # 한 번만 다르면 취소
    assert e.state == 'near'


def run_fsm_with_profile(params, profile, t_end=60.0):
    """profile(s) → rr 거리. 차가 명령대로 정확히 움직인다고 보고 SEARCH~ALIGN만 확인"""
    f = ParkFSM(params)
    f.start(0.0)
    t, s_true, v = 0.0, 0.0, 0.0
    next_us = 0.18
    while t < t_end and f.state not in ('TURN_PREP', 'FAIL'):
        sp, _ = f.step(t)
        v = sp / params.park_speed * params.v_park
        if t >= next_us:
            f.on_ranges(t, {'lf': None, 'lm': None, 'lr': None, 'rf': None, 'rm': None,
                            'rr': profile(s_true)})
            next_us += 0.18
        s_true += v * 0.05
        t += 0.05
    return f, s_true


def test_gap_detect_and_turn_point():
    p = ParkParams(cmd_latency_s=0.0, turning_radius=1.0)
    # 차 있음 [1.0, 2.0), 빈 칸 [2.0, 3.2), 차 있음 [3.2, 4.2) — 센서 위치 기준
    x_s = p.us_x_rear

    def prof(s):
        x = s + x_s
        return 0.8 if (1.0 <= x < 2.0 or 3.2 <= x < 4.2) else None
    f, s_true = run_fsm_with_profile(p, prof)
    assert f.state == 'TURN_PREP'
    s0, s1, w = f.gap
    assert abs(w - 1.2) < 0.06
    # 칸 가운데(x = 2.6)에서 R만큼 더 간 곳에 뒷바퀴 축이 왔을 때 회전 시작 (s = 뒷바퀴 축 x)
    assert abs(f.s_turn - (2.6 + 1.0)) < 0.06
    assert abs(math.degrees(f.psi)) < 1.0


def test_gap_too_narrow_rejected():
    p = ParkParams(cmd_latency_s=0.0)
    x_s = p.us_x_rear

    def prof(s):
        x = s + x_s
        return 0.8 if (1.0 <= x < 2.0 or 2.4 <= x < 3.4) else None
    f, _ = run_fsm_with_profile(p, prof, t_end=60.0)
    assert f.gap is None
    assert any('rejected' in m for _, m in f.log)


def test_heading_from_row():
    """주차된 차 앞면까지 거리가 앞으로 갈수록 늘면 차가 줄에서 멀어지는 방향(+)"""
    p = ParkParams(cmd_latency_s=0.0)
    x_s = p.us_x_rear
    slope = math.tan(math.radians(4.0))

    def prof(s):
        x = s + x_s
        return 0.8 + slope * x if (1.0 <= x < 2.0 or 3.2 <= x < 4.2) else None
    f, _ = run_fsm_with_profile(p, prof)
    assert abs(math.degrees(f.psi) - 4.0) < 1.0
    # 후진 회전은 (90° - psi)만큼
    assert f.turn_rev_t < f.turn_time(False)


def test_turn_time_default_formula():
    p = ParkParams(turning_radius=1.0, v_park=0.2)
    f = ParkFSM(p)
    assert abs(f.turn_time(False) - math.pi / 2 / 0.2) < 1e-9
    p2 = ParkParams(turn_time_rev=9.0)
    assert ParkFSM(p2).turn_time(False) == 9.0


def test_exit_turn_depth_clearance():
    p = ParkParams(turning_radius=1.0, out_target_y=0.95)
    f = ParkFSM(p)
    f.right_gap = [0.52]
    d = f.exit_turn_depth()
    # 원하는 깊이(R - 0.95 = 0.05)가 여유 한도보다 작으면 그대로
    assert abs(d - 0.05) < 1e-9
    f.p.turning_radius = 1.65
    d2 = f.exit_turn_depth()
    # 큰 R: 원하는 깊이 0.70, 한도 = sqrt((R-0.24-0.15)^2 - (R-0.76)^2) ≈ 0.89
    assert abs(d2 - 0.70) < 1e-6


def test_stop_and_steer_while_stationary():
    """핸들은 멈춘 상태에서만 크게 돌린다(TURN_PREP 동안 속도 0)"""
    p = ParkParams()
    f = ParkFSM(p)
    f.start(0.0)
    f.state = 'TURN_PREP'
    f.state_t0 = 0.0
    f.turn_rev_t = 5.0
    for i in range(int((p.stop_settle_s + p.steer_settle_s) / 0.05)):
        sp, stn = f.step(i * 0.05)
        assert sp == 0.0
    assert stn == -p.steer_full      # 오른쪽 끝
