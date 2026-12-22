# 차선 가운데 보정(lane_center) 계산 시험
from steer_net.steer_net import lane_center_target, safe_correction, smooth


def test_no_lane_gives_zero():
    assert lane_center_target(500.0, None, 0.6, 450.0) == 0.0


def test_pulls_toward_reference():
    assert abs(lane_center_target(0.0, 500.0, 0.6, 450.0) - 300.0) < 1e-6
    assert abs(lane_center_target(600.0, 100.0, 0.6, 450.0) + 300.0) < 1e-6


def test_limited():
    assert lane_center_target(-600.0, 750.0, 0.6, 450.0) == 450.0
    assert lane_center_target(600.0, -750.0, 0.6, 450.0) == -450.0


def test_correction_fades_when_lane_lost():
    c = 300.0
    for _ in range(30):
        c = smooth(c, lane_center_target(0.0, None, 0.6, 450.0), 1 / 30, 0.2)
    assert abs(c) < 5.0



def fix(corr, stn=0.0, bend=None, dash=None, edge=None, crosswalk=False):
    return safe_correction(stn, corr, 450.0, bend, dash, edge, crosswalk, 0.1)


def test_nothing_seen_keeps_correction():
    assert fix(300.0) == 300.0 and fix(-300.0) == -300.0


def test_no_correction_on_crosswalk():
    assert fix(430.0, crosswalk=True) == 0.0 and fix(300.0, edge=0.0, crosswalk=True) == 0.0


def test_no_left_when_dash_bends_right():
    assert fix(430.0, bend=0.3) == 0.0 and fix(-300.0, bend=0.3) == -300.0
    assert fix(430.0, bend=-0.5) == 430.0


def test_no_left_when_over_dash():
    assert fix(450.0, dash=-0.2) == 450.0       # 평소
    assert fix(450.0, dash=0.25) == 0.0         # 점선을 넘음
    assert 0.0 < fix(450.0, dash=0.12) < 300.0
    assert fix(-300.0, dash=0.25) == -300.0


def test_full_left_near_right_edge():
    assert abs(fix(60.0, stn=640.0, bend=-0.5, edge=0.1) - 360.0) < 1e-6    # 합이 1000
    assert fix(60.0, stn=640.0, bend=-0.5, edge=0.45) == 60.0
    assert fix(60.0, stn=0.0, bend=0.3, edge=0.1) == 0.0                    # S자에서는 안 함
