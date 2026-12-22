"""12장 코드 만들기 시험: 같은 폴더의 steer_law.py를 시험한다."""
from steer_law import LostHold, look_ref, steer_rad, to_stn, wheel_target_deg


def test_look_ref():
    assert abs(look_ref(259.0, 296.0, 200) - 267.47) < 0.01        # 259 + 37 × 100 / 437
    assert abs(look_ref(259.0, 296.0, 300) - 259.0) < 1e-9         # y_eval에서는 guide_x 그대로
    assert abs(look_ref(289.0, 296.0, -137) - 296.0) < 1e-9        # 소실점 높이에서는 guide_vp


def test_steer_rad():
    # 중앙이 기준보다 20 px 오른쪽, 앞쪽 중앙도 기준선보다 10 px 오른쪽 → 오른쪽(+)으로
    ref = 259.0 + 37.0 * 100.0 / 437.0                              # y_look = 200의 기준선 위치
    s = steer_rad(279.0, ref + 10.0, 259.0, 296.0, a=0.002, b=0.004, y_look=200)
    assert abs(s - (0.004 * 20 + 0.002 * 10)) < 1e-9
    assert abs(steer_rad(259.0, ref, 259.0, 296.0, a=0.002, b=0.004, y_look=200)) < 1e-9
    assert abs(steer_rad(249.0, ref - 30.0, 259.0, 296.0, a=0.002, b=0.004, y_look=200) + 0.1) < 1e-9


def test_steer_clip():
    assert steer_rad(459.0, 467.0, 259.0, 296.0, a=0.002, b=0.004, y_look=200) == 0.3
    assert steer_rad(59.0, 67.0, 259.0, 296.0, a=0.002, b=0.004, y_look=200, steer_max=0.25) == -0.25


def test_to_stn():
    assert to_stn(0.08) == -200          # 오른쪽(+rad) → STN 음수
    assert to_stn(-0.3) == 750
    assert to_stn(0.019) == 0            # |−47.5| → −48, 데드존 50 미만
    assert to_stn(0.0201) == -50
    assert to_stn(0.5) == -1000          # ±1000으로 자름


def test_wheel_target_deg():
    assert wheel_target_deg(-200) == -6
    assert wheel_target_deg(-199) == -5  # C 정수 나눗셈: 0 쪽으로 버림
    assert wheel_target_deg(130) == 3
    assert wheel_target_deg(2000) == 30


def test_lost_hold():
    h = LostHold(hold_s=0.5, speed=1.0)
    assert h.update(0.00, 0.10) == (1.0, 0.10)
    assert h.update(0.20, None) == (1.0, 0.10)      # 0.5초 안: 마지막 조향으로 전진
    assert h.update(0.50, None) == (1.0, 0.10)
    assert h.update(0.60, None) == (0.0, 0.0)       # 넘으면 정지, 조향 가운데
    assert h.update(0.70, -0.05) == (1.0, -0.05)    # 다시 찾으면 바로 이어 감
    assert LostHold(0.5, 1.0).update(0.0, None) == (0.0, 0.0)   # 처음부터 못 찾음
