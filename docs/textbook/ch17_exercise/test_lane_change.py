"""17장 코드 만들기 시험: 같은 폴더의 lane_change.py를 시험한다."""
from lane_change import Stepper, phase_done, pick_line, steer

TO1_K = (-2.0, -0.3)                    # 2→1: 1차선 왼쪽 실선(화면에서 왼쪽으로 기움)


def test_pick_line_longest_in_range():
    lines = [(150.0, -1.2, 300.0), (40.0, -1.6, 420.0), (520.0, 0.5, 600.0), (90.0, -0.1, 500.0), (60.0, -1.0, 200.0)]
    assert pick_line(lines, TO1_K) == (40.0, -1.6)           # 기울기 범위 안에서 가장 긴 것
    assert pick_line(lines, (0.3, 2.0)) == (520.0, 0.5)
    assert pick_line([(60.0, -1.0, 200.0)], TO1_K) is None   # 짧은 선(250 미만)은 안 씀
    assert pick_line([], TO1_K) is None


def test_phase_done_direction_and_last():
    assert phase_done(-90.0, -1.6, -95.0, +1)                # x ≥ -95
    assert not phase_done(-100.0, -1.6, -95.0, +1)
    assert phase_done(90.0, -1.3, 95.0, -1)                  # x ≤ 95
    assert not phase_done(120.0, -1.3, 95.0, -1)
    assert phase_done(120.0, -0.55, 95.0, -1, last=True, k_end=-0.61)       # 머리가 먼저 정면을 봄
    assert not phase_done(120.0, -0.55, 95.0, -1, last=False, k_end=-0.61)
    assert not phase_done(120.0, -0.70, 95.0, -1, last=True, k_end=-0.61)


def test_stepper_needs_min_time_and_two_frames():
    s = Stepper([2.3, 2.0, 2.5], [1.5, 1.0, 1.0])
    assert s.update(1.0, True) is None and s.update(1.1, True) is None   # 1.5초 전에는 안 넘김
    assert s.update(1.5, True) is None                                   # 1번째 맞음
    assert s.update(1.6, True) == '조건' and s.phase == 1                 # 2번 연달아
    assert s.update(2.7, True) is None and s.update(2.8, False) is None   # 끊기면 처음부터
    assert s.update(2.9, True) is None and s.update(3.0, True) == '조건'


def test_stepper_timeout_and_done():
    s = Stepper([2.3, 2.0, 2.5], [1.5, 1.0, 1.0])
    assert s.update(3.25, False) is None
    assert s.update(3.35, False) == '시간 초과' and s.phase == 1        # 2.3 + 1.0초 지남
    assert s.update(6.3, False) is None
    assert s.update(6.4, False) == '시간 초과'                           # 2.0 + 1.0초 지남
    assert s.update(9.95, False) == '시간 초과' and s.done
    assert s.update(10.0, True) is None


def test_steer_sign():
    assert steer('TO_LANE1', 0) == 1000.0 and steer('TO_LANE1', 2) == -1000.0
    assert steer('TO_LANE2', 0) == -1000.0 and steer('TO_LANE2', 2) == 1000.0
    assert steer('TO_LANE1', 1) == 0.0
