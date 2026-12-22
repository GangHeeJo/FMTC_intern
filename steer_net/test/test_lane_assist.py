"""lane_assist 시험: 오른쪽 차선의 위치에 따라 보정의 방향과 크기가 2024년 race 코드의 식대로 나오는지."""
import cv2
import numpy as np
import pytest

from steer_net.lane_assist import correction_from_lines, is_white, lane_correction, lane_measure, measure_from_lines


def road(x_at_300=None, thick=14):
    """회색 바닥에 흰 선 하나. 선은 y = 300에서 x_at_300을 지나고 기울기(dy/dx)는 2"""
    img = np.full((480, 640, 3), (112, 110, 108), np.uint8)
    if x_at_300 is not None:
        cv2.line(img, (x_at_300 - 90, 120), (x_at_300 + 85, 470), (235, 235, 235), thick, cv2.LINE_AA)
    return img


def segment(x_at_300):
    """그 선 위의 직선 후보 하나(HoughLinesP와 같은 모양의 배열)"""
    return np.array([[[x_at_300 - 50, 200, x_at_300 + 50, 400]]], dtype=np.int32)


# x는 원 코드처럼 소수점 아래를 버린 정수로 읽으므로(int), 보정값은 1픽셀(0.1)까지 달라질 수 있다
ONE_PIXEL = 0.1 + 1e-9


def test_line_at_guide_gives_zero():
    value, count = correction_from_lines(road(550), segment(550))
    assert count == 1
    assert abs(value) <= ONE_PIXEL


def test_line_left_of_guide_steers_left():
    # 선이 기준(550)보다 30픽셀 왼쪽 = 차가 선에 가까움 → 왼쪽(+)으로 30 × 0.1 = 3
    value, count = correction_from_lines(road(520), segment(520))
    assert count == 1
    assert value == pytest.approx(3.0, abs=ONE_PIXEL)


def test_line_right_of_guide_steers_right():
    value, count = correction_from_lines(road(580), segment(580))
    assert count == 1
    assert value == pytest.approx(-3.0, abs=ONE_PIXEL)


def test_correction_is_limited_to_five():
    assert correction_from_lines(road(470), segment(470))[0] == 5.0           # 80픽셀 왼쪽 → 8이 아니라 5
    white = np.full((480, 640, 3), 235, np.uint8)
    far_right = np.array([[[605, 300, 635, 360]]], dtype=np.int32)             # y = 300에서 x = 605 → −5.5
    assert correction_from_lines(white, far_right) == (-5.0, 1)


def test_no_line_or_too_many_lines_gives_zero():
    img = road(550, thick=40)
    assert correction_from_lines(img, None) == (0.0, 0)
    four = np.concatenate([segment(550)] * 4)               # 4개 이상은 횡단보도로 봄
    assert correction_from_lines(img, four) == (0.0, 4)


def test_lines_outside_the_region_are_ignored():
    img = np.full((480, 640, 3), 235, np.uint8)             # 온통 흰 화면: 색 조건은 모두 통과
    left_half = np.array([[[150, 200, 250, 400]]], dtype=np.int32)     # 중점 x = 200 (330보다 왼쪽)
    flat = np.array([[[400, 300, 600, 330]]], dtype=np.int32)          # 기울기 0.15 (0.4보다 작음)
    assert correction_from_lines(img, left_half) == (0.0, 0)
    assert correction_from_lines(img, flat) == (0.0, 0)


def test_dark_line_is_not_a_lane():
    assert correction_from_lines(road(None), segment(550)) == (0.0, 0)   # 흰 선이 없는 바닥


def test_is_white_handles_image_border():
    img = np.full((480, 640, 3), 255, np.uint8)
    assert is_white(img, 320, 240)
    assert not is_white(img, 638, 240)                      # 원 코드는 여기서 예외(관심 영역 조건 때문에 실제로는 오지 않는 입력)
    assert not is_white(img, 1, 240)


def test_whole_pipeline_direction():
    """Canny·Hough까지 거친 전체 계산. 직선 수는 OpenCV 판에 따라 다를 수 있어 방향만 본다"""
    assert lane_correction(road(None)) == (0.0, 0)
    assert lane_correction(road(490))[0] > 2.5              # 선이 왼쪽 → 왼쪽으로
    assert lane_correction(road(610, thick=8))[0] < -2.5    # 선이 오른쪽 → 오른쪽으로


def test_measure_reports_line_position_and_angle():
    """카메라 장착 확인용 값: 차선이 y = 300에서 지나는 x와 화면 가로줄과 이루는 각"""
    _, count, x, angle = measure_from_lines(road(520), segment(520))
    assert count == 1
    assert x == pytest.approx(520, abs=1)
    assert angle == pytest.approx(1.107, abs=0.005)           # 기울기 2 → arctan(2)
    assert measure_from_lines(road(None), None) == (0.0, 0, -1.0, -1.0)
    assert measure_from_lines(road(None), segment(550))[2:] == (-1.0, -1.0)     # 인정한 직선이 없으면 −1


def test_measure_keeps_position_when_too_many_lines():
    img = road(550, thick=40)
    value, count, x, angle = measure_from_lines(img, np.concatenate([segment(550)] * 4))
    assert (value, count) == (0.0, 4)                         # 보정은 0이지만
    assert x == pytest.approx(550, abs=1) and angle > 1.0     # 위치와 각은 알려 준다


def test_lane_measure_matches_lane_correction():
    img = road(490)
    assert lane_measure(img)[:2] == lane_correction(img)
