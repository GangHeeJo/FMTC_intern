"""steer_logic 시험: 분류 → 조향 계산이 2024년 race 코드의 식과 같은지.

    cd ~/s1_ws/src/S1/steer_net && python3 -m pytest -q test
"""
import numpy as np
import pytest

from steer_net.steer_logic import (LaneAverage, SteerFilter, class_from_prob, fuse, steer_to_stn,
                                   to_model_image)


def run_filter(classes):
    f = SteerFilter()
    return [f.push(c) for c in classes]


def test_class_from_prob():
    assert class_from_prob([0.7, 0.2, 0.1]) == 1          # 왼쪽
    assert class_from_prob([0.1, 0.8, 0.1]) == 2          # 가운데
    assert class_from_prob([0.1, 0.2, 0.7]) == 3          # 오른쪽
    with pytest.raises(ValueError):
        class_from_prob([0.5, 0.5])
    with pytest.raises(ValueError):
        class_from_prob([float('nan'), 0.5, 0.5])


def test_filter_waits_for_four_frames():
    assert run_filter([1, 1, 1]) == [None, None, None]     # 원 코드는 여기서 분류 번호를 조향으로 냈다
    assert run_filter([1, 1, 1, 1])[-1] == 16


def test_filter_constant_classes():
    assert run_filter([1] * 6)[3:] == [16, 16, 16]         # 왼쪽만 → +16
    assert run_filter([2] * 6)[3:] == [0, 0, 0]            # 가운데만 → 0
    assert run_filter([3] * 6)[3:] == [-16, -16, -16]      # 오른쪽만 → −16


def test_filter_weights_newest_most():
    # 평균 = (5·c3 + 4·c2 + 2·c1 + c0) / 12, 조향 = round(−16 × 평균 + 32)
    assert run_filter([2, 2, 2, 1])[-1] == 7               # 19/12 → 6.67
    assert run_filter([1, 2, 2, 2])[-1] == 1               # 23/12 → 1.33
    assert run_filter([2, 2, 2, 3])[-1] == -7              # 29/12 → −6.67
    assert run_filter([1, 1, 1, 2])[-1] == 9               # 17/12 → 9.33


def test_filter_slides_one_frame_at_a_time():
    # 가운데로 달리다 왼쪽이 이어짐: 0 → 7 → 12 → 15 → 16
    assert run_filter([2, 2, 2, 2, 1, 1, 1, 1])[3:] == [0, 7, 12, 15, 16]


def test_filter_reset_and_bad_class():
    f = SteerFilter()
    for c in (1, 1, 1, 1):
        f.push(c)
    f.reset()
    assert f.push(1) is None
    with pytest.raises(ValueError):
        f.push(0)


def test_lane_average():
    a = LaneAverage()
    assert a.push(1.0) == 1
    assert a.push(2.0) == 2                                # 1.5 → 2 (파이썬 round: 짝수 쪽)
    assert a.push(4.9) == 3                                # (1 + 2 + 4.9) / 3 = 2.63
    assert a.push(-5.0) == 1                               # 가장 옛 값(1.0)이 빠짐: (2 + 4.9 − 5) / 3 = 0.63
    a.reset()
    assert a.push(0.4) == 0


def test_fuse():
    assert fuse(0, 3) == 3                                 # 모델이 직진일 때만 보정을 더함
    assert fuse(0, -5) == -5
    assert fuse(0, 0) == 0
    assert fuse(7, 3) == 7                                 # 모델이 꺾으라고 하면 보정을 쓰지 않음
    assert fuse(16, 5) == 16
    assert fuse(16, 9) == 17                               # 원 코드에 있는 가지(보정이 ±5로 잘려 실제로는 타지 않음)
    assert fuse(-16, -9) == -17


def test_steer_to_stn():
    assert steer_to_stn(16, 43.6) == pytest.approx(697.6)  # + = 왼쪽
    assert steer_to_stn(-16, 43.6) == pytest.approx(-697.6)
    assert steer_to_stn(16, 43.6, invert=True) == pytest.approx(-697.6)
    assert steer_to_stn(16, 100.0) == 1000.0               # ±stn_max로 자름
    assert steer_to_stn(-17, 100.0, stn_max=800.0) == -800.0
    assert steer_to_stn(0, 43.6) == 0.0


def test_to_model_image():
    small = np.zeros((240, 320, 3), np.uint8)
    assert to_model_image(small).shape == (480, 640, 3)
    full = np.full((480, 640, 3), 7, np.uint8)
    assert to_model_image(full).shape == (480, 640, 3)
    assert to_model_image(full).dtype == np.uint8
    with pytest.raises(ValueError):
        to_model_image(np.zeros((480, 640), np.uint8))
