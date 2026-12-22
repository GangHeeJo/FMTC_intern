# 차선을 따라 휘는 감지 구역(lane_mask): 그린 직선 도로에서 내 차로의 점만 골라야 함
import math
import os
import sys

import numpy as np
from obs_evade.lane_pose import lane_mask

sys.path.insert(0, os.path.dirname(__file__))
from change_sim import render  # noqa: E402

AHEAD = np.full(3, 1.4)


def test_lane2_only():
    img = render(0.0, -0.425, 0.0)
    assert list(lane_mask(img, AHEAD, np.array([0.0, -0.85, 0.75]))) == [True, False, False]


def test_follows_lane_when_car_is_turned():
    # 차가 오른쪽으로 12도 틀어져 있으면 차로는 앞에서 왼쪽으로 감
    th = math.radians(-12)
    img = render(0.0, -0.425 - 0.45 * math.sin(th), th)
    left = -math.tan(math.radians(12)) * 1.9
    assert list(lane_mask(img, AHEAD, np.array([left, left - 0.85, left + 0.75]))) == [True, False, False]


def test_unknown_without_lines():
    assert lane_mask(np.full((480, 640, 3), 40, np.uint8), AHEAD, np.zeros(3)) is None
