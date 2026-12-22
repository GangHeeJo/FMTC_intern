# 카메라로 넘기는 차선 변경(lane_pose) 시험: 시작 각도·위치·속도가 달라도 새 차로 가운데 근처에서 정면을 봐야 함
import os
import sys

import pytest
from obs_evade.lane_gate import LIDAR_AHEAD

sys.path.insert(0, os.path.dirname(__file__))
from change_sim import CAM_X, keep, run  # noqa: E402


@pytest.mark.parametrize('speed', [0.3, 0.41, 0.5])
@pytest.mark.parametrize('deg0,y0', [(-16, -0.25), (-16, -0.55), (-9, -0.42), (0, -0.42), (8, -0.42)])
def test_to_lane1(deg0, y0, speed):
    r = run(1, y0, deg0, speed=speed, ox=CAM_X + LIDAR_AHEAD + 1.45)
    assert abs(r['deg']) < 8 and 0.29 < r['y'] < 0.53, r['why']
    assert r['near'] > 0.10 and r['max_y'] < 0.62


@pytest.mark.parametrize('deg0,y0', [(-6, 0.2), (0, 0.42), (6, 0.5)])
def test_back_to_lane2(deg0, y0):
    r = run(-1, y0, deg0)
    assert abs(r['deg']) < 8 and -0.53 < r['y'] < -0.29 and r['min_y'] > -0.62


def test_time_fallback_when_blind():
    r = run(1, -0.42, 0, blind=True)
    assert 5.5 < r['t'] < 6.1 and '시간' in r['why']


@pytest.mark.parametrize('y0,deg0', [(0.57, 4), (0.57, -10), (0.3, 5), (0.425, 0)])
def test_keep_lane1_center(y0, deg0):
    t, deg, y = keep(y0, deg0)[-1]
    assert abs(deg) < 5 and abs(y - 0.425) < 0.06
