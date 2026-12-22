# 장애물이 차로 안인지 판단하는 lane_gate 시험(그린 도로 화면)
import cv2
import numpy as np
from obs_evade.lane_gate import dash_heading, in_lane, to_ground, to_pixel


def road(offset=0.0, bend=0.0, lines=True):
    """차로 폭 0.85 m 직선(bend=0) 화면. offset = 차로 가운데가 차보다 오른쪽에 있는 거리(m)"""
    img = np.full((480, 640, 3), 40, np.uint8)
    img[:, :, 1] = 38
    if not lines:
        return img
    def draw(right, a0, a1):
        a = np.linspace(a0, a1, 30)
        r = right + offset + bend * a
        side = [[to_pixel(x, y + s) for x, y in zip(a, r)] for s in (-0.025, 0.025)]
        cv2.fillPoly(img, [np.array(side[0] + side[1][::-1], np.float32).astype(np.int32)], (230, 230, 230))
    draw(0.425, 0.0, 2.6)
    draw(-1.275, 0.0, 2.6)
    draw(-0.425, 0.4, 0.9)
    draw(-0.425, 1.4, 1.9)
    return img


def obstacle(right, half=0.15):
    return np.full(20, 1.45), right + np.linspace(-half, half, 20)


def test_projection_round_trip():
    a, r = to_ground(*to_pixel(1.2, -0.3))
    assert abs(a - 1.2) < 1e-6 and abs(r + 0.3) < 1e-6


def test_lane2():
    assert in_lane(road(), *obstacle(0.0))[0] is True
    assert in_lane(road(), *obstacle(-0.8))[0] is False     # 1차선
    assert in_lane(road(), *obstacle(0.8))[0] is False      # 트랙 밖
    assert in_lane(road(-0.35), *obstacle(-0.35))[0] is True    # 차가 치우쳐 있어도 차로 안이면 회피
    assert in_lane(road(0.55), *obstacle(-0.25))[0] is False    # 차가 점선을 넘었고 장애물은 1차선


def test_lane1():
    # 1차선 가운데를 달리면 2차선 가운데는 오른쪽 0.85 m
    assert in_lane(road(0.85), *obstacle(0.0), lane=1)[0] is True
    assert in_lane(road(0.85), *obstacle(0.8), lane=1)[0] is False


def test_unknown_without_lines():
    assert in_lane(road(lines=False), *obstacle(0.0))[0] is None


def test_dash_heading():
    assert abs(dash_heading(road())) < 0.05
    assert dash_heading(road(bend=0.3)) > 0.2
    assert dash_heading(road(bend=-0.3)) < -0.2
    assert dash_heading(road(lines=False)) is None
