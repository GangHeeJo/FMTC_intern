"""11장 코드 만들기 시험: 같은 폴더의 lane_geom.py를 시험한다."""
import numpy as np
from lane_geom import auto_l_min, fit_line, lane_center, side_of, vanishing_point

LEFT = (-0.54, 222.0)      # 10/19 기준 자세의 왼쪽 선 x = -0.54·y + 222
RIGHT = (0.51, 366.0)      # 오른쪽 선 x = 0.51·y + 366


def test_auto_l_min():
    L = np.full((100, 100), 14, np.uint8)
    L[:, :2] = 125                                 # 2 %만 밝은 선
    assert auto_l_min(L) == 80                     # 14 + 0.6 × (125 − 14) = 80.6
    assert auto_l_min(np.full((50, 50), 20, np.uint8)) == 60      # 선이 없으면 l_floor


def test_fit_line():
    ys = np.arange(150, 311, 5).astype(float)
    k, b = fit_line(-0.54 * ys + 222.0, ys)
    assert abs(k + 0.54) < 1e-6 and abs(b - 222.0) < 1e-4
    k, b = fit_line(np.full(20, 300.0), np.arange(100, 120).astype(float))   # 화면에서 똑바로 선 선
    assert abs(k) < 1e-9 and abs(b - 300.0) < 1e-6


def test_fit_line_least_squares():
    ys = np.arange(0, 10).astype(float)
    xs = 2.0 * ys + 5.0
    xs[0] += 6.0
    xs[-1] -= 6.0                                   # 양 끝이 튐
    k, b = fit_line(xs, ys)
    k0, b0 = np.polyfit(ys, xs, 1)
    assert abs(k - k0) < 1e-9 and abs(b - b0) < 1e-6


def test_side_of():
    assert side_of(-0.54) == 'L' and side_of(0.51) == 'R'
    assert side_of(0.25) == 'R' and side_of(-2.0) == 'L'
    assert side_of(0.05) is None and side_of(-0.1) is None       # 거의 세로(보닛 모서리)
    assert side_of(5.0) is None and side_of(-2.5) is None        # 거의 가로(정지선)


def test_lane_center():
    assert abs(lane_center(LEFT, RIGHT) - 289.5) < 1e-6
    assert abs(lane_center(LEFT, None) - 289.5) < 1e-6           # 왼쪽 60 + 459/2
    assert abs(lane_center(None, RIGHT) - 289.5) < 1e-6          # 오른쪽 519 − 459/2
    assert abs(lane_center(None, RIGHT, y_eval=200, lane_width=400.0) - 268.0) < 1e-6
    assert lane_center(None, None) is None


def test_vanishing_point():
    x, y = vanishing_point(LEFT, RIGHT)
    assert abs(y + 137.14) < 0.01 and abs(x - 296.06) < 0.01
    assert vanishing_point((0.5, 10.0), (0.5, 300.0)) is None    # 나란한 두 선은 만나지 않음
