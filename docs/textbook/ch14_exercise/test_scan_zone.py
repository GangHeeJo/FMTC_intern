"""14장 코드 만들기 시험: 같은 폴더의 scan_zone.py를 시험한다."""
import math

import numpy as np

from scan_zone import Consecutive, count_in_box, scan_to_car

INC = 2 * math.pi / 800                       # 한 바퀴 800점
AMIN = math.pi - (799 * 360 / 800) * math.pi / 180   # sllidar_node와 같은 angle_min(약 −3.1337)


def scan_with(points):
    """{번호: 거리} 만 값이 있고 나머지는 inf인 800점 스캔"""
    r = np.full(800, np.inf)
    for i, d in points.items():
        r[i] = d
    return r


def test_directions():
    # 각 = AMIN + i × INC. π(번호 799)는 차 앞, π/2(번호 599)는 차 오른쪽, −π/2(번호 199)는 왼쪽
    ahead, right = scan_to_car(AMIN, INC, scan_with({799: 1.5}))
    assert len(ahead) == 1
    assert math.isclose(ahead[0], 1.5, abs_tol=1e-6) and abs(right[0]) < 1e-6
    ahead, right = scan_to_car(AMIN, INC, scan_with({599: 0.8, 199: 0.6}))
    assert np.allclose(sorted(right), [-0.6, 0.8], atol=1e-3)
    assert np.allclose(ahead, [0.0, 0.0], atol=1e-3)


def test_invalid_points_dropped():
    r = scan_with({799: 1.5, 798: 0.05, 797: 6.0, 796: float('nan'), 795: 0.0})
    ahead, right = scan_to_car(AMIN, INC, r)
    assert len(ahead) == 1                     # 1.5만 남음
    ahead, _ = scan_to_car(AMIN, INC, r, r_max=7.0)
    assert len(ahead) == 2                     # 6.0도 남음


def test_count_boundaries():
    ahead = [1.29, 1.30, 1.31, 1.59, 1.60, 1.45, 1.45, 1.45, 1.45]
    right = [0.0, 0.0, 0.0, 0.0, 0.0, 0.39, -0.39, 0.40, -0.50]
    assert count_in_box(ahead, right, 1.3, 1.6, 0.4) == 4    # 1.31, 1.59, ±0.39 (경계 1.30·1.60·0.40과 왼쪽 0.50은 빠짐)
    assert count_in_box([], [], 1.3, 1.6, 0.4) == 0


def test_count_on_a_real_shaped_scan():
    # 차 앞 1.45 m에 폭 0.48 m 벽: 각 번호의 방향으로 그 벽까지의 거리를 넣음
    r = np.full(800, np.inf)
    theta = AMIN + INC * np.arange(800)
    ahead_dir = -np.cos(theta)
    lat = np.sin(theta)
    with np.errstate(divide='ignore', invalid='ignore'):
        d = 1.45 / ahead_dir
    hit = (ahead_dir > 0) & (np.abs(d * lat) < 0.24)
    r[hit] = d[hit]
    ahead, right = scan_to_car(AMIN, INC, r)
    n = count_in_box(ahead, right, 1.3, 1.6, 0.4)
    assert n == hit.sum()                      # 벽 위 점은 모두 구역 안
    assert 40 <= n <= 44                       # 0.48 ÷ (1.45 × 0.45°) ≈ 42
    assert count_in_box(ahead, right, 1.0, 1.15, 0.4) == 0   # 예전 기본 구역에는 없음


def test_consecutive():
    c = Consecutive(4)
    seq = [True, True, True, False, True, True, True, True, True]
    assert [c.update(x) for x in seq] == [False, False, False, False, False, False, False, True, True]
    c2 = Consecutive(1)
    assert c2.update(True) and not c2.update(False)
