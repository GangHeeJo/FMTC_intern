import pytest

from time_budget import count_intrusions, penalty_seconds, run_time, speed_from_th


def test_speed_from_th():
    assert speed_from_th(1000) == pytest.approx(0.15 * 180 / 57)
    assert speed_from_th(450) == pytest.approx(0.15 * 81 / 57)
    assert speed_from_th(1000, linear=0.5) == pytest.approx(speed_from_th(500))
    assert speed_from_th(450, linear=1.5) == pytest.approx(speed_from_th(450))     # linear는 1에서 자름


def test_run_time():
    assert run_time(40.0, 0.2) == pytest.approx(400.0)
    assert run_time(40.0, 0.4, laps=1) == pytest.approx(100.0)


def test_penalty_seconds():
    assert penalty_seconds([]) == 0
    assert penalty_seconds([('b3', 3), ('b1', 1)]) == 25
    assert penalty_seconds([('a2', 2), ('c1', 1), ('a1', 1), ('b2', 1), ('b4', 1)]) == 150
    with pytest.raises(ValueError):
        penalty_seconds([('x9', 1)])


def test_count_intrusions():
    t = [i * 0.5 for i in range(12)]
    assert count_intrusions([(x, False) for x in t]) == 0
    assert count_intrusions([(x, 1.0 <= x <= 1.5) for x in t]) == 1           # 짧게 한 번
    assert count_intrusions([(x, 1.0 <= x <= 3.0) for x in t]) == 2           # 2초 넘게 이어짐(1.0, 3.0)
    assert count_intrusions([(x, 1.0 <= x <= 2.9) for x in t]) == 1           # 2초 안 됨
    assert count_intrusions([(x, x in (1.0, 2.0)) for x in t]) == 2           # 떨어졌다 다시 밟음
