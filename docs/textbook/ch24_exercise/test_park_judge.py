import pytest

from park_judge import count_events, exit_ok, parking_score, wheel_in_slot


def test_wheel_in_slot():
    assert wheel_in_slot(3.5, -0.7, 3.5)
    assert wheel_in_slot(3.5, -1.5, 3.0, width=1.0)        # 경계 포함
    assert not wheel_in_slot(3.5 + 0.48, -0.7, 3.5)
    assert not wheel_in_slot(3.5, 0.01, 3.5)               # 입구선 밖(통로)
    assert not wheel_in_slot(3.5, -1.51, 3.5)


def test_exit_ok():
    assert exit_ok(100.0, 103.0)
    assert exit_ok(100.0, 102.0) and exit_ok(100.0, 110.0)     # 경계 포함
    assert not exit_ok(100.0, 101.5)
    assert not exit_ok(100.0, 110.5)
    assert not exit_ok(100.0, None) and not exit_ok(None, 103.0)


def test_count_events():
    F, T = False, True
    s = [(0.0, [F, F, F, F]), (0.1, [T, T, F, F]), (0.2, [T, F, F, F]), (0.3, [F, F, F, F]),
         (0.4, [F, F, T, F]), (0.5, [F, F, F, F])]
    assert count_events(s) == 2
    assert count_events([]) == 0
    assert count_events([(0.0, [T, F, F, F])]) == 1


def test_parking_score():
    assert parking_score(True, True, []) == 700
    assert parking_score(True, True, [('g4', 2)]) == 690
    assert parking_score(False, True, [('g5', 1)]) == 470             # 칸 밖이면 성공 점수 없음
    assert parking_score(True, False, [('g7', 1)]) == 460
    assert parking_score(True, True, [('g2', 1)]) == 650             # 10초 안에 못 떠나 재시도
    assert parking_score(True, True, [('g3', 9), ('g6', 1)]) == 500    # 벌점은 200까지
    with pytest.raises(ValueError):
        parking_score(True, True, [('h3', 1)])
