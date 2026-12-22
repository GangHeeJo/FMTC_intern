import pytest

from mission_score import go_check, mission_score, rank_key, stop_check


def test_go_check():
    assert go_check(10.0, 10.8) == 'ok'
    assert go_check(10.0, 15.0) == 'ok'            # 정확히 5초는 괜찮음
    assert go_check(10.0, 15.2) == 'late'
    assert go_check(10.0, None) == 'late'
    assert go_check(10.0, 9.5) == 'red'
    assert go_check(None, 9.5) == 'red'            # 초록불이 오기 전에 출발


def test_stop_check():
    assert stop_check(0.16) is True
    assert stop_check(0.0) is True
    assert stop_check(-0.03) is False              # 정지선을 넘어 섬
    assert stop_check(None) is False


def test_mission_score():
    assert mission_score(True, True, []) == 800
    assert mission_score(True, True, [('h5', 2), ('i5', 1)]) == 785
    assert mission_score(True, False, [('i3', 1), ('i7', 1)]) == 630
    assert mission_score(False, True, [('h3', 5), ('h4', 1), ('h6', 2)]) == 400     # 회피 벌점은 200까지만
    assert mission_score(True, True, [('i3', 1), ('i4', 1), ('i6', 1)]) == 700      # 횡단보도 벌점은 100까지만
    with pytest.raises(ValueError):
        mission_score(True, True, [('g3', 1)])


def test_rank_key():
    teams = [('A', 785, 52.0), ('B', 800, 70.0), ('C', 785, 48.0), ('D', 785, None)]
    order = [t[0] for t in sorted(teams, key=lambda t: rank_key(t[1], t[2]))]
    assert order == ['B', 'C', 'A', 'D']
