"""15장 코드 만들기 시험: 같은 폴더의 priority_mux.py를 시험한다."""
from priority_mux import decide, fresh

LANE = (1.0, 120.0)
OBS = (0.7, 1000.0)
PARK = (0.3, -333.0)


def at(t, cmd):
    return (t, cmd[0], cmd[1])


def test_fresh():
    assert fresh(9.8, 10.0, 0.5)
    assert not fresh(9.5, 10.0, 0.5)            # 정확히 timeout이면 이미 끊긴 것
    assert not fresh(None, 10.0, 0.5)           # 받은 적 없음
    assert not fresh(10.2, 10.0, 0.5)           # 미래 시각(시계가 거꾸로)


def test_lane_only():
    assert decide(10.0, {'lane': at(9.97, LANE)}) == ('LANE', 1.0, 120.0)


def test_stale_lane_stops_but_keeps_steer():
    assert decide(10.0, {'lane': at(9.4, LANE)}) == ('STALE', 0.0, 120.0)
    assert decide(10.0, {}) == ('STALE', 0.0, 0.0)
    # 장애물 명령이 살아 있어도 차선이 끊기면 선다
    assert decide(10.0, {'lane': at(9.4, LANE), 'obs': at(9.95, OBS)})[0] == 'STALE'


def test_obstacle_beats_lane_only_while_fresh():
    inp = {'lane': at(9.97, LANE), 'obs': at(9.9, OBS)}
    assert decide(10.0, inp) == ('OBS', 0.7, 1000.0)
    inp['obs'] = at(9.78, OBS)                  # 0.22초 지남 → 의견 없음
    assert decide(10.0, inp) == ('LANE', 1.0, 120.0)
    assert decide(10.0, inp, obs_timeout=0.3)[0] == 'OBS'


def test_stop_beats_obstacle():
    inp = {'lane': at(9.97, LANE), 'obs': at(9.95, OBS), 'stop_here': True}
    assert decide(10.0, inp) == ('STOP', 0.0, 120.0)


def test_park_first_even_without_lane():
    inp = {'park': at(9.95, PARK), 'stop_here': True, 'obs': at(9.95, OBS)}
    assert decide(10.0, inp) == ('PARK', 0.3, -333.0)
    inp['park'] = at(9.75, PARK)                # 0.25초 지남
    assert decide(10.0, inp)[0] == 'STALE'
    assert decide(10.0, inp, park_timeout=0.3)[0] == 'PARK'
