"""19장 코드 만들기 시험: python3 -m pytest -q test_gap_finder.py"""
from gap_finder import GapFinder


def run(profile, step=0.03, end=6.0):
    """profile(x) → 거리 또는 None. x를 step씩 늘리며 넣고 찾은 빈 칸 목록을 돌려준다"""
    g, found, x = GapFinder(), [], 0.0
    while x < end:
        r = g.update(x, profile(x))
        if r:
            found.append(r)
        x += step
    return found


def parked(x, cars, d=0.75, half=0.24, lead=0.2):
    """cars: 주차된 차 가운데 x 목록. 초음파 퍼짐(lead)만큼 차가 넓게 보인다"""
    return d if any(abs(x - c) <= half + lead for c in cars) else None


def test_one_gap_center():
    f = run(lambda x: parked(x, [1.5, 3.5]))
    assert len(f) == 1
    assert abs(f[0]['center'] - 2.5) < 0.05            # 가운데는 퍼짐과 상관없이 맞음
    assert abs(f[0]['width_corr'] - 1.52) < 0.12       # 보정한 폭 ≈ 실제 빈 틈


def test_cars_side_by_side_are_not_a_gap():
    f = run(lambda x: parked(x, [1.5, 2.5, 3.5]))     # 0.52 m 틈은 빈 칸이 아님
    assert f == []


def test_gap_needs_a_car_before_it():
    f = run(lambda x: parked(x, [3.5]))                # 출발 구역의 빈 곳은 빈 칸이 아님
    assert f == []


def test_single_noise_is_ignored():
    def prof(x):
        if abs(x - 2.5) < 0.015:
            return 0.70                                # 빈 칸 한가운데서 한 번 튄 값
        return parked(x, [1.5, 3.5])
    f = run(prof)
    assert len(f) == 1 and abs(f[0]['center'] - 2.5) < 0.05


def test_dropout_inside_car_is_ignored():
    def prof(x):
        if abs(x - 1.5) < 0.015:
            return None                                # 차 앞에서 한 번 반사가 안 옴
        return parked(x, [1.5, 3.5])
    assert len(run(prof)) == 1
