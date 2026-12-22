"""16장 코드 만들기 시험: 같은 폴더의 crosswalk_state.py를 시험한다."""
from crosswalk_state import Crosswalk

DT = 0.1


def run(cw, frames, t0=0.0):
    """frames: [(line_y, red, green), ...]을 0.1초마다 넣고 (상태, 서야 함) 목록을 돌려줌"""
    out = []
    for i, (y, red, green) in enumerate(frames):
        stop = cw.update(t0 + i * DT, y, red, green)
        out.append((cw.state, stop))
    return out


def approach(cw):
    """빨간불에 정지선으로 다가감: y 200 → 300"""
    return run(cw, [(200 + 20 * i, True, False) for i in range(6)])


def test_reach_line_needs_threshold_and_two_sightings():
    cw = Crosswalk()
    out = approach(cw)
    assert [s for s, _ in out] == ['wait'] * 5 + ['at_line']          # y 300에서 처음 285 이상
    assert out[-1][1] is True
    cw2 = Crosswalk()
    assert cw2.update(0.0, 300.0, True, False) is False                # 한 번 본 것으로는 안 됨
    assert cw2.state == 'wait'


def test_stays_at_line_when_line_lost_or_misread():
    cw = Crosswalk()
    approach(cw)
    out = run(cw, [(-1, True, False)] * 10 + [(214, True, False)] * 10, t0=0.6)
    assert all(s == 'at_line' and stop for s, stop in out)              # 안 보이거나 먼 곳을 정지선으로 읽어도 그대로


def test_red_flicker_does_not_start():
    cw = Crosswalk()
    approach(cw)
    out = run(cw, [(-1, False, False)] * 3 + [(-1, True, False)] * 3, t0=0.6)   # 빨간불이 0.3초 안 보임
    assert all(stop for _, stop in out)


def test_green_must_last():
    cw = Crosswalk()
    approach(cw)
    out = run(cw, [(-1, False, True)] * 7, t0=1.0)
    assert [stop for _, stop in out] == [True] * 5 + [False, False]    # 0.5초 이어진 뒤 출발
    assert out[5][0] == 'passing'
    cw2 = Crosswalk()
    approach(cw2)
    out2 = run(cw2, [(-1, False, True)] * 3 + [(-1, False, False)] + [(-1, False, True)] * 3, t0=1.0)
    assert all(stop for _, stop in out2)                                # 중간에 끊기면 처음부터


def test_signal_lost_at_line_keeps_stopping():
    cw = Crosswalk()
    approach(cw)
    assert cw.update(1.0, -1, False, True, signal_fresh=False) is True
    assert cw.update(2.0, -1, False, True, signal_fresh=False) is True


def test_manual_releases():
    cw = Crosswalk()
    approach(cw)
    assert cw.update(1.0, -1, True, False, manual=True) is False
    assert cw.state == 'wait'


def test_passing_ignores_line_for_pass_s():
    cw = Crosswalk(pass_s=5.0)
    approach(cw)
    run(cw, [(-1, False, True)] * 6, t0=1.0)                            # 1.5초에 출발
    assert cw.state == 'passing'
    out = run(cw, [(320, True, False)] * 40, t0=1.6)                    # 4초 동안 정지선이 보여도
    assert all(s == 'passing' and not stop for s, stop in out)
    run(cw, [(-1, False, False)] * 15, t0=5.6)
    assert cw.state == 'wait'


def test_line_went_under_bonnet():
    cw = Crosswalk(line_th=320.0)
    out = run(cw, [(256, True, False), (270, True, False), (301, True, False), (-1, True, False)])
    assert [s for s, _ in out] == ['wait', 'wait', 'wait', 'at_line']
    cw2 = Crosswalk(line_th=320.0)                                      # 먼 곳(y < 260)에서 사라지면 아님
    out2 = run(cw2, [(200, True, False), (220, True, False), (240, True, False), (-1, True, False)])
    assert out2[-1][0] == 'wait'


def test_threshold_is_inclusive_and_history_is_one_second():
    cw = Crosswalk()
    run(cw, [(285, True, False), (285, True, False)])
    assert cw.state == 'at_line'                                        # 285 이상(같아도 됨)
    cw2 = Crosswalk()
    cw2.update(0.0, 200.0, True, False)
    cw2.update(2.0, 300.0, True, False)                                 # 1초보다 오래전 것은 세지 않음
    assert cw2.state == 'wait'
