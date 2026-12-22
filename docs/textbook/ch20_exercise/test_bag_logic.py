"""20장 코드 만들기 시험: 같은 폴더의 bag_logic.py를 시험한다."""
from bag_logic import changes, find_gaps, group_logs, rate


def test_rate():
    assert rate([0.0, 0.1, 0.2, 0.3, 0.4]) == 10.0
    assert abs(rate([1.0, 1.5, 2.0]) - 2.0) < 1e-9
    assert rate([3.0]) == 0.0 and rate([]) == 0.0 and rate([1.0, 1.0]) == 0.0


def test_find_gaps():
    ts = [0.0, 0.03, 0.07, 0.10, 1.38, 1.41, 1.45, 2.10]
    gaps = find_gaps(ts, 0.5)
    assert [round(a, 2) for a, _ in gaps] == [0.10, 1.45]
    assert [round(g, 2) for _, g in gaps] == [1.28, 0.65]
    assert find_gaps(ts, 1.5) == []
    assert find_gaps([0.0, 0.5], 0.5) == []            # 같으면 끊긴 것이 아님(보다 커야)


def test_changes():
    s = [(0.0, 2), (0.5, 2), (2.3, 1), (2.8, 1), (9.0, 0), (9.1, 1)]
    assert changes(s) == [(0.0, 2), (2.3, 1), (9.0, 0), (9.1, 1)]
    assert changes([]) == []
    assert changes([(1.0, False), (1.1, False)]) == [(1.0, False)]


def test_group_logs():
    logs = [(0.0, 'STALE'), (0.1, 'STALE'), (0.2, 'STALE'), (5.0, 'STALE'), (5.1, 'STALE'),
            (5.2, 'Obstacle Detected!'), (5.3, 'STALE')]
    assert group_logs(logs) == [(0.0, 'STALE', 3), (5.0, 'STALE', 2), (5.2, 'Obstacle Detected!', 1), (5.3, 'STALE', 1)]
    assert group_logs(logs, window=10.0)[0] == (0.0, 'STALE', 5)    # 창이 넓으면 5초 뒤 것도 묶임
    slow = [(0.0, 'A'), (0.9, 'A'), (1.8, 'A')]
    assert group_logs(slow) == [(0.0, 'A', 3)]                      # 직전 것에서 1초 안이면 계속 이어짐
