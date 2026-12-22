import pytest

from topic_health import first_break, gap_stats, stale_ratio


def test_gap_stats_regular():
    n, hz, gap = gap_stats([1.0, 2.0, 3.0], 0.0, 4.0)
    assert (n, hz, gap) == (3, 0.75, 1.0)


def test_gap_stats_edges():
    assert gap_stats([], 0.0, 5.0) == (0, 0.0, 5.0)              # 하나도 없음
    assert gap_stats([0.5], 0.0, 4.0)[2] == 3.5                   # 마지막 뒤 빈 시간
    assert gap_stats([3.0, 3.5], 0.0, 4.0)[2] == 3.0              # 처음 받기 전 빈 시간
    assert gap_stats([2.0, 1.0, 9.0], 0.0, 4.0) == (2, 0.5, 2.0)     # 순서 섞임, 범위 밖 버림


def test_same_rate_different_gap():
    even = [0.25 * k for k in range(1, 16)]                       # 4 Hz, 고르게
    burst = [0.05 * k for k in range(1, 16)]                      # 4 Hz(같은 개수), 앞에 몰림
    assert gap_stats(even, 0.0, 4.0)[1] == gap_stats(burst, 0.0, 4.0)[1]
    assert gap_stats(even, 0.0, 4.0)[2] == 0.25
    assert gap_stats(burst, 0.0, 4.0)[2] == pytest.approx(3.25)


def test_stale_ratio():
    checks = [0.1 * k for k in range(1, 11)]                      # 0.1 ~ 1.0
    assert stale_ratio([0.0], 0.5, checks) == 0.6                 # 0.5 이상 지난 6번
    assert stale_ratio([0.0, 0.5], 0.5, checks) == 0.1            # 1.0에서만(경계는 오래된 것)
    assert stale_ratio([], 0.5, checks) == 1.0
    assert stale_ratio([2.0], 0.5, [1.0]) == 1.0                  # 아직 안 받음
    assert stale_ratio([0.0], 0.5, []) == 0.0


def test_first_break():
    chain = [('/joy', True), ('/cmd_lane', False), ('/cmd_auto', False), ('/cmd_out', True)]
    assert first_break(chain) == '/cmd_lane'
    assert first_break([('/cmd_out', True)]) is None
