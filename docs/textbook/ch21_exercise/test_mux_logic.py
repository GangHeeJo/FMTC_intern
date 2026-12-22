from mux_logic import AUTO, MANUAL, STOP, next_mode, rising, timer_out


def test_rising():
    assert rising([0, 0, 0, 0], [1, 0, 0, 0], 0)
    assert not rising([1, 0, 0, 0], [1, 0, 0, 0], 0)      # 누르고 있는 중
    assert not rising([0, 0, 0, 0], [0, 0, 0, 0], 0)
    assert not rising([0, 0], [1, 1], 3)                  # 범위 밖


def test_next_mode():
    z = [0] * 12
    a = [1] + [0] * 11
    y = [0, 0, 0, 1] + [0] * 8
    assert next_mode(STOP, z, a) == AUTO
    assert next_mode(AUTO, a, a) == AUTO                  # 같은 버튼을 누르고 있으면 그대로
    assert next_mode(AUTO, z, y) == STOP
    assert next_mode(AUTO, z, [1, 1, 0, 1] + [0] * 8) == STOP   # 여럿이면 정지가 먼저
    assert next_mode(STOP, z, [1, 1] + [0] * 10) == MANUAL
    assert next_mode(AUTO, [0] * 11, y) == STOP           # 버튼 개수가 다른 메시지(다른 보내는 쪽)
    assert next_mode(STOP, [1] * 11, a) == AUTO           # 개수가 바뀌면 직전 값은 0으로 봄


def test_timer_stop_and_hold():
    assert timer_out(STOP, 10.0, 0, 10.5, 0, 0) == ('zero', STOP)
    assert timer_out(STOP, 10.6, 0, 10.5, 0, 0) == ('silent', STOP)
    assert timer_out(AUTO, 10.0, 10.1, 0, 9.99, 0) == ('zero', AUTO)    # 바꾼 직후 0.2초
    assert timer_out(AUTO, 10.2, 10.1, 0, 10.15, 0) == ('auto', AUTO)


def test_timer_timeouts():
    assert timer_out(AUTO, 10.0, 0, 0, 9.8, 0) == ('auto', AUTO)
    assert timer_out(AUTO, 10.0, 0, 0, 9.65, 0) == ('zero', MANUAL)     # /cmd_auto 0.35초 끊김
    assert timer_out(MANUAL, 10.0, 0, 0, 0, 9.6) == ('manual', MANUAL)
    assert timer_out(MANUAL, 10.0, 0, 0, 0, 9.5) == ('zero', MANUAL)    # 정확히 0.5초면 이미 끊긴 것
