"""9장 코드 만들기 시험: ModeMux가 cmd_mux와 같은 규칙으로 명령을 고르는지 본다.

    python3 -m pytest -q test_mode_mux.py
"""
from mode_mux import AUTO, MANUAL, STOP, ModeMux, ZERO

NB = 12          # Xbox 패드 버튼 수


def press(i):
    b = [0] * NB
    b[i] = 1
    return b


def none():
    return [0] * NB


def test_start_is_stop_and_silent():
    m = ModeMux()
    assert m.mode == STOP
    assert m.tick(0.0) is None                       # 켤 때 정지 모드는 아무것도 안 보냄
    m.on_manual(1.0, 300, 0.0)
    assert m.tick(0.05) is None


def test_manual_mode_follows_manual_and_holds_zero_after_switch():
    m = ModeMux()
    assert m.on_joy(press(1), 1.0) == ZERO           # B: 바뀌는 순간 정지 명령 하나
    assert m.mode == MANUAL
    m.on_manual(1.0, -600, 1.05)
    assert m.tick(1.10) == ZERO                      # 바뀐 뒤 0.2 s는 0
    assert m.tick(1.19) == ZERO
    assert m.tick(1.21) == (1.0, -600.0)


def test_manual_timeout():
    m = ModeMux()
    m.on_joy(press(1), 0.0)
    m.on_manual(0.5, 100, 1.0)
    assert m.tick(1.49) == (0.5, 100.0)
    assert m.tick(1.50) == ZERO                      # 0.5 s(이상) 끊기면 0
    assert m.tick(3.0) == ZERO


def test_stop_burst_then_silence():
    m = ModeMux()
    m.on_joy(press(1), 0.0)
    m.on_joy(none(), 0.1)
    m.on_manual(1.0, 0, 1.0)
    assert m.on_joy(press(3), 2.0) == ZERO           # Y
    assert m.mode == STOP
    assert m.tick(2.5) == ZERO
    assert m.tick(2.99) == ZERO
    assert m.tick(3.01) is None                      # 1 s 뒤로는 침묵
    m.on_manual(1.0, 0, 3.1)
    assert m.tick(3.2) is None                       # 정지 모드에서는 수동 명령도 무시


def test_auto_follows_auto_and_falls_back_to_manual():
    m = ModeMux()
    m.on_joy(press(0), 0.0)                          # A
    assert m.mode == AUTO
    m.on_auto(0.8, 200, 0.1)
    assert m.tick(0.19) == ZERO                      # 바뀐 뒤 0.2 s는 0
    assert m.tick(0.25) == (0.8, 200.0)
    assert m.tick(0.39) == (0.8, 200.0)              # 0.3 s까지는 믿음
    assert m.tick(0.41) == ZERO and m.mode == MANUAL  # 0.3 s 넘게 끊기면 수동으로
    m2 = ModeMux()
    m2.on_joy(press(0), 0.0)
    assert m2.tick(0.25) == ZERO and m2.mode == MANUAL    # 자동 명령이 한 번도 없었음


def test_rising_edge_only_and_priority():
    m = ModeMux()
    m.on_joy(press(1), 0.0)
    assert m.on_joy(press(1), 0.1) is None           # 누르고 있는 동안은 다시 안 바뀜
    both = press(3)
    both[0] = 1
    assert m.on_joy(both, 0.2) == ZERO and m.mode == STOP     # Y와 A를 함께: 정지가 이김
    assert m.on_joy(both, 0.3) is None
    m.on_joy(none(), 0.4)
    assert m.on_joy(press(3), 0.5) is None           # 이미 정지면 Y는 아무 일 없음
    assert m.mode == STOP
    hold = press(1)
    m.on_joy(hold, 0.6)                              # B를 누른 채로
    assert m.mode == MANUAL
    hold_y = list(hold)
    hold_y[3] = 1
    assert m.on_joy(hold_y, 0.7) == ZERO and m.mode == STOP   # B를 누른 채 Y
    assert m.on_joy(hold, 0.8) is None and m.mode == STOP     # Y만 떼도 B는 '누르는 순간'이 아님


def test_same_mode_does_not_restart_hold():
    m = ModeMux()
    m.on_joy(press(1), 0.0)
    m.on_joy(none(), 0.1)
    m.on_manual(1.0, 0, 0.5)
    assert m.on_joy(press(1), 0.5) is None           # 이미 수동에서 B
    assert m.tick(0.55) == (1.0, 0.0)


def test_button_list_length_change_and_missing_button():
    m = ModeMux()
    assert m.on_joy([0, 1], 0.0) == ZERO             # 버튼이 2개뿐인 패드: B 있음
    assert m.on_joy([1, 0], 0.1) == ZERO and m.mode == AUTO
    assert m.on_joy([0, 0, 0, 0, 0], 0.2) is None    # 길이가 바뀌면 이전 상태를 0으로 봄
    assert m.on_joy([0, 0, 0, 1, 0], 0.3) == ZERO and m.mode == STOP
    m3 = ModeMux()
    m3.on_joy([0, 1], 0.0)                           # B → 수동
    m3.on_joy([1, 1], 0.1)                           # B를 누른 채 A → 자동
    assert m3.mode == AUTO
    assert m3.on_joy([1, 1, 0], 0.2) == ZERO and m3.mode == MANUAL   # 길이가 바뀌면 둘 다 새로 누른 것으로 봄(B가 이김)
    m2 = ModeMux(btn_stop=7)
    assert m2.on_joy([0, 1, 0], 0.0) == ZERO        # 없는 버튼 번호(7)는 무시
