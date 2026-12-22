from s1_stack.key_control import key_action
from s1_stack.mission_manager import decide


def test_keys_when_stopped():
    assert key_action(' ', 2) == 'start'
    assert key_action('\n', 0) == 'start'
    assert key_action('p', 2) == 'select:parking'
    assert key_action('o', None) == 'select:obstacle'
    assert key_action('x', 2) is None
    assert key_action('q', 2) == 'quit'


def test_unknown_or_manual_mode_stops():
    # 모드를 모르거나(None) 수동(0)이면 출발·미션 키 말고는 정지 (교재 21장)
    for mode in (None, 0):
        assert key_action('x', mode) == 'stop'
        assert key_action(' ', mode) == 'start'
        assert key_action('p', mode) == 'select:parking'


def test_any_key_stops_when_running():
    for k in (' ', 'p', 'o', 'x', '\n'):
        assert key_action(k, 1) == 'stop'
    assert key_action('q', 1) == 'quit'


def test_mission_select_rules():
    assert decide('mission', 'obstacle', 'parking', 2)[0] == 'parking'
    assert decide('mission', 'obstacle', 'parking', 1)[0] == 'obstacle'      # 달리는 중에는 못 바꿈
    assert decide('time_trial', 'obstacle', 'parking', 2)[0] == 'obstacle'   # 시간 측정 모드는 무시
    assert decide('mission', 'parking', 'xyz', 2)[0] == 'parking'
