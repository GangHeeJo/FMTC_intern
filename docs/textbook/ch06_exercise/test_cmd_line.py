from cmd_line import format_cmd, parse_cmd, to_stn, to_th


def test_to_th():
    assert to_th(0.5, th_scale=450) == 225          # 시간 측정 경기 설정
    assert to_th(1.0) == 1000
    assert to_th(-1.0, th_scale=450) == -450
    assert to_th(1.7) == 1000                       # -1~1로 자름
    assert to_th(0.04) == 0                         # 문턱 아래
    assert to_th(0.05) == 50                        # 문턱과 같으면 살림
    assert to_th(-0.03) == 0
    assert to_th(0.4567) == 457                     # 버리지 않고 반올림
    assert to_th(0.25, th_scale=10) == 2            # 파이썬 round: 2.5 → 2(짝수 쪽)


def test_to_stn():
    assert to_stn(100.0) == 100
    assert to_stn(-600.0000238418579) == -600       # /joy의 float32 값이 지나온 모양
    assert to_stn(1500.0) == 1000
    assert to_stn(-2000.0) == -1000
    assert to_stn(49.4) == 0                        # 데드존
    assert to_stn(49.6) == 50                       # 반올림 뒤 50은 살림
    assert to_stn(30.0, stn_deadzone=0) == 30


def test_format_and_parse():
    assert format_cmd(225, -600) == 'TH:225 STN:-600'
    assert parse_cmd('TH:225 STN:-600\r\n') == (225, -600)
    assert parse_cmd(format_cmd(0, 0)) == (0, 0)
    assert parse_cmd('TH:1 STN:') is None
    assert parse_cmd('US:ON') is None
    assert parse_cmd('STN:5 TH:1') is None
    assert parse_cmd('US:1 STN:2') is None          # 머리말까지 확인
    assert parse_cmd('  TH:1 STN:2') == (1, 2)      # 앞 공백
