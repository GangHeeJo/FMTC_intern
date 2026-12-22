"""4장 코드 만들기 시험: fw_log.py가 2장 펌웨어 시험 기록(fw_*.log)을 명세대로 읽는지 본다.

    cd ~/s1_ws/src/S1/docs/textbook/ch04_exercise      # 여기에 fw_log.py를 만든다
    python3 -m pytest -q test_fw_log.py

다른 곳의 fw_log.py를 시험하려면 FW_LOG=경로 를 앞에 붙인다.
"""
import importlib.util
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.environ.get('FW_LOG', os.path.join(HERE, 'fw_log.py'))


def load():
    spec = importlib.util.spec_from_file_location('fw_log', PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


fw = load()


def log_path(name):
    return os.path.join(HERE, f'fw_{name}.log')


# ---- parse_line ----------------------------------------------------------

def test_parse_out_line():
    r = fw.parse_line('  9.005    L= +35%  R= +35%  steer=+0  pot=503')
    assert r == {'t': 9.005, 'kind': 'out', 'L': 35, 'R': 35, 'steer': 0, 'pot': 503}


def test_parse_out_line_negative_and_zero():
    r = fw.parse_line(' 13.160    L=  +0%  R= -12%  steer=-1  pot=797')
    assert r == {'t': 13.16, 'kind': 'out', 'L': 0, 'R': -12, 'steer': -1, 'pot': 797}
    assert type(r['L']) is int and type(r['t']) is float


def test_parse_rx_tx():
    assert fw.parse_line('  5.617 RX CALIB:FAILED span too small') == \
        {'t': 5.617, 'kind': 'rx', 'text': 'CALIB:FAILED span too small'}
    assert fw.parse_line(' 12.000 TX (명령을 끊음)') == \
        {'t': 12.0, 'kind': 'tx', 'text': '(명령을 끊음)'}


@pytest.mark.parametrize('line', [
    '각본 timeout',            # 머리 줄
    ' 16.000 끝',              # 끝 줄
    '',
    '   ',
    'abc RX BOOT',             # 시각이 숫자가 아님
    '  9.005    L= +35%  R= +35%  steer=+0',          # pot 빠짐
    '  9.005    L= +3x%  R= +35%  steer=+0  pot=503',  # 숫자가 아님
])
def test_parse_unreadable(line):
    assert fw.parse_line(line) is None


# ---- FwLog: 만들기와 records ---------------------------------------------

def test_records_from_file_skip_unreadable():
    log = fw.FwLog(log_path('timeout'))
    assert len(log.records) == 20                 # 22줄 중 머리 줄·끝 줄을 뺀 수
    assert log.records[0]['t'] == 0.005
    assert log.records[1] == {'t': 0.501, 'kind': 'rx', 'text': 'BOOT'}
    assert [r['t'] for r in log.records] == sorted(r['t'] for r in log.records)


def test_records_from_list():
    log = fw.FwLog(['제목', '  1.000    L= +10%  R= +10%  steer=+0  pot=500', '  2.000 RX BOOT'])
    assert [r['kind'] for r in log.records] == ['out', 'rx']


# ---- drive_at --------------------------------------------------------------

def test_drive_at():
    log = fw.FwLog(log_path('timeout'))
    assert log.drive_at(0.0) == (0, 0)            # 첫 출력 줄(0.005) 전
    assert log.drive_at(9.004) == (0, 0)
    assert log.drive_at(9.005) == (35, 35)        # 그 시각의 줄도 친다
    assert log.drive_at(13.954) == (35, 35)
    assert log.drive_at(13.955) == (0, 0)
    assert log.drive_at(100.0) == (0, 0)


def test_drive_at_before_any_output():
    log = fw.FwLog(['  1.000 RX BOOT', '  2.000    L= +20%  R= +18%  steer=+0  pot=500'])
    assert log.drive_at(1.5) == (0, 0)
    assert log.drive_at(2.0) == (20, 18)


# ---- first_stop_after ------------------------------------------------------

@pytest.mark.parametrize('name, t, want', [
    ('timeout', 12.0, 1.955),     # 명령을 끊고 2초 가까이 더 돈다
    ('stop', 12.0, 0.005),        # 멈춤 명령은 바로
    ('calibfail', 10.0, 1.955),
    ('recal', 16.0, 1.825),       # 15.825에 다시 돌기 시작해 17.825에 멈춤
])
def test_first_stop_after(name, t, want):
    assert fw.FwLog(log_path(name)).first_stop_after(t) == pytest.approx(want, abs=1e-9)


def test_first_stop_after_already_stopped():
    log = fw.FwLog(log_path('recal'))
    assert log.first_stop_after(12.0) == 0.0      # 10.505부터 서 있음
    assert log.first_stop_after(1.0) == 0.0


def test_first_stop_after_never():
    log = fw.FwLog(['  1.000    L= +20%  R= +20%  steer=+0  pot=500',
                    '  2.000    L= +20%  R=  +0%  steer=+0  pot=500'])   # 한쪽만 0이면 아직 멈춘 것이 아니다
    assert log.first_stop_after(1.0) is None


def test_first_stop_after_rounded():
    log = fw.FwLog(['  1.100    L= +20%  R= +20%  steer=+0  pot=500',
                    '  1.300    L=  +0%  R=  +0%  steer=+0  pot=500'])
    assert log.first_stop_after(1.1) == 0.2       # 0.19999999999999996이 아니라


# ---- moving_spans ----------------------------------------------------------

@pytest.mark.parametrize('name, want', [
    ('timeout', [(9.005, 13.955)]),
    ('stop', [(9.005, 12.005)]),
    ('calibfail', [(9.005, 11.955)]),
    ('recal', [(9.005, 10.505), (15.825, 17.825)]),
])
def test_moving_spans(name, want):
    assert fw.FwLog(log_path(name)).moving_spans() == want


def test_moving_spans_until_end_and_one_wheel():
    log = fw.FwLog(['  1.000    L=  +0%  R= +15%  steer=+0  pot=500',    # 한쪽만 돌아도 돈다
                    '  2.000    L=  +0%  R=  +0%  steer=+0  pot=500',
                    '  3.000    L= -20%  R= -20%  steer=+0  pot=500'])   # 뒤로 도는 것도 돈다
    assert log.moving_spans() == [(1.0, 2.0), (3.0, None)]


def test_moving_spans_empty():
    assert fw.FwLog([]).moving_spans() == []


# ---- calib_results ---------------------------------------------------------

@pytest.mark.parametrize('name, want', [
    ('timeout', ['done']),
    ('calibfail', ['failed']),
    ('recal', ['done', 'done']),
])
def test_calib_results(name, want):
    assert fw.FwLog(log_path(name)).calib_results() == want


def test_calib_results_ignores_tx_and_other_calib_lines():
    log = fw.FwLog(['  1.000 TX CALIB:DONE', '  2.000 RX CALIB end1=799', '  3.000 RX CALIB:START'])
    assert log.calib_results() == []


# ---- 명령 줄 ----------------------------------------------------------------

def run_cli(*args):
    return subprocess.run([sys.executable, PATH, *args], capture_output=True, text=True)


def test_cli_summary():
    r = run_cli(log_path('recal'), '--after', '16')
    assert r.returncode == 0
    assert r.stdout.splitlines() == [
        '줄 37개, 보정 done, done',
        '바퀴 돎 9.005 s ~ 10.505 s (1.500 s)',
        '바퀴 돎 15.825 s ~ 17.825 s (2.000 s)',
        '16 s 뒤 멈추기까지 1.825 s',
    ]


def test_cli_without_after():
    r = run_cli(log_path('stop'))
    assert r.returncode == 0
    assert r.stdout.splitlines() == ['줄 20개, 보정 done', '바퀴 돎 9.005 s ~ 12.005 s (3.000 s)']


def test_cli_missing_file():
    r = run_cli(os.path.join(HERE, 'no_such.log'))
    assert r.returncode == 2
    assert r.stdout == ''
    assert '기록을 열지 못함' in r.stderr
