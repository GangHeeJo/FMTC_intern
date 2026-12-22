"""5장 코드 만들기 시험: fw_model.py가 S1 펌웨어(S1.ino)와 똑같이 계산하는지, 펌웨어로 만든 표(fw_*.csv) 전체와 대조한다.

    cd ~/s1_ws/src/S1/docs/textbook/ch05_exercise      # 여기에 fw_model.py를 만든다
    python3 -m pytest -q test_fw_model.py

fw_*.csv는 S1.ino를 고치지 않고 노트북에서 그대로 불러 만든 표다(scripts/fwsim/host/fw_table.cpp).
구동 PWM 표는 시뮬레이터(simavr)의 실제 ATmega2560 실행 2,201가지와도 모두 같았다.
다른 곳의 fw_model.py를 시험하려면 FW_MODEL=경로 를 앞에 붙인다.
"""
import csv
import importlib.util
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.environ.get('FW_MODEL', os.path.join(HERE, 'fw_model.py'))


def load():
    spec = importlib.util.spec_from_file_location('fw_model', PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


fw = load()


def rows(name):
    with open(os.path.join(HERE, name), encoding='utf-8') as f:
        return [{k: int(v) for k, v in r.items()} for r in csv.DictReader(f)]


def cal_of(vmin, vmax, hi1):
    return {'val_min': vmin, 'val_max': vmax, 'val_mid': (vmin + vmax) // 2, 'higher_is_dir1': bool(hi1)}


def mismatches(cases, got_fn, want_fn, show=5):
    bad = [(c, got_fn(c), want_fn(c)) for c in cases if got_fn(c) != want_fn(c)]
    return len(bad), bad[:show]


# ---- 구동 -----------------------------------------------------------------

def test_throttle_examples():
    assert fw.throttle_to_pwm(0) == 0
    assert fw.throttle_to_pwm(1000) == 180
    assert fw.throttle_to_pwm(-1000) == 180          # 크기만(방향은 drive_pins)
    assert fw.throttle_to_pwm(1500) == 180           # -1000~1000으로 자름
    assert fw.throttle_to_pwm(25) == 5               # 4.5 → 5 (round()는 4)
    assert fw.throttle_to_pwm(175) == 32             # float32로는 31.5 → 32 (float64로 하면 31)


def test_throttle_table():
    n, bad = mismatches(rows('fw_throttle.csv'), lambda r: fw.throttle_to_pwm(r['th']), lambda r: r['pwm'])
    assert n == 0, f'{n}곳 다름(th, 내 값, 펌웨어): {[(r["th"], g, w) for r, g, w in bad]}'


def test_drive_pins_table():
    n, bad = mismatches(rows('fw_throttle.csv'), lambda r: tuple(fw.drive_pins(r['th'])),
                        lambda r: (r['d7'], r['d6'], r['d4'], r['d5']))
    assert n == 0, f'{n}곳 다름: {[(r["th"], g, w) for r, g, w in bad]}'


def test_drive_pins_never_both_high():
    for th in range(-1100, 1101, 7):
        d7, d6, d4, d5 = fw.drive_pins(th)
        assert not (d7 and d6) and not (d4 and d5)    # 한 드라이버의 IN1·IN2를 함께 켜지 않는다


# ---- 조향 명령 ---------------------------------------------------------------

def test_stn_examples():
    assert fw.stn_to_angle(1000) == 30
    assert fw.stn_to_angle(-1000) == -30
    assert fw.stn_to_angle(-20) == 0                 # C는 0 쪽으로 자름(파이썬 //는 -1)
    assert fw.stn_to_angle(-34) == -1
    assert fw.stn_to_angle(2000) == 30


def test_stn_table():
    n, bad = mismatches(rows('fw_stn.csv'), lambda r: fw.stn_to_angle(r['stn']), lambda r: r['angle'])
    assert n == 0, f'{n}곳 다름: {[(r["stn"], g, w) for r, g, w in bad]}'


# ---- 보정 ---------------------------------------------------------------

def test_calibrate_examples():
    assert fw.calibrate(799, 199) == {'val_min': 199, 'val_max': 799, 'val_mid': 499, 'higher_is_dir1': True}
    assert fw.calibrate(199, 799)['higher_is_dir1'] is False
    assert fw.calibrate(499, 499) is None            # 가변저항이 안 움직임 → CALIB:FAILED
    assert fw.calibrate(250, 299) is None            # 폭 49
    assert fw.calibrate(250, 300) is not None        # 폭 50은 통과


def test_calibrate_table():
    def want(r):
        if not r['ok']:
            return None
        return {'val_min': r['val_min'], 'val_max': r['val_max'], 'val_mid': r['val_mid'],
                'higher_is_dir1': bool(r['higher_is_dir1'])}
    n, bad = mismatches(rows('fw_calib.csv'), lambda r: fw.calibrate(r['p1'], r['p2']), want)
    assert n == 0, f'{n}곳 다름: {[((r["p1"], r["p2"]), g, w) for r, g, w in bad]}'


# ---- 각도와 가변저항 값 ---------------------------------------------------------

def test_angle_table():
    n, bad = mismatches(rows('fw_angle.csv'),
                        lambda r: fw.angle_to_target_pot(r['angle'], cal_of(r['val_min'], r['val_max'], 1)),
                        lambda r: r['target_pot'])
    assert n == 0, f'{n}곳 다름: {[((r["val_min"], r["val_max"], r["angle"]), g, w) for r, g, w in bad]}'


def test_pot_table():
    n, bad = mismatches(rows('fw_pot.csv'),
                        lambda r: fw.pot_to_angle(r['pot'], cal_of(r['val_min'], r['val_max'], 1)),
                        lambda r: r['angle'])
    assert n == 0, f'{n}곳 다름: {[((r["val_min"], r["val_max"], r["pot"]), g, w) for r, g, w in bad]}'


def test_not_calibrated():
    assert fw.pot_to_angle(800, None) == 0
    assert fw.angle_to_target_pot(20, None) == 512
    assert fw.steer_step(None, 20, 300, False)[:3] == (0, 0, 0)


# ---- 조향 한 번 ---------------------------------------------------------------

def test_steer_examples():
    cal = cal_of(199, 799, 1)
    assert fw.steer_step(cal, 0, 499, False) == (0, 0, 0, False)          # 이미 가운데
    assert fw.steer_step(cal, 10, 499, False) == (255, 0, 150, True)      # 값을 키우는 쪽 = 1방향
    assert fw.steer_step(cal, 0, 538, False) == (0, 0, 0, False)          # 3도: 서 있을 때는 4도까지 참음
    assert fw.steer_step(cal, 0, 548, True) == (0, 255, 150, True)        # 4도: 움직이던 중이면 계속
    assert fw.steer_step(cal, 0, 538, True) == (0, 0, 0, False)           # 3도 안: 움직이던 것도 멈춤
    assert fw.steer_step(cal_of(199, 799, 0), 10, 499, False) == (0, 255, 150, True)   # 방향이 반대인 차


def test_steer_table():
    def got(r):
        return tuple(fw.steer_step(cal_of(r['val_min'], r['val_max'], r['higher_is_dir1']), r['angle'], r['pot'],
                                   bool(r['active'])))

    def want(r):
        return (r['d2'], r['d3'], r['d8'], bool(r['active_after']))
    n, bad = mismatches(rows('fw_steer.csv'), got, want)
    assert n == 0, f'{n}곳 다름: {[((r["val_min"], r["higher_is_dir1"], r["angle"], r["pot"], r["active"]), g, w) for r, g, w in bad]}'


@pytest.mark.parametrize('name, n', [('fw_throttle.csv', 2201), ('fw_stn.csv', 2201), ('fw_calib.csv', 676),
                                     ('fw_angle.csv', 486), ('fw_pot.csv', 6144), ('fw_steer.csv', 10998)])
def test_tables_complete(name, n):
    assert len(rows(name)) == n                     # 표가 잘리지 않았는지
