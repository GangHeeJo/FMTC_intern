#!/usr/bin/env python3
"""2장 코드 만들기 시험: 펌웨어(.ino)가 세 가지 안전 동작을 지키는지 simavr로 확인한다.

    python3 check_safety.py ~/s1_ws/src/S1/Arduino/S1/S1.ino      # 지금 펌웨어
    python3 check_safety.py my_S1/S1.ino                           # 고친 펌웨어

확인하는 것(scripts/fwsim/fwsafe.c의 각본 세 개)
  timeout   명령을 받는 동안은 바퀴가 돌고, 명령이 끊기면 1.8~2.2초 안에 바퀴가 멈춘다(통신 끊김 정지)
  stop      멈춤 명령(TH:0)을 받으면 0.1초 안에 바퀴가 멈춘다
  calibfail 조향 보정에 실패하면 TH 명령을 받아도 바퀴가 돌지 않는다
  recal     달리는 중에 다시 보정(CAL:START)하면 보정하는 동안 바퀴가 멈춘다
  (셋 모두) 켜진 뒤 조향 보정 중에는 바퀴가 돌지 않는다
필요: gcc-avr avr-libc simavr libsimavr-dev libelf-dev, ArduinoCore-avr(~/ArduinoCore-avr)
끝 상태: 모두 맞으면 0, 하나라도 틀리면 1
"""
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FWSIM = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'scripts', 'fwsim'))
LINE = re.compile(r'^\s*([\d.]+)\s+L=\s*([+-]\d+)%\s+R=\s*([+-]\d+)%\s+steer=([+-]\d)')


def run(ino, out):
    """세 각본을 한 번에 돌려 {각본: 출력}"""
    env = dict(os.environ, INO=os.path.abspath(ino), OUT=out)
    r = subprocess.run(['bash', os.path.join(FWSIM, 'run_fwsafe.sh'), 'timeout', 'stop', 'calibfail', 'recal'], env=env,
                       capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f'빌드·실행 실패:\n{r.stderr[-2000:]}')
    parts, name = {}, None
    for line in r.stdout.splitlines():
        if line.startswith('각본 '):
            name = line.split()[1]
            parts[name] = []
        elif name:
            parts[name].append(line)
    return {k: '\n'.join(v) for k, v in parts.items()}


def parse(text):
    """바퀴 출력 변화 [(t, L, R, steer)], 받은 줄 [(t, 글)], 보낸 표시 [(t, 글)]"""
    drive, rx, tx = [], [], []
    for line in text.splitlines():
        m = LINE.match(line)
        if m:
            drive.append((float(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))))
        elif ' RX ' in line:
            t, s = line.split(' RX ', 1)
            rx.append((float(t), s))
        elif ' TX ' in line:
            t, s = line.split(' TX ', 1)
            tx.append((float(t), s))
    return drive, rx, tx


def level_at(drive, t):
    """t초에 바퀴 출력(L, R)"""
    cur = (0, 0)
    for ti, l, r, _ in drive:
        if ti <= t:
            cur = (l, r)
    return cur


def first_change_after(drive, t0, pred):
    for ti, l, r, _ in drive:
        if ti >= t0 and pred(l, r):
            return ti
    return None


def check(ino):
    results = []

    def ok(cond, msg):
        results.append(bool(cond))
        print(('OK   ' if cond else 'FAIL ') + msg)
    with tempfile.TemporaryDirectory() as tmp:
        outs = {s: parse(t) for s, t in run(ino, tmp).items()}
    for s, (drive, rx, _tx) in outs.items():
        if s == 'recal':
            continue
        done = [t for t, m in rx if m.startswith('CALIB:DONE') or m.startswith('CALIB:FAILED')]
        end = done[0] if done else 9.0
        ok(all(l == 0 and r == 0 for t, l, r, _ in drive if t <= end), f'{s}: 조향 보정 중({end:.1f} s까지) 바퀴 정지')
    drive, rx, tx = outs['timeout']
    ok(any(m == 'CALIB:DONE' for _, m in rx), 'timeout: 조향 보정 완료')
    ok(level_at(drive, 11.0) != (0, 0), f'timeout: 명령을 받는 동안 바퀴가 돈다(11 s에 {level_at(drive, 11.0)})')
    cut = [t for t, m in tx if '끊음' in m][0]
    stop_t = first_change_after(drive, cut, lambda l, r: l == 0 and r == 0)
    ok(stop_t is not None and 1.8 <= stop_t - cut <= 2.2,
       f'timeout: 명령이 끊기고 {stop_t - cut:.2f} s 뒤 정지(1.8~2.2 s)' if stop_t else 'timeout: 명령이 끊긴 뒤 멈추지 않음')
    drive, rx, tx = outs['stop']
    zero = [t for t, m in tx if m.startswith('TH:0')][0]
    stop_t = first_change_after(drive, zero, lambda l, r: l == 0 and r == 0)
    ok(level_at(drive, 11.0) != (0, 0) and stop_t is not None and stop_t - zero <= 0.1,
       f'stop: 멈춤 명령 {stop_t - zero:.3f} s 뒤 정지(0.1 s 안)' if stop_t else 'stop: 멈춤 명령에 멈추지 않음')
    drive, rx, tx = outs['calibfail']
    ok(any(m.startswith('CALIB:FAILED') for _, m in rx), 'calibfail: 보정 실패를 알림(CALIB:FAILED)')
    moving = [(t, l, r) for t, l, r, _ in drive if l != 0 or r != 0]
    ok(not moving, 'calibfail: 보정 실패 뒤 TH 명령에도 바퀴가 돌지 않음' if not moving
       else f'calibfail: 보정 실패인데 {moving[0][0]:.2f} s에 바퀴가 돎(L={moving[0][1]}%)')
    drive, rx, tx = outs['recal']
    cal = [t for t, m in tx if m.startswith('CAL:START')][0]
    starts = [t for t, m in rx if m == 'CALIB:START' and t >= cal]
    dones = [t for t, m in rx if (m == 'CALIB:DONE' or m.startswith('CALIB:FAILED')) and t >= cal]
    if starts and dones:
        a, b = starts[0], dones[0]
        bad = [t for t, l, r, _ in drive if a + 0.01 <= t < b and (l != 0 or r != 0)]
        still = level_at(drive, a + 0.01) != (0, 0)
        ok(not bad and not still, f'recal: 다시 보정하는 동안({a:.1f}~{b:.1f} s) 바퀴 정지' if not bad and not still
           else f'recal: 다시 보정하는 동안 바퀴가 돎({a:.1f}~{b:.1f} s)')
    else:
        ok(False, 'recal: CAL:START에 보정을 다시 하지 않음')
    print(f'결과: {sum(results)}/{len(results)} 맞음')
    return 0 if all(results) else 1


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    sys.exit(check(sys.argv[1]))
