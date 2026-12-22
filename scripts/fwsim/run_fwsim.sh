#!/usr/bin/env bash
# S1.ino(초음파 확장)를 simavr에서 돌려 확인한다. 필요: gcc-avr, avr-libc, simavr, libsimavr-dev, libelf-dev,
#   ArduinoCore-avr 소스(CORE 환경변수, 기본 ~/ArduinoCore-avr)
# 확인 항목: 보정 완료, US 줄 형식과 값, 6개 측정 순서(lf,rf,lm,rm,lr,rr)와 180ms 주기, 중복 US:ON 무시,
#           US:OFF 뒤 멈춤, 측정 중에도 조향 명령(STN 1000)을 따라감, 반사파가 없을 때(-1)도 주기 유지
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-/tmp/s1_fwsim}
mkdir -p "$OUT"
CORE=${CORE:-$HOME/ArduinoCore-avr} bash "$HERE/avr_build.sh" "$HERE/../../Arduino/S1/S1.ino" "$OUT/build"
gcc -O2 -o "$OUT/fwsim" "$HERE/fwsim.c" -I/usr/include/simavr -lsimavr -lpthread 2>/dev/null || \
  gcc -O2 -o "$OUT/fwsim" "$HERE/fwsim.c" -I/usr/include/simavr -lsimavr -lelf -lpthread
"$OUT/fwsim" "$OUT/build/sketch.elf" > "$OUT/basic.log"
"$OUT/fwsim" "$OUT/build/sketch.elf" nosensor > "$OUT/nosensor.log"
python3 - "$OUT/basic.log" "$OUT/nosensor.log" <<'PY'
import re, sys
def load(p):
    L = open(p).read().splitlines()
    us = [(float(l.split()[0]), l.split(' RX ')[1]) for l in L if ' RX US:' in l]
    trig = {int(m.group(1)): (float(m.group(2)), float(m.group(3))) for m in
            (re.match(r'TRIG (\d) n=\d+ first=([\d.]+) last=[\d.]+ mean_period=([\d.]+)', l) for l in L) if m}
    pot = float(re.search(r'pot=(\d+)', [l for l in L if l.startswith('END')][0]).group(1))
    return L, us, trig, pot
ok = True
def check(c, msg):
    global ok
    print(('OK   ' if c else 'FAIL ') + msg); ok &= c
L, us, trig, pot = load(sys.argv[1])
check(any('CALIB:DONE' in l for l in L), 'calibration done')
check(not any('UNKNOWN' in l for l in L), 'no UNKNOWN lines (US:ON/OFF understood)')
vals = [list(map(int, s[3:].split(','))) for _, s in us]
exp = [30, 45, -1, 100, 150, 12]
check(all(all((e < 0 and v == -1) or abs(v - e) <= 2 for v, e in zip(row, exp)) for row in vals), f"US values within 2 cm of {exp} (first {vals[0]})")
gaps = [b[0] - a[0] for a, b in zip(us, us[1:])]
check(all(0.17 <= g <= 0.19 for g in gaps), f'line period 170~190 ms (min {min(gaps)*1000:.0f}, max {max(gaps)*1000:.0f})')
order = sorted(range(6), key=lambda i: trig[i][0])
check(order == [0, 3, 1, 4, 2, 5], f'ping order lf,rf,lm,rm,lr,rr (got {order})')
check(all(abs(trig[i][1] - 0.180) < 0.003 for i in range(6)), 'each sensor every ~180 ms')
check(all(t < 8.2 for t, _ in us), 'no US lines after US:OFF')
check(pot >= 760, f'steering followed STN 1000 while measuring (pot {pot:.0f}, val_max 799, deadband 30)')
L2, us2, trig2, pot2 = load(sys.argv[2])
check(all(s == 'US:-1,-1,-1,-1,-1,-1' for _, s in us2), 'no echo -> -1')
g2 = [b[0] - a[0] for a, b in zip(us2, us2[1:])]
check(all(0.17 <= g <= 0.19 for g in g2), 'no echo: period kept')
check(pot2 >= 760, 'no echo: steering still followed')
sys.exit(0 if ok else 1)
PY
