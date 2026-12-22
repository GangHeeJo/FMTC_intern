#!/usr/bin/env bash
# run_fwsafe: S1.ino를 빌드해 fwsafe(안전 동작 하네스)로 각본을 돌린다(교재 2장). 차 없이 실행.
#   필요: gcc-avr avr-libc simavr libsimavr-dev libelf-dev, ArduinoCore-avr 소스(CORE, 기본 ~/ArduinoCore-avr)
#   사용: run_fwsafe.sh [각본…]            # 기본: timeout stop calibfail recal, 펌웨어는 Arduino/S1/S1.ino
#         INO=다른.ino run_fwsafe.sh calibfail
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
INO=${INO:-$HERE/../../Arduino/S1/S1.ino}
OUT=${OUT:-/tmp/s1_fwsafe}
mkdir -p "$OUT"
CORE=${CORE:-$HOME/ArduinoCore-avr} bash "$HERE/avr_build.sh" "$INO" "$OUT/build" > "$OUT/build.log"
gcc -O2 -o "$OUT/fwsafe" "$HERE/fwsafe.c" -I/usr/include/simavr -lsimavr -lelf -lpthread
[ $# -eq 0 ] && set -- timeout stop calibfail recal
for s in "$@"; do
  "$OUT/fwsafe" "$OUT/build/sketch.elf" "$s" 2>/dev/null | grep -v "^Loaded "
  echo
done
