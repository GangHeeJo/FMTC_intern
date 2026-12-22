#!/usr/bin/env bash
# run_fwpty: S1.ino를 빌드해 fwpty(가상 아두이노 시리얼 포트)로 돌린다(교재 5장). 차 없이 실행. Ctrl+C로 끝냄.
#   필요(2장과 같음): gcc-avr avr-libc simavr libsimavr-dev libelf-dev, ArduinoCore-avr 소스(CORE, 기본 ~/ArduinoCore-avr)
#   사용: run_fwpty.sh [링크 경로(기본 ~/fw_arduino)] [stuck]      INO=다른.ino run_fwpty.sh  (고친 펌웨어로)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
INO=${INO:-$HERE/../../Arduino/S1/S1.ino}
OUT=${OUT:-/tmp/s1_fwpty_$USER}
mkdir -p "$OUT"
CORE=${CORE:-$HOME/ArduinoCore-avr} bash "$HERE/avr_build.sh" "$INO" "$OUT/build" > "$OUT/build.log"
gcc -O2 -o "$OUT/fwpty" "$HERE/fwpty.c" -I/usr/include/simavr -lsimavr -lelf -lpthread
exec "$OUT/fwpty" "$OUT/build/sketch.elf" "${1:-$HOME/fw_arduino}" ${2:-}
