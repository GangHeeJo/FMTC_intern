#!/usr/bin/env bash
# fault_drill: 차 없이 고장을 일부러 넣고 s1_diag로 찾아보는 연습(교재 25장).
#   사용: fault_drill.sh <시나리오> <결과 폴더>
#   시나리오: ok(정상) | stall(신호 끊김) | twin(차선 노드 둘) | usb(USB 빠짐) | name(토픽 이름 틀림)
#             | stop(정지 모드) | calib(조향 보정 실패) | joy(수동 주행 중 패드 빠짐)
#   실제 노드 4개(joy_to_twist, cmd_mux, decision_auto, serial_sender)를 s1_stack.yaml로 켜고,
#   입력은 bench_inputs.py, 아두이노는 bench_arduino.py(가상 포트)가 맡는다.
#   REC=1을 앞에 붙이면 /cmd_lane·/light_stop·/cmd_auto·/cmd_out·/drive_mode를 <결과 폴더>/bag에 녹화한다.
#   미리: s1_stack을 빌드하고 그 install/setup.bash를 S1_WS_SETUP에 지정(기본 ~/s1_ws/install/setup.bash)
SC=${1:-ok}; OUT=${2:-/tmp/s1_drill_$SC}
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"
source "${S1_WS_SETUP:-$HOME/s1_ws/install/setup.bash}"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((100 + RANDOM % 100))} ROS_LOCALHOST_ONLY=1
SHARE=$(ros2 pkg prefix s1_stack)/share/s1_stack/config
LINK=/tmp/s1_bench_tty_$$
T=40                                    # 시나리오 길이(초)

BENCH_ARGS=(); IN_ARGS=(--auto-at 6)
case "$SC" in
  ok)    ;;
  stall) IN_ARGS+=(--sign-stall 1.5 --stall-from 12) ;;
  twin)  ;;
  usb)   BENCH_ARGS+=(--drop-at 20 --down 4) ;;
  name)  IN_ARGS+=(--ros-args -r /cmd_lane:=/lane/cmd_lane) ;;
  stop)  IN_ARGS+=(--stop-at 14) ;;
  calib) BENCH_ARGS+=(--calib-fail) ;;
  joy)   IN_ARGS=(--manual-at 6 --joy-lost-at 18) ;;
  *) echo "모르는 시나리오: $SC"; exit 1 ;;
esac

PIDS=()
run() { local log=$1; shift; setsid "$@" > "$log" 2>&1 & PIDS+=($!); disown; }
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 2
  for p in "${PIDS[@]}"; do kill -9 -- -"$p" 2>/dev/null; done
  rm -f "$LINK"
}
trap cleanup EXIT

run "$OUT/bench_arduino.log" python3 "$HERE/bench_arduino.py" --link "$LINK" --seconds $((T + 5)) "${BENCH_ARGS[@]}"
sleep 1
run "$OUT/serial_sender.log" ros2 run s1_stack serial_sender --ros-args --params-file "$SHARE/s1_stack.yaml" -p port:="$LINK"
run "$OUT/cmd_mux.log" ros2 run s1_stack cmd_mux --ros-args --params-file "$SHARE/s1_stack.yaml"
run "$OUT/joy_to_twist.log" ros2 run s1_stack joy_to_twist --ros-args --params-file "$SHARE/s1_stack.yaml"
run "$OUT/decision_auto.log" ros2 run s1_stack decision_auto
run "$OUT/bench_inputs.log" python3 "$HERE/bench_inputs.py" --seconds $((T + 5)) "${IN_ARGS[@]}"
if [ "$SC" = twin ]; then           # 시험하다 남겨 둔 차선 노드가 다른 조향을 보냄
  run "$OUT/bench_inputs2.log" python3 "$HERE/bench_inputs.py" --seconds $((T + 5)) --no-joy --no-sign --lane-steer -400
fi
if [ -n "${REC:-}" ]; then          # REC=1이면 주요 토픽을 bag으로 남김(그림용)
  rm -rf "$OUT/bag"
  run "$OUT/bag.log" ros2 bag record -o "$OUT/bag" /cmd_lane /light_stop /cmd_auto /cmd_out /drive_mode
fi
sleep 22                            # 6초에 자동(A), 그 뒤 고장이 드러날 때까지
python3 "$HERE/s1_diag.py" --seconds 8 --no-dev \
    --nodes joy_to_twist cmd_mux decision_auto serial_sender bench_inputs --dump "$OUT/stamps.json" > "$OUT/diag.txt" 2>&1
sleep $((T - 30))
cat "$OUT/diag.txt"
