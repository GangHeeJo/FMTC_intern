#!/usr/bin/env bash
# 실제 ROS 노드 + 가짜 아두이노(fake_arduino.py)로 주차 미션을 처음부터 끝까지 실시간으로 돌린다.
#   사용: ros_integration_test.sh <칸 1~4> <출발 1~4> <최대 조향각(도)> <결과 폴더>
#   미리: s1_stack을 빌드하고 그 install/setup.bash를 S1_WS_SETUP에 지정(기본 ~/s1_ws/install/setup.bash)
SLOT=$(( ${1:-3} - 1 )); START=$(( ${2:-1} - 1 )); DMAX=${3:-25}; OUT=${4:-/tmp/s1_it}   # 내부 번호 0~3
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"
source "${S1_WS_SETUP:-$HOME/s1_ws/install/setup.bash}"
# 시험마다 다른 도메인(다른 ROS 노드와 섞이지 않게)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((100 + RANDOM % 100))} ROS_LOCALHOST_ONLY=1
SHARE=$(ros2 pkg prefix s1_stack)/share/s1_stack/config
LINK=/tmp/s1_fake_tty_$$

# 가짜 차의 '실측값'(원을 그려 잰 회전 반경, 90° 시간, 속도)을 park_mission에 준다
python3 - "$DMAX" > "$OUT/measured.yaml" <<PY
import sys, math
sys.path.insert(0, "$HERE")
import park_sim as ps
cfg = ps.SimCfg(dmax_deg=float(sys.argv[1]))
R = ps.effective_radius(cfg, ps.Car())
t90 = R * math.pi / 2 / cfg.v_true
print(f"park_mission:\n  ros__parameters:\n    turning_radius: {R:.3f}\n    turn_time_rev: {t90:.2f}\n    turn_time_fwd: {t90:.2f}\n    v_park: {cfg.v_true}")
PY

python3 "$HERE/fake_arduino.py" --link "$LINK" --slot "$SLOT" --start "$START" --dmax "$DMAX" \
    --out "$OUT/result.json" > "$OUT/fake.log" 2>&1 &
FAKE=$!
sleep 1
if [ -n "$(ros2 node list 2>/dev/null)" ]; then echo "다른 노드가 이 도메인에 있음: $(ros2 node list)"; exit 1; fi
PIDS=()
# 각 노드를 따로 프로세스 그룹으로 켬(setsid) → 끝에서 그룹째 종료('ros2 run'만 죽이면 노드가 남음)
run() { local log=$1; shift; setsid "$@" > "$log" 2>&1 & PIDS+=($!); }
run "$OUT/serial_sender.log" ros2 run s1_stack serial_sender --ros-args --params-file "$SHARE/s1_stack.yaml" \
    --params-file "$SHARE/mode_mission.yaml" -p port:="$LINK"
run "$OUT/cmd_mux.log" ros2 run s1_stack cmd_mux --ros-args --params-file "$SHARE/s1_stack.yaml"
run "$OUT/decision_auto.log" ros2 run s1_stack decision_auto --ros-args --params-file "$SHARE/front_1019.yaml" \
    --params-file "$SHARE/mode_mission.yaml"
run "$OUT/mission_manager.log" ros2 run s1_stack mission_manager --ros-args --params-file "$SHARE/mode_mission.yaml"
run "$OUT/park_mission.log" ros2 run s1_stack park_mission --ros-args --params-file "$SHARE/mode_mission.yaml" \
    --params-file "$OUT/measured.yaml"
sleep 6
ros2 topic pub --once /mission_select std_msgs/msg/String "{data: parking}" > /dev/null
sleep 3
echo "us sample: $(timeout 5 ros2 topic echo --once /us/rr sensor_msgs/msg/Range 2>/dev/null | grep -E '^range' )"
BTN_A="1,0,0,0,0,0,0,0,0,0,0,0"; BTN_0="0,0,0,0,0,0,0,0,0,0,0,0"; BTN_Y="0,0,0,1,0,0,0,0,0,0,0,0"
joy() { ros2 topic pub --once /joy sensor_msgs/msg/Joy "{axes: [0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0], buttons: [$1]}" > /dev/null; }
joy "$BTN_A"; joy "$BTN_0"          # 출발 (key_control의 Space와 같음)
echo "start pressed at $(date +%T)"
wait $FAKE
joy "$BTN_Y"; joy "$BTN_0"          # 정지
for p in "${PIDS[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 2
for p in "${PIDS[@]}"; do kill -9 -- -"$p" 2>/dev/null; done
grep RESULT "$OUT/fake.log"
grep "\[park\]" "$OUT/park_mission.log" | sed 's/^.*\[park\]/[park]/' | head -30
