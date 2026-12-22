#!/bin/bash
# 최종 코드 기본 설정으로 시작(오토튠을 했으면 그 결과 사용). 끄기: ~/stop_s1.sh
# 설치: 이 폴더 전체를 차 노트북 ~/s1_final/ 로 복사 (lane_trace, obs_evade, steer_net, s1_stack, yaml)
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
[ -n "${ROS_DOMAIN_ID:-}" ] || { [ "$(hostname)" = fmtc01 ] && export ROS_DOMAIN_ID=62 || { echo "[중단] ROS_DOMAIN_ID 가 설정 안 됨. ~/.bashrc 에 자기 조 값을 넣고 새 터미널에서 다시 하세요 (다른 조 차와 섞임 방지)"; exit 1; }; }
CFG=~/s1_final/front_final.yaml
[ -f ~/s1_final/front_$(hostname)_tuned.yaml ] && CFG=~/s1_final/front_$(hostname)_tuned.yaml   # 오토튠을 했으면 그 값 사용
echo "설정: $CFG"
if ps -eo args | grep -qE "[l]aunch s1_stack|[l]ane_trace"; then echo "이미 켜져 있음. ~/stop_s1.sh 먼저"; exit 1; fi
mkdir -p ~/s1_logs
ros2 launch s1_stack s1_stack.launch.py mode:=mission auto_params:=$CFG > ~/s1_logs/launch.log 2>&1 &
sleep 10
PYTHONPATH=$HOME/s1_final/lane_trace:$PYTHONPATH python3 -c "from lane_trace.lane_trace import main; main()" --ros-args --params-file $CFG > ~/s1_logs/lane_trace.log 2>&1 &
PYTHONPATH=$HOME/s1_final/obs_evade:$PYTHONPATH python3 -c "from obs_evade.obs_evade import main; main()" --ros-args --params-file $CFG > ~/s1_logs/obs_evade.log 2>&1 &
ros2 run sign_detect sign_detect --ros-args --params-file $CFG > ~/s1_logs/sign_detect.log 2>&1 &
echo "켬(최적 설정). 보정: grep CALIB ~/s1_logs/launch.log | tail -5  (val_mid 714~727이면 출발)"
