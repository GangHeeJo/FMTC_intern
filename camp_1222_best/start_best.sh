#!/bin/bash
# 3조 원본 설정으로 시작(코드·yaml 수정 없음). 끄기: ~/stop_s1.sh
# 설치: 이 폴더 전체를 차 노트북 ~/s1_t3/ 로 복사 (lane_trace, obs_evade, steer_net, s1_stack, yaml)
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
export ROS_DOMAIN_ID=62
CFG=~/s1_t3/front_1222_team3.yaml
if ps -eo args | grep -qE "[l]aunch s1_stack|[l]ane_trace"; then echo "이미 켜져 있음. ~/stop_s1.sh 먼저"; exit 1; fi
mkdir -p ~/s1_logs
ros2 launch s1_stack s1_stack.launch.py mode:=mission auto_params:=$CFG > ~/s1_logs/launch.log 2>&1 &
sleep 10
PYTHONPATH=$HOME/s1_t3/lane_trace:$PYTHONPATH python3 -c "from lane_trace.lane_trace import main; main()" --ros-args --params-file $CFG > ~/s1_logs/lane_trace.log 2>&1 &
PYTHONPATH=$HOME/s1_t3/obs_evade:$PYTHONPATH python3 -c "from obs_evade.obs_evade import main; main()" --ros-args --params-file $CFG > ~/s1_logs/obs_evade.log 2>&1 &
ros2 run sign_detect sign_detect --ros-args --params-file $CFG > ~/s1_logs/sign_detect.log 2>&1 &
echo "켬(최적 설정). 보정: grep CALIB ~/s1_logs/launch.log | tail -5  (val_mid 714~727이면 출발)"
