#!/bin/bash
# 3조(team3-1222) 차선·회피 코드 + 우리 차 카메라 값(guide_x 259, vp 296, roi_bot 320)으로 실차 시작. 끄기: ~/stop_s1.sh
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
export ROS_DOMAIN_ID=62
CFG=~/s1_t3/front_1222_fmtc01.yaml; [ "$1" = orig ] && CFG=~/s1_t3/front_1222_team3_orig.yaml  # orig = 3조 원래 카메라 값(430/430/303, 카메라를 기준 영상에 맞춘 뒤)
if ps -eo args | grep -qE "[l]aunch s1_stack|[l]ane_trace"; then echo "이미 켜져 있음. ~/stop_s1.sh 먼저"; exit 1; fi
mkdir -p ~/s1_logs
ros2 launch s1_stack s1_stack.launch.py mode:=mission > ~/s1_logs/launch.log 2>&1 &
sleep 10
PYTHONPATH=$HOME/s1_t3/lane_trace:$PYTHONPATH python3 -c "from lane_trace.lane_trace import main; main()" --ros-args --params-file $CFG > ~/s1_logs/lane_trace.log 2>&1 &
PYTHONPATH=$HOME/s1_t3/obs_evade:$PYTHONPATH python3 -c "from obs_evade.obs_evade import main; main()" --ros-args --params-file $CFG > ~/s1_logs/obs_evade.log 2>&1 &
ros2 run sign_detect sign_detect > ~/s1_logs/sign_detect.log 2>&1 &
echo "켬(3조 코드). 로그: ~/s1_logs/. 조향 보정: grep CALIB ~/s1_logs/launch.log"
