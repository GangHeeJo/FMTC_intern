#!/bin/bash
# 카메라 맞추기: 스택을 켜고 cam_align 창을 띄운다. 창을 닫으면(q) 스택도 끈다. 처음 한 번 이 차의 기준 사진을 만들려면: ~/s1_final/cam.sh --lane
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-62}
~/stop_s1.sh >/dev/null 2>&1; mkdir -p ~/s1_logs
ros2 launch s1_stack s1_stack.launch.py mode:=mission > ~/s1_logs/launch.log 2>&1 &
sleep 8
PYTHONPATH=$HOME/s1_final/obs_evade:$PYTHONPATH python3 ~/s1_final/scripts/lane_tuning/cam_align.py "$@"
~/stop_s1.sh
