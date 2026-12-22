#!/bin/bash
# 신호등 확인: 차를 횡단보도 정지선 앞에 놓고 신호등을 켠 상태에서 실행. 창을 닫으면(q) 스택도 끈다.
#   ~/s1_final/light.sh            (창이 있으면 영상 위에 판정, 없으면 글자로만 판정)
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-62}
~/stop_s1.sh >/dev/null 2>&1; mkdir -p ~/s1_logs
ros2 launch s1_stack s1_stack.launch.py mode:=mission > ~/s1_logs/launch.log 2>&1 &
sleep 8
CFG=~/s1_final/front_final.yaml; [ -f ~/s1_final/front_$(hostname)_tuned.yaml ] && CFG=~/s1_final/front_$(hostname)_tuned.yaml
ros2 run sign_detect sign_detect --ros-args --params-file $CFG > ~/s1_logs/sign_detect.log 2>&1 &   # 실제 신호등 노드도 켜서 "정지/초록" 판단까지 같이 봄
sleep 6
if [ -n "$DISPLAY" ]; then python3 ~/s1_final/tools/light_check.py --yaml $CFG "$@"
else python3 ~/s1_final/tools/light_check.py --yaml $CFG --once ~/s1_logs/light.png "$@"; echo "사진: ~/s1_logs/light.png"; fi
~/stop_s1.sh >/dev/null 2>&1
