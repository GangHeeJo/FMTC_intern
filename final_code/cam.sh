#!/bin/bash
# 카메라 맞추기: 스택을 켜고 cam_align 창을 띄운다. 창을 닫으면(q) 스택도 끈다. 처음 한 번 이 차의 기준 사진을 만들려면: ~/s1_final/cam.sh --lane
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
[ -n "${ROS_DOMAIN_ID:-}" ] || { [ "$(hostname)" = fmtc01 ] && export ROS_DOMAIN_ID=62 || { echo "[중단] ROS_DOMAIN_ID 가 설정 안 됨. ~/.bashrc 에 자기 조 값을 넣고 새 터미널에서 다시 하세요 (다른 조 차와 섞임 방지)"; exit 1; }; }
~/stop_s1.sh >/dev/null 2>&1; mkdir -p ~/s1_logs
ros2 launch s1_stack s1_stack.launch.py mode:=mission > ~/s1_logs/launch.log 2>&1 &
sleep 8
PYTHONPATH=$HOME/s1_final/obs_evade:$PYTHONPATH python3 ~/s1_final/scripts/lane_tuning/cam_align.py "$@"
~/stop_s1.sh
