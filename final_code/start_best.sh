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
# 주행 기록(문제 생겼을 때 원인 분석): ~/drive_bags/<날짜_시각>/ 에 제어값 로스백(bag)과 사진(frames, 초당 2장). 영상 전체를 녹화하는 것보다 용량이 수십 분의 1.
# ~/stop_s1.sh 로 끄면 같이 끝남. 기록 안 하려면 S1_NOBAG=1 을 앞에 붙임
if [ -z "${S1_NOBAG:-}" ]; then R=~/drive_bags/$(date +%m%d_%H%M%S); mkdir -p $R
  ros2 bag record -o $R/bag /cmd_lane /cmd_out /drive_mode /lane_detected /light_stop /light_green /cross_stop > ~/s1_logs/bag.log 2>&1 &
  python3 ~/s1_final/tools/frame_saver.py $R/frames 2 > ~/s1_logs/frames.log 2>&1 &
  echo "주행 기록 중: $R"; fi
echo "켬(최적 설정). 보정: grep CALIB ~/s1_logs/launch.log | tail -5  (val_mid 714~727이면 출발)"
