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
OUT=$(mktemp)
if [ -n "$DISPLAY" ]; then python3 ~/s1_final/tools/light_check.py --yaml $CFG "$@" | tee $OUT
else python3 ~/s1_final/tools/light_check.py --yaml $CFG --once ~/s1_logs/light.png "$@" | tee $OUT; echo "사진: ~/s1_logs/light.png"; fi
# 실제로 감지된 확신도보다 기준값(threshold)이 높으면, 이 차 설정(tuned yaml)의 기준값만 낮춘다
REC=$(grep '^RECOMMEND ' $OUT | sed 's/RECOMMEND //'); rm -f $OUT
if [ -n "$REC" ]; then
  Y=~/s1_final/front_$(hostname)_tuned.yaml; [ -f $Y ] || cp ~/s1_final/front_final.yaml $Y
  for kv in $REC; do k=${kv%%=*}; v=${kv##*=}; old=$(grep -E "^ *$k:" $Y | head -1 | sed -E 's/^[^:]*: *([0-9.]+).*/\1/'); sed -i -E "s/^( *$k: *)[0-9.]+/\1$v/" $Y; echo "[OK] $k $old -> $v (이 차 설정에 저장: $Y)"; done
else echo "[OK] 신호등 기준값은 그대로(실제 확신도가 기준보다 충분히 높음)"; fi
~/stop_s1.sh >/dev/null 2>&1
