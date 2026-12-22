#!/usr/bin/env bash
# s1stop (교재 21장 판): 노트북에서 조이스틱 Y(정지)를 흉내 내 cmd_mux를 정지 모드로 바꾼다.
#   실무 안내서 v2.1의 s1stop과 같되, /joy를 받는 노드(cmd_mux, joy_to_twist, 녹화기 …)를 모두 찾은 뒤에 보낸다.
#   v2.1 판은 첫 노드를 찾자마자 3번(0.2초) 보내고 끝나서, 녹화기를 켠 경우 cmd_mux가 못 받는 일이 있었다
#   (모형 시험 20번 중 2번). 이 판은 같은 시험 20번 모두 정지.
# 설치: cp s1stop.sh ~/.local/bin/s1stop && chmod +x ~/.local/bin/s1stop
# 사용: 주행 전에 빈 터미널에 s1stop을 입력해 두고, 위급할 때 Enter. 보통은 key_control의 아무 키가 더 빠르다.
# 정지 버튼 번호를 바꿨다면 BTN_STOP=<번호> s1stop

BTN_STOP="${BTN_STOP:-3}"
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f "$HOME/s1_ws/install/setup.bash" ] && source "$HOME/s1_ws/install/setup.bash"

buttons=""
for i in $(seq 0 11); do
  if [ "$i" -eq "$BTN_STOP" ]; then b=1; else b=0; fi
  buttons="${buttons:+$buttons,}$b"
done

# /joy를 받는 노드 수. 모르면 1
N=$(ros2 topic info /joy 2>/dev/null | awk '/Subscription count/ {print $3}')
case "$N" in ''|*[!0-9]*|0) N=1 ;; esac
echo "[s1stop] /joy 받는 노드 ${N}개를 찾은 뒤 버튼 ${BTN_STOP}을 3번 보냄 (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0})"
ros2 topic pub -w "$N" -t 3 -r 10 /joy sensor_msgs/msg/Joy \
  "{axes: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], buttons: [${buttons}]}" >/dev/null
echo "[s1stop] 완료. 차가 멈췄는지 눈으로 확인 (정지 모드면 1초 뒤부터 /cmd_out이 멈춤)"
