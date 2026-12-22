#!/usr/bin/env bash
# s1_env_check.sh: 노트북 개발 환경 점검(교재 7장). 읽기만 하고 아무것도 바꾸지 않는다.
#
#   bash s1_env_check.sh                 # 작업 공간 ~/s1_ws 기준
#   S1_WS=~/other_ws bash s1_env_check.sh
#
# 줄 머리: OK = 기대대로, !! = 고쳐야 함, -- = 참고(값만 보여 줌).
# 이 스크립트를 실행하기 전에 평소처럼 터미널을 연다(.bashrc가 ROS 환경을 불러온 상태에서 점검한다).

WS="${S1_WS:-$HOME/s1_ws}"
PKGS="lane_trace obs_evade s1_stack sign_detect sllidar_ros2"
DEVS="/dev/arduino_mega /dev/rplidar /dev/cam_lane /dev/cam_front /dev/input/js0"
NBAD=0

ok()   { printf '  OK  %s\n' "$*"; }
bad()  { printf '  !!  %s\n' "$*"; NBAD=$((NBAD + 1)); }
note() { printf '  --  %s\n' "$*"; }

pyver() {   # 모듈 하나의 판 번호(없으면 빈 줄)
  python3 - "$1" <<'EOF' 2>/dev/null
import importlib, sys
m = importlib.import_module(sys.argv[1])
print(getattr(m, '__version__', 'ok'))
EOF
}

echo "[1] 운영체제"
if [ -r /etc/os-release ]; then
  . /etc/os-release
  if [ "$VERSION_ID" = "22.04" ]; then ok "$PRETTY_NAME"; else bad "Ubuntu 22.04가 아님: $PRETTY_NAME (ROS 2 Humble apt 패키지는 22.04용)"; fi
else
  bad "/etc/os-release 없음"
fi

echo "[2] ROS 2"
if [ "$ROS_DISTRO" = "humble" ]; then ok "ROS_DISTRO=humble"; else bad "ROS_DISTRO='${ROS_DISTRO}' (source /opt/ros/humble/setup.bash를 하지 않음)"; fi
if command -v ros2 >/dev/null 2>&1; then ok "ros2 명령: $(command -v ros2)"; else bad "ros2 명령 없음"; fi
note "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-(비어 있음 = 기본 Fast DDS)}"
note "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-(비어 있음 = 0)}, ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-(비어 있음 = 0)}"

echo "[3] 파이썬 패키지"
note "python3 $(python3 -c 'import sys; print(".".join(map(str, sys.version_info[:3])))' 2>/dev/null)"
v=$(pyver setuptools)
if [ "$v" = "58.2.0" ]; then ok "setuptools $v"; else note "setuptools ${v:-없음} (vm_setup.sh는 58.2.0으로 고정)"; fi
v=$(pyver numpy)
if [ -z "$v" ]; then bad "numpy 없음"; elif [ "${v%%.*}" -lt 2 ] 2>/dev/null; then ok "numpy $v"; else bad "numpy $v (2.0 미만이어야 함: apt로 설치한 cv_bridge 등은 numpy 1.x용)"; fi
for m in serial cv2 ultralytics; do
  v=$(pyver $m)
  if [ -n "$v" ]; then ok "$m $v"; else bad "$m 없음"; fi
done

echo "[4] 작업 공간 $WS"
if [ -d "$WS/src" ]; then ok "src 있음"; else bad "$WS/src 없음"; fi
if [ -f "$WS/install/setup.bash" ]; then ok "install/setup.bash 있음(빌드함)"; else bad "install/setup.bash 없음(colcon build를 하지 않음)"; fi
if command -v ros2 >/dev/null 2>&1; then
  for p in $PKGS; do
    pre=$(ros2 pkg prefix "$p" 2>/dev/null)
    case "$pre" in
      "$WS"/install/*) ok "$p → ~${pre#$HOME}";;
      "") bad "$p 못 찾음(빌드하지 않았거나 install/setup.bash를 불러오지 않음)";;
      *) bad "$p가 다른 곳에서 옴: $pre";;
    esac
  done
fi

echo "[5] ~/.bashrc"
if grep -qE '^[[:space:]]*source[[:space:]]+/opt/ros/humble/setup.bash' "$HOME/.bashrc" 2>/dev/null; then
  ok "source /opt/ros/humble/setup.bash"
else
  bad "ROS 2를 불러오는 줄이 없음(새 터미널마다 직접 source 해야 함)"
fi
if grep -qE "^[[:space:]]*source[[:space:]]+(~|\\\$HOME|$HOME)/${WS#$HOME/}/install/setup.bash" "$HOME/.bashrc" 2>/dev/null; then
  ok "source ~/${WS#$HOME/}/install/setup.bash"
else
  bad "작업 공간을 불러오는 줄이 없음(새 터미널마다 직접 source 해야 함)"
fi
grep -E "^[^#]*(RMW_IMPLEMENTATION|ROS_DOMAIN_ID|ROS_LOCALHOST_ONLY)" "$HOME/.bashrc" 2>/dev/null | while read -r l; do note "$l"; done
grep -E "^[^#]*source .*/install/setup.bash" "$HOME/.bashrc" 2>/dev/null | grep -v "${WS#$HOME/}/install" | while read -r l; do note "다른 작업 공간도 불러옴: $l"; done

echo "[6] 권한과 장치"
for g in dialout video; do
  if id -nG | tr ' ' '\n' | grep -qx "$g"; then ok "그룹 $g"; else bad "그룹 $g에 없음(sudo usermod -aG $g \$USER 뒤 다시 로그인)"; fi
done
for d in $DEVS; do
  if [ -e "$d" ]; then ok "$d → $(readlink -f "$d")"; else note "$d 없음(꽂지 않았거나 udev 규칙이 이 장치를 모름)"; fi
done

echo
if [ "$NBAD" -eq 0 ]; then echo "결과: 고칠 것 없음"; else echo "결과: 고칠 것 ${NBAD}개(!! 줄)"; fi
