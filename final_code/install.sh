#!/bin/bash
# 한 줄 설치: curl -sL https://raw.githubusercontent.com/GangHeeJo/FMTC_intern/1221/final_code/install.sh | bash
# ~/s1_final 에 이 패키지를 설치한다(기존 ~/s1_final 은 ~/s1_final_백업_시각 으로 옮김). 코드·설정은 수정 없이 그대로.
set -e
T=$(mktemp -d); git clone -q --depth 1 -b 1221 https://github.com/GangHeeJo/FMTC_intern.git "$T/r"
[ -d ~/s1_final ] && mv ~/s1_final ~/s1_final_백업_$(date +%m%d_%H%M)
cp -r "$T/r/final_code" ~/s1_final
chmod +x ~/s1_final/*.sh ~/s1_final/tools/*.sh; cp ~/s1_final/stop_s1.sh ~/stop_s1.sh; rm -rf "$T"
for d in /dev/arduino_mega /dev/cam_lane /dev/cam_front /dev/rplidar; do [ -e $d ] || echo "경고: $d 없음 (USB 확인 또는 udev 규칙 필요)"; done
echo "설치 끝. 다음: ~/s1_final/cam.sh (카메라 맞추기) -> ~/s1_final/tools/auto_tune.sh (자동 튜닝)"
