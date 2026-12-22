#!/bin/bash
# 이 한 줄이면 설치부터 카메라 확인, 자동 튜닝까지 끝까지 진행:
#   curl -sL https://raw.githubusercontent.com/GangHeeJo/FMTC_intern/1221/final_code/install.sh | bash
# 설치만 하려면 앞에 S1_NORUN=1 을 붙임. 기존 ~/s1_final 은 ~/s1_final_백업_시각 으로 옮기고, 이 차의 튜닝 결과·카메라 기준 사진은 새 폴더로 가져옴.
[ -n "$SSH_CONNECTION" ] && { echo "[중단] ssh로 접속한 터미널입니다. 카메라 창과 주행 안전 때문에 차 노트북 앞에서 직접 실행하세요."; exit 1; }
set -e
trap 'echo "[실패] 설치 중 오류. 인터넷 연결 확인 후 같은 명령을 다시 실행하세요."' ERR
T=$(mktemp -d); git clone -q --depth 1 -b 1221 https://github.com/GangHeeJo/FMTC_intern.git "$T/r"
OLD=""; if [ -d ~/s1_final ]; then OLD=~/s1_final_백업_$(date +%m%d_%H%M); mv ~/s1_final "$OLD"; fi
cp -r "$T/r/final_code" ~/s1_final
if [ -n "$OLD" ]; then cp "$OLD"/front_*_tuned.yaml ~/s1_final/ 2>/dev/null || true; cp "$OLD"/scripts/lane_tuning/cam_ref_local.png ~/s1_final/scripts/lane_tuning/ 2>/dev/null || true; fi
chmod +x ~/s1_final/*.sh ~/s1_final/tools/*.sh; cp ~/s1_final/stop_s1.sh ~/stop_s1.sh; rm -rf "$T"
for d in /dev/arduino_mega /dev/cam_lane /dev/cam_front /dev/rplidar; do [ -e $d ] || echo "경고: $d 없음 (USB 확인 또는 udev 규칙 필요)"; done
echo "[OK] 설치 완료 (~/s1_final)"
[ -n "$S1_NORUN" ] && exit 0
exec bash ~/s1_final/all.sh < /dev/tty      # curl | bash 로 실행해도 키 입력(Enter)을 받도록 터미널을 다시 연결
