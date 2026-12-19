#!/usr/bin/env bash
# S1 캠프 코드 설치 + 점검 (Ubuntu 22.04에서: bash ubuntu_setup.sh)
# 이 파일이 있는 FMTC_intern 폴더의 zip 두 개를 ~/s1_ws에 설치한다. 기존 ~/s1_ws/src/S1은 지우지 않고 옮긴다.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble이 없습니다. 먼저 설치해야 합니다."; exit 1; }

sudo apt update
sudo apt install -y ros-humble-usb-cam ros-humble-cv-bridge ros-humble-joy python3-colcon-common-extensions python3-pip v4l-utils unzip
pip install ultralytics torch torchvision pyserial "onnxruntime==1.23.2" "numpy<2.0" "setuptools==58.2.0"
pip uninstall -y opencv-python opencv-python-headless || true
sudo usermod -aG dialout,video "$USER"

T="$(mktemp -d)"
unzip -q "$HERE/코드/S1_실차용_수정판_r32_전체.zip" -d "$T/r32"
unzip -q "$HERE/대회1228/S1_steer_net_추가분_n1.zip" -d "$T/n1"
mkdir -p ~/s1_ws/src
[ -e ~/s1_ws/src/S1 ] && mv ~/s1_ws/src/S1 ~/S1_backup_"$(date +%m%d_%H%M%S)"
cp -a "$T"/r32/*/S1 ~/s1_ws/src/S1
cp -a "$T"/n1/*/S1/. ~/s1_ws/src/S1/

source /opt/ros/humble/setup.bash
cd ~/s1_ws && colcon build --symlink-install
source install/setup.bash

grep -q 's1_ws/install/setup.bash' ~/.bashrc || cat >> ~/.bashrc <<'EOF'
source /opt/ros/humble/setup.bash
source ~/s1_ws/install/setup.bash
export CFG=~/s1_ws/src/S1/s1_stack/config/front_1019.yaml
export NET=~/s1_ws/src/S1/steer_net/config/steer_net.yaml
EOF

echo "===== 점검"
cd ~/s1_ws/src/S1/steer_net && python3 -m pytest -q test || echo "!! steer_net 시험 실패"
bash ~/s1_ws/src/S1/scripts/textbook_tools/s1_env_check.sh || true
echo "설치 끝. 로그아웃 후 다시 로그인하고, 새 터미널에서 실행 가이드 6번을 따라 하세요."
