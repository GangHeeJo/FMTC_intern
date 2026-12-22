#!/bin/bash
# 차량 자동 튜닝 한 번에: 장치 점검 -> 조향 센서 보정 3회 -> 카메라 확인 -> 실제 주행 시험(자동 녹화, 자동 정지) -> 점수 비교 -> 이 차용 yaml 저장
# 사용: ~/s1_final/tools/auto_tune.sh [주행초=7]
# 차가 움직인다: 옆에 사람, 직선 차로 정면에 세우고 앞 3 m 비움. 주행 중 Ctrl+C = 즉시 정지. 배터리는 만충 가정.
# 3b: calib_guide.py 가 이 자리에서 조향이 0이 되도록 guide_x_v3/guide_vp_v3 를 맞춤.
# 1단계: min_bottom_v3 110/130/150 비교. 2단계: 1단계 최고값에서 조향 게인 x0.8/x1.0/x1.2 비교.
T=${1:-7}
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
[ -n "${ROS_DOMAIN_ID:-}" ] || { [ "$(hostname)" = fmtc01 ] && export ROS_DOMAIN_ID=62 || { echo "[중단] ROS_DOMAIN_ID 가 설정 안 됨. ~/.bashrc 에 자기 조 값을 넣고 새 터미널에서 다시 하세요 (다른 조 차와 섞임 방지)"; exit 1; }; }
D=~/s1_final; BASE=$D/front_final.yaml
OUT=~/tune_$(hostname)_$(date +%m%d_%H%M); mkdir -p $OUT ~/s1_logs
say(){ echo; echo "=== $* ==="; }
rep(){ ~/s1_final/report.sh "$1" "$2" >/dev/null 2>&1; }
stopall(){ ~/stop_s1.sh >/dev/null 2>&1; sleep 2; }
trap 'python3 $D/tools/tune_drive.py stop 2>/dev/null; stopall; exit 130' INT
startlaunch(){ ros2 launch s1_stack s1_stack.launch.py mode:=mission auto_params:=$D/front_final.yaml > ~/s1_logs/launch.log 2>&1 & sleep 16; }
getp(){ grep -E "^ *$1:" $BASE | head -1 | sed -E 's/^[^:]*: *([0-9.eE+-]+).*/\1/'; }
A0=$(getp a_rad_v3); B0=$(getp b_rad_v3)

say "1. 장치 확인"
for d in /dev/arduino_mega /dev/cam_lane; do [ -e $d ] || { echo "$d 없음: USB 확인 후 다시"; rep "3 장치 확인" "$d 없음"; exit 1; }; done

say "2. 조향 센서 보정 3회"; rep "3 센서 보정" "진행 중"
stopall; : > $OUT/calib.txt
for i in 1 2 3; do
  startlaunch
  if grep -q "CALIB:DONE" ~/s1_logs/launch.log; then
    L=$(grep "val_mid" ~/s1_logs/launch.log | tail -1); echo "$i회: $L"
    echo "$L" | grep -oE "val_mid=?[ :]*[0-9]+" | grep -oE "[0-9]+$" >> $OUT/calib.txt
  else echo "$i회: [실패] 조향 센서 보정 FAILED. 아두이노 USB 확인"; fi
  [ $i -lt 3 ] && stopall
done
n=$(wc -l < $OUT/calib.txt)
[ "$n" -lt 3 ] && { rep "3 센서 보정" "실패"; echo "보정 3회 성공 못함 -> 조향 센서/배선 점검 후 다시. 중단"; stopall; exit 2; }
spread=$(sort -n $OUT/calib.txt | awk 'NR==1{a=$1} {b=$1} END{print b-a}')
echo "val_mid 폭 $spread"; if [ "$spread" -gt 20 ]; then echo "[경고] 센서 값이 흔들림(20 초과). 이 차는 결과가 일정하지 않을 수 있음"; else echo "[OK] 조향 센서 보정 안정 (3회, 폭 20 이하)"; fi; rep "3 센서 보정" "완료"

say "3. 카메라 확인"
python3 $D/scripts/lane_tuning/cam_align.py --once $OUT/cam.png | tee $OUT/cam.txt
if grep -qE "^(OK|MATCHED)" $OUT/cam.txt; then echo "[OK] 카메라 위치 맞음"; else echo "카메라가 기준과 어긋나 보임. 사진: $OUT/cam.png"; read -r -p "  -> 카메라를 다시 맞췄거나 이대로 진행하려면 Enter: " _; fi

rep "4 기준값 보정" "진행 중"; say "3b. 기준값 보정 (카메라 위치가 달라도 조향이 한쪽으로 안 치우치게)"
echo "지금부터 차 위치가 기준이 됩니다. 직선 구간, 2차선 가운데, 차선과 나란히 정면으로 세우세요."; read -r -p "  -> 세웠으면 Enter (건너뛰기: s 입력 후 Enter): " a
if [ "$a" != s ]; then
  PYTHONPATH=$D/lane_trace:$PYTHONPATH python3 $D/tools/calib_guide.py $BASE $OUT/base_cal.yaml && { BASE=$OUT/base_cal.yaml; echo "[OK] 기준값 보정 저장: $BASE"; } || echo "[실패] 기준값 보정 못 함(차선이 안 보이거나 값이 흔들림). 원래 값으로 진행"
fi
echo "이후 시험에 쓰는 yaml: $BASE"; [ "$BASE" = "$D/front_final.yaml" ] && rep "4 기준값 보정" "건너뜀/실패" || rep "4 기준값 보정" "완료"

trial(){  # trial 이름 min_bottom a_rad b_rad
  local name=$1 mb=$2 ar=$3 br=$4
  TN=$((${TN:-0}+1)); rep "5 시험 주행 $TN/6" "진행 중"; echo; echo "--- 시험 $TN/6 ($name): 차가 ${T}초 달립니다. 앞 3 m 비우고 옆에서 지켜보세요. 정지는 Ctrl+C ---"
  read -r -p "  -> 차를 매번 같은 출발 위치에 놓고 Enter (건너뛰기: s 입력 후 Enter): " a; [ "$a" = s ] && return
  stopall; startlaunch
  PYTHONPATH=$D/lane_trace:$PYTHONPATH python3 -c "from lane_trace.lane_trace import main; main()" --ros-args --params-file $BASE -p min_bottom_v3:=$mb -p a_rad_v3:=$ar -p b_rad_v3:=$br > ~/s1_logs/lane_trace.log 2>&1 &
  PYTHONPATH=$D/obs_evade:$PYTHONPATH python3 -c "from obs_evade.obs_evade import main; main()" --ros-args --params-file $BASE > ~/s1_logs/obs_evade.log 2>&1 &
  sleep 4
  ros2 bag record -o $OUT/$name /cam_lane/image_raw /cmd_lane /cmd_out /drive_mode /lane_detected > $OUT/bag_$name.log 2>&1 &
  local BP=$!; sleep 3
  python3 $D/tools/tune_drive.py $T 2.5; local rc=$?
  sleep 1; kill -INT $BP; sleep 6; stopall
  local so=$(python3 $D/tools/tune_score.py $OUT/$name/${name}_0.db3); echo "$so"; local sc=$(echo "$so" | grep SCORE | awk '{print $2}')
  [ "$rc" = 3 ] && sc=$(awk "BEGIN{print $sc+50}")      # 차선을 놓쳐 중단된 시험은 감점
  case $rc in 0) st="[OK] 완주(시간 종료)";; 3) st="[실패] 차선을 놓쳐 중단(감점)";; *) st="[주의] 비정상 종료($rc)";; esac
  echo "$st  $name mb=$mb a=$ar b=$br -> 점수 $sc (낮을수록 좋음)" | tee -a $OUT/result.txt
  echo "$name $mb $ar $br $sc" >> $OUT/scores.txt
}
best(){ sort -k5 -g $OUT/scores.txt | grep "^$1" | head -1; }

say "4. 1단계 min_bottom 비교 (각 ${T}초)"
for mb in 110 130 150; do trial m$mb $mb $A0 $B0; done
B1=$(best m); [ -z "$B1" ] && { echo "시험 결과 없음"; exit 3; }
MB=$(echo $B1 | awk '{print $2}'); echo "1단계 최고: min_bottom $MB"

say "5. 2단계 조향 게인 비교"
for g in 0.8 1.0 1.2; do
  trial g$g $MB $(awk "BEGIN{printf \"%.5f\", $A0*$g}") $(awk "BEGIN{printf \"%.5f\", $B0*$g}")
done
B2=$(sort -k5 -g $OUT/scores.txt | head -1); echo "최종 최고: $B2"
read -r N MB2 AR2 BR2 SC <<< "$B2"
Y=$D/front_$(hostname)_tuned.yaml; cp $BASE $Y
sed -i -E "s/^( *min_bottom_v3: *)[0-9.]+/\1$MB2/; s/^( *a_rad_v3: *)[0-9.eE+-]+/\1$AR2/; s/^( *b_rad_v3: *)[0-9.eE+-]+/\1$BR2/" $Y
rep "6 설정 저장" "완료"; say "6. 결과"; cat $OUT/result.txt
echo "[OK] 이 차용 설정 저장됨: $Y  (min_bottom $MB2, a_rad $AR2, b_rad $BR2)"
echo "이제 ~/s1_final/start_best.sh 가 이 파일을 자동으로 씀"
echo "녹화·사진: $OUT   (점수 가중치는 임의 값이니 녹화를 눈으로도 확인)"
