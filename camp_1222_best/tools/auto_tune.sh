#!/bin/bash
# 한 번에 하는 차량 자동 튜닝: 장치 점검 -> 조향 센서 보정 3회 -> 카메라 확인 -> 후보 값으로 실제 주행(자동 녹화) -> 점수 비교 -> 이 차용 yaml 저장
# 사용: ~/s1_t3/tools/auto_tune.sh [주행초=20]
# 전제: ~/s1_t3 에 camp_1222_best 폴더, ~/s1_ws 빌드됨. 차 옆에 사람이 있어야 한다(주행 중 아무 키/Ctrl+C로 정지, 정지는 자동으로도 보냄).
# 차를 움직인다: 직선 차로 정면에 세우고, 앞 3 m 이상 비워 둔다. 속도는 th_scale 450(낮은 속도).
# ponytail: 후보는 min_bottom_v3 3개만 비교한다(조향 게인 자동 탐색은 주행 한 번이 비싸 뺌). 더 하려면 CANDS에 추가.
T=${1:-20}
source /opt/ros/humble/setup.bash; source ~/s1_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-62}
D=~/s1_t3; BASE=$D/front_1222_fmtc01_best.yaml
OUT=~/tune_$(hostname)_$(date +%m%d_%H%M); mkdir -p $OUT ~/bags ~/s1_logs
say(){ echo; echo "=== $* ==="; }
stopall(){ ~/stop_s1.sh >/dev/null 2>&1; sleep 2; }
startlaunch(){ ros2 launch s1_stack s1_stack.launch.py mode:=mission > ~/s1_logs/launch.log 2>&1 & sleep 14; }

say "1. 장치 확인"
ls /dev/arduino_mega /dev/cam_lane /dev/cam_front || { echo "장치가 안 보임: USB 확인 후 다시"; exit 1; }

say "2. 조향 센서 보정 3회 (켤 때마다 값이 다르다)"
stopall; : > $OUT/calib.txt
for i in 1 2 3; do
  startlaunch
  if grep -q "CALIB:DONE" ~/s1_logs/launch.log; then
    m=$(grep -oE "val_mid=[0-9]+" ~/s1_logs/launch.log | tail -1 | cut -d= -f2)
    mn=$(grep -oE "val_min=[0-9]+" ~/s1_logs/launch.log | tail -1 | cut -d= -f2)
    mx=$(grep -oE "val_max=[0-9]+" ~/s1_logs/launch.log | tail -1 | cut -d= -f2)
    echo "$i회: min $mn max $mx mid $m"; echo $m >> $OUT/calib.txt
  else echo "$i회: 보정 실패(FAILED). 아두이노 USB 확인"; fi
  [ $i -lt 3 ] && stopall
done
n=$(wc -l < $OUT/calib.txt)
if [ "$n" -lt 3 ]; then echo "보정이 3번 모두 성공하지 못함. 조향 센서·배선을 먼저 확인하세요. 중단."; stopall; exit 2; fi
spread=$(sort -n $OUT/calib.txt | awk 'NR==1{a=$1} {b=$1} END{print b-a}')
echo "val_mid 범위 폭 $spread (20 이하면 안정)"
[ "$spread" -gt 20 ] && echo "경고: 센서 값이 흔들림. 이 차는 주행 결과가 일정하지 않을 수 있음(센서·배선 점검)"

say "3. 카메라 확인(cam_align)"
python3 $D/scripts/lane_tuning/cam_align.py --once $OUT/cam.png | tee $OUT/cam.txt
grep -q "^OK" $OUT/cam.txt || echo "경고: 카메라가 기준과 어긋남. 거치대를 맞춘 뒤 다시 하는 것을 권장(계속하려면 Enter)" && read -r

say "4. 후보 값으로 실제 주행 (각 ${T}초, 차선을 오래 놓치면 자동 중단)"
CANDS="110 130 150"; BEST=""; BESTS=999999
stopall
for mb in $CANDS; do
  read -r -p "차를 직선 차로 정면 출발 위치에 놓고 Enter (건너뛰기: s) : " a; [ "$a" = s ] && continue
  stopall; startlaunch
  PYTHONPATH=$D/lane_trace:$PYTHONPATH python3 -c "from lane_trace.lane_trace import main; main()" --ros-args --params-file $BASE -p min_bottom_v3:=$mb > ~/s1_logs/lane_trace.log 2>&1 &
  sleep 4
  B=$OUT/t_$mb
  ros2 bag record -o $B /cam_lane/image_raw /cmd_lane /cmd_out /drive_mode /lane_detected > $OUT/bag_$mb.log 2>&1 &
  BP=$!; sleep 3
  python3 $D/tools/tune_drive.py $T 2.5; rc=$?
  sleep 1; kill -INT $BP; sleep 6; stopall
  r=$(python3 $D/tools/tune_score.py $B/t_${mb}_0.db3 | tee /dev/stderr | grep SCORE | awk '{print $2}')
  echo "min_bottom $mb -> 점수 $r (종료코드 $rc)" | tee -a $OUT/result.txt
  if awk "BEGIN{exit !($r < $BESTS)}"; then BESTS=$r; BEST=$mb; fi
done

say "5. 결과"
cat $OUT/result.txt 2>/dev/null
if [ -n "$BEST" ]; then
  Y=$D/front_$(hostname)_tuned.yaml; cp $BASE $Y
  sed -i "s/^\( *min_bottom_v3: *\)[0-9]*/\1$BEST/" $Y
  echo "추천: min_bottom_v3 = $BEST  (점수 $BESTS)"; echo "저장: $Y"
  echo "이 yaml로 쓰려면 start_best.sh 의 CFG를 위 파일로 바꾼다. 로스백과 사진: $OUT"
else echo "비교한 후보 없음"; fi
