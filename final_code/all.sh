#!/bin/bash
# 한 번에 끝까지: 카메라 맞추기 -> 자동 튜닝(보정, 주행 시험, 녹화, 점수, 이 차용 설정 저장). 사람은 안내가 나올 때 Enter만 누름.
D=~/s1_final
echo "진행 순서: 0 코드 확인(자동) -> 1 카메라 맞추기(창을 보고 사람이) -> 2 자동 튜닝(조향 센서 보정 -> 기준값 보정 -> 시험 주행 6번).
각 단계가 끝나면 다음 단계로 자동으로 넘어갑니다. 안내가 '-> ' 로 시작하면 Enter를 누르세요. 중단은 Ctrl+C."
echo; echo "=== 0/2 차에 설치된 코드가 최종 코드와 같은지 확인 ==="
$D/check_code.sh && echo "[OK] 차의 코드가 최종 코드와 같음" || { echo "[알림] 다름 -> 최종 코드로 맞춥니다"; $D/sync_code.sh; $D/check_code.sh >/dev/null && echo "[OK] 코드 맞춤 완료" || echo "[주의] 일부는 못 맞춤(위 메시지 확인). 계속 진행"; }
~/s1_final/report.sh "1 코드 확인" "완료" >/dev/null 2>&1 &
echo; echo "=== 1/2 카메라 맞추기 ==="
if [ -z "$DISPLAY" ]; then
  echo "(화면 창을 못 띄우는 터미널이라 창 없이 확인만 합니다. 카메라는 차 노트북 화면에서 ~/s1_final/cam.sh 로 맞추세요)"
else
  if [ ! -f $D/scripts/lane_tuning/cam_ref_local.png ]; then
    echo "이 차의 기준 사진이 아직 없습니다. 차를 직선 2차선 가운데에 차선과 나란히 세우고,"
    echo "바닥 점선·오른쪽 실선이 하늘색 선에 겹치게 카메라를 돌린 뒤 창에서 s 키, 끝나면 q 키를 누르세요."
    $D/cam.sh --lane
    [ -f $D/scripts/lane_tuning/cam_ref_local.png ] && echo "[OK] 이 차의 기준 사진 저장됨" || echo "[주의] 기준 사진이 저장되지 않음(s 키를 안 눌렀음). 다음에 cam.sh --lane 으로 다시"
  fi
  echo "초록 MATCHED(±2 px)가 나오게 카메라를 맞추고 q 키로 닫으세요."
  ~/s1_final/report.sh "2 카메라" "맞추는 중" >/dev/null 2>&1 &
  $D/cam.sh
  echo "[OK] 카메라 단계 끝"; ~/s1_final/report.sh "2 카메라" "완료" >/dev/null 2>&1 &
fi
echo; echo "=== 2/2 자동 튜닝 ==="
$D/tools/auto_tune.sh 7 || { echo; ~/s1_final/report.sh "5 튜닝" "중간에 멈춤" >/dev/null 2>&1 &
  echo "튜닝이 중간에 멈췄습니다. 위 메시지를 확인한 뒤 같은 명령을 다시 실행하세요."; exit 1; }
~/s1_final/report.sh "7 전체" "완료" >/dev/null 2>&1 &
echo; echo "[OK] 전체 완료. 이제 평소 실행은: ~/s1_final/start_best.sh (튜닝 결과 자동 사용), 끄기: ~/stop_s1.sh"
