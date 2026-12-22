#!/bin/bash
# 이 차의 ~/s1_ws/src/S1 코드가 최종 코드와 같은지 확인(다르면 어느 파일이 다른지 알려 줌). 바꾸지는 않음.
# 시작 스크립트는 lane_trace·obs_evade는 ~/s1_final 것을 직접 쓰지만, s1_stack(조향 전송·판단·mux)과 sign_detect(신호등)는 차에 설치된 것을 씀.
W=~/s1_ws/src/S1; [ -d $W ] || W=$(ls -d ~/s1_ws/src/* 2>/dev/null | head -1)
bad=0
for p in s1_stack sign_detect lane_trace obs_evade steer_net; do
  [ -d $W/$p ] || { echo "  $p: 차에 없음"; [ $p = s1_stack -o $p = sign_detect ] && bad=1; continue; }
  d=$(diff -rq --exclude=__pycache__ --exclude='*.pyc' --exclude=build --exclude=install --exclude='*.pt' --exclude=test ~/s1_final/$p $W/$p 2>/dev/null | grep -v "^Only in $W/$p")
  if [ -n "$d" ]; then echo "  $p: 최종 코드와 다름"; echo "$d" | sed 's/^/     /' | head -5; case $p in s1_stack|sign_detect) bad=1;; esac; else echo "  $p: 같음"; fi
done
[ $bad = 1 ] && echo "주의: s1_stack/sign_detect가 다르면 설정(yaml)이 일부 안 먹을 수 있습니다. 최종 코드로 맞추려면: cp -r ~/s1_final/s1_stack ~/s1_final/sign_detect/sign_detect \$W 후 cd ~/s1_ws && colcon build"
exit 0
