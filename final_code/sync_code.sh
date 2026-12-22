#!/bin/bash
# 차에 설치된 s1_stack, sign_detect를 최종 코드로 맞추고 다시 빌드(원래 것은 ~/s1_ws_백업_시각 에 보관). 학습 모델(.pt)은 차의 것을 그대로 둠.
source /opt/ros/humble/setup.bash
W=~/s1_ws/src/S1; [ -d $W ] || { echo "작업공간 $W 없음: 이 차에는 s1_ws가 없어 건너뜀"; exit 1; }
B=~/s1_ws_백업_$(date +%m%d_%H%M); mkdir -p $B
for p in s1_stack sign_detect; do
  [ -d $W/$p ] && cp -r $W/$p $B/ 
  mkdir -p $W/$p
  (cd ~/s1_final/$p && find . -type f ! -name '*.pyc' ! -path '*/__pycache__/*' ! -name '*.pt' -print0 | while IFS= read -r -d '' f; do mkdir -p "$W/$p/$(dirname "$f")"; cp "$f" "$W/$p/$f"; done)
done
cd ~/s1_ws
for p in s1_stack sign_detect; do
  if [ $p = sign_detect ] && [ ! -f $W/sign_detect/best_0808.pt ]; then echo "경고: sign_detect 학습 모델(best_0808.pt)이 이 차에 없어 sign_detect 빌드를 건너뜀(신호등 인식 불가). 다른 차에서 이 파일을 복사해 넣으세요."; continue; fi
  echo "[$p 빌드]"; colcon build --packages-select $p 2>&1 | grep -E "Finished|Failed|error" | head -3 | sed "s/^Finished/[OK] 빌드 성공:/; s/^Failed/[실패] 빌드 실패:/"
done
echo "[OK] 코드 맞춤 끝 (원본 백업: $B)"
