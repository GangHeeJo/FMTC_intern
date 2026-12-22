# 최종 코드 (S1)
`lane_trace`, `obs_evade`, `steer_net`, `s1_stack`, `front_final.yaml`은 수정 없이 그대로입니다.
추가한 것은 `tools/`(auto_tune.sh, calib_guide.py, tune_drive.py, tune_score.py, tune_offline.py), `scripts/lane_tuning/`(cam_align), `install.sh`, `cam.sh`, `start_best.sh`, `stop_s1.sh`뿐입니다.

설치와 사용(순서대로):
```
curl -sL https://raw.githubusercontent.com/GangHeeJo/FMTC_intern/1221/final_code/install.sh | bash
~/s1_final/cam.sh                 # 카메라 맞추기 (다른 차는 처음 한 번 --lane)
~/s1_final/tools/auto_tune.sh 20  # 자동 튜닝(보정, 주행 시험, 녹화, 점수, 이 차용 yaml 저장)
~/s1_final/start_best.sh          # 평소 실행(튜닝 결과를 자동으로 사용)
```
`fmtc01_참고/front_1222_fmtc01_best.yaml`은 우리 차(fmtc01)를 로스백으로 맞춘 값입니다(참고용, 실차 미검증).
