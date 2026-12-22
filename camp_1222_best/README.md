# S1 1222 패키지 (3조 코드 원본 그대로 + 자동 튜닝 도구)
`lane_trace`, `obs_evade`, `steer_net`, `s1_stack`, `front_1222_team3.yaml`은 **3조 원본과 완전히 같습니다(수정 없음).**
우리가 추가한 것은 `tools/`(auto_tune.sh, calib_guide.py, tune_drive.py, tune_score.py, tune_offline.py), `scripts/lane_tuning/`(cam_align), 시작·종료 스크립트뿐입니다.
차마다 달라지는 값(`min_bottom_v3`, 조향 게인, 카메라 기준값)은 `tools/auto_tune.sh`가 그 차에서 재서 `front_(호스트)_tuned.yaml`로 따로 저장합니다.

`fmtc01_참고/front_1222_fmtc01_best.yaml`은 우리 차(fmtc01)를 로스백으로 맞춘 값입니다(참고용, 실차 미검증).

| 값 | 3조 원본 | 우리 차 참고값 | 이유 |
|---|---|---|---|
| min_bottom_v3 | 150 | 130 | 우리 카메라에서 150은 차선 놓침이 더 많았음(로스백) |
| a_rad_v3 / b_rad_v3 | 0.002 / 0.004 | 0.0013 / 0.0026 | 우리 차에서 조향이 흔들려 낮춤 |
| steer_max_v3 | 0.3 | 0.4 | 오른쪽 커브에서 모자랐음(실차 효과 미검증) |
