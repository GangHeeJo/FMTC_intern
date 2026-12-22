# 최종 코드 (S1)
`lane_trace`, `obs_evade`, `steer_net`, `s1_stack`, `front_final.yaml`은 수정 없이 그대로입니다.
추가한 것은 `light.sh`·`tools/light_check.py`(신호등 확인), `register.sh`(ssh 등록), `check_code.sh`(차의 코드가 같은지 확인), `tools/`, `scripts/lane_tuning/`(cam_align), `install.sh`, `all.sh`, `cam.sh`, `start_best.sh`, `stop_s1.sh`뿐입니다.

**차 노트북 터미널에 이 한 줄이면 설치부터 카메라 확인, 자동 튜닝까지 끝까지 합니다(안내가 나올 때 Enter만 누름).**
```
curl -sL https://raw.githubusercontent.com/GangHeeJo/FMTC_intern/1221/final_code/install.sh | bash
```
- ssh 등록(처음 한 번, 조 번호와 팀 키 필요): `curl -sL https://raw.githubusercontent.com/GangHeeJo/FMTC_intern/1221/final_code/register.sh | bash`
- 나중에 평소 실행: `~/s1_final/start_best.sh` (튜닝 결과를 자동으로 씀), 끄기: `~/stop_s1.sh`
- 카메라만 다시: `~/s1_final/cam.sh`, 튜닝만 다시: `~/s1_final/tools/auto_tune.sh 7`

`fmtc01_참고/front_1222_fmtc01_best.yaml`은 우리 차(fmtc01)를 로스백으로 맞춘 값입니다(참고용, 실차 미검증).
