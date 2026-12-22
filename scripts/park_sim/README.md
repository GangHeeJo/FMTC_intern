# 주차 미션 오프라인 시험 도구

| 파일 | 하는 일 |
|---|---|
| `park_sim.py` | 차 없이 `park_logic.ParkFSM`을 그대로 돌리는 시뮬레이터. 규정집 주차장, 자전거 모형, 펌웨어 조향 데드밴드, 초음파 원뿔·측정 순서·잡음 |
| `fake_arduino.py` | 가상 시리얼 포트(pty)에서 S1.ino처럼 응답하는 가짜 아두이노 + 위 시뮬레이터 |
| `ros_integration_test.sh` | 실제 ROS 노드(serial_sender, cmd_mux, decision_auto, mission_manager, park_mission)를 가짜 아두이노에 붙여 실시간 시험 |

```
# 한 번 돌리고 그림(matplotlib 필요)
python3 park_sim.py one --slot 3 --start 1 --dmax 25 --png park.png   # 칸 1~4, 출발 1~4
# 조합 시험: 최대 조향각 20/25/30° × 칸 2·3 × 출발 4곳 × 조향 치우침 ±0.5° × 실측 오차 7가지 × 주차 차량 앞면 0/0.1 m × 2
python3 park_sim.py sweep --json sweep.json
# 무작위 방해 요소 300번(주차 차량 크기, 초음파 퍼짐 10~20°, 후진 속도 차, 구동 지연, 누락 5%)
python3 park_sim.py random --json random.json
# ROS 통합 시험(빌드한 작업 공간 필요): 칸 3, 출발 1, 최대 조향각 25°
S1_WS_SETUP=~/s1_ws/install/setup.bash ./ros_integration_test.sh 3 1 25 /tmp/s1_it
```

좌표: IN 선 x = 0(OUT 쪽 +), 칸 입구선 y = 0(칸은 y < 0). 출발 번호 1~4(`one`; 내부 SimCfg는 0~3) = (IN 뒤 0.215, 입구선에서 0.756), (0.545, 0.756),
(0.215, 1.086), (0.545, 1.086) m — 오른쪽 앞바퀴 가운데.
