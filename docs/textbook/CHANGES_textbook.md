# 교재판 레퍼런스 코드 변경 요약 (2026-11-18)

기준: `S1_main_2026-10-20` 스냅샷 + 실무안내서 v2.1 배포 파일(`s1_stack.yaml`, `s1_stack.launch.py`).
교재 「S1 자율주행차 이론과 실습」의 시간 측정·미션(장애물·횡단보도 / 수직 주차) 경기를 한 프로그램으로 운영하기 위한 추가분이다.
기존 동작(차선 추종, 신호등·정지선, 장애물 회피, 조이스틱 운전)은 바꾸지 않았다.

## 1. 바뀐 파일

| 파일 | 내용 |
|---|---|
| `Arduino/S1/S1.ino` | 초음파 6개(HC-SR04, D22~D33) 측정 추가. `US:ON`/`US:OFF` 명령, 30 ms마다 1개씩(lf→rf→lm→rm→lr→rr) 재고 6개를 `US:lf,lm,lr,rf,rm,rr`(cm, -1 = 반사파 없음)로 한 줄 전송. 대기 최대 10 ms(약 160 cm). 켜지 않으면 기존과 똑같이 동작 |
| `s1_stack/serial_sender.py` | 아두이노가 보내는 줄을 100 Hz로 읽음. `US:` → `/us/lf`…`/us/rr`(`sensor_msgs/Range`), `CALIB:DONE/FAILED` → `/arduino/calib_ok`, 나머지는 로그. `/parking_enable`이 True면 `US:ON`(1초마다 다시), False가 되면 `US:OFF` |
| `s1_stack/decision_auto.py` | `/cmd_park`가 0.2초 안에 들어오면 최우선(차선 입력 확인보다 먼저). 주차 경기가 아닐 때는 `/cmd_park`가 없으므로 기존 순서 그대로 |
| `s1_stack/launch/s1_stack.launch.py` | `mode:=time_trial｜mission` 인자. `config/mode_<mode>.yaml`을 serial_sender·decision_auto·mission_manager·park_mission에 마지막으로 줌. mission_manager, park_mission을 함께 켬 |
| `s1_stack/setup.py` | 실행 파일 3개 등록(park_mission, mission_manager, key_control) |
| `s1_stack/config/s1_stack.yaml` | v2.1과 같음(조이스틱 축 3/1, th_scale 450) |

## 2. 새 파일

| 파일 | 내용 |
|---|---|
| `s1_stack/park_logic.py` | 후진 수직 주차 상태 기계(ROS와 무관한 순수 파이썬). 빈 칸 찾기 → 회전 위치 맞춤 → 오른쪽 끝 조향 후진 90° → 양옆 거리로 가운데 맞추며 후진 → 3초 정차 → 출차 → OUT 통과 |
| `s1_stack/park_mission.py` | 위 상태 기계를 ROS에 연결하는 노드. `/us/*`, `/parking_enable`, `/drive_mode` → `/cmd_park`, `/park_state` |
| `s1_stack/mission_manager.py` | 경기 종류(mode)와 고른 미션을 관리. `/mission_select` → `/parking_enable`(2 Hz), `/mission_status` |
| `s1_stack/key_control.py` | 노트북 키 조작(규정: 노트북 키로 출발·종료). Space/Enter 출발, 달리는 중 아무 키 정지, o/p 미션 선택, q 끝. `/joy` 버튼 메시지를 보내므로 cmd_mux는 그대로 |
| `s1_stack/serial_protocol.py` | 아두이노 줄 만들기·읽기 함수(시험 가능하게 따로 둠) |
| `s1_stack/config/mode_time_trial.yaml` | 시간 측정: `require_signals: false`, `stop_line_mode: false`, 주차 꺼짐 |
| `s1_stack/config/mode_mission.yaml` | 미션: 주차 파라미터(차량 치수, 실측값, 경기장 수치) |
| `s1_stack/test/test_*.py` | pytest 19개(프로토콜, 키·미션 규칙, 주차 논리, 시뮬레이터 대표 4조합). 실행: `python3 -m pytest test/ -k "park or serial or mission"` |
| `scripts/park_sim/park_sim.py` | 주차 시뮬레이터(자전거 모형, 펌웨어 조향 데드밴드, 초음파 원뿔·측정 순서, 규정집 경기장) |
| `scripts/park_sim/fake_arduino.py`, `ros_integration_test.sh` | 가상 시리얼 포트의 가짜 아두이노 + 실제 ROS 노드로 주차 전체를 실시간 시험 |
| `scripts/fwsim/` | simavr로 S1.ino 초음파 확장 시험(`run_fwsim.sh`) |
| `docs/textbook/parking_design.md` | 주차 설계·실측 절차·시험 결과 |

## 3. 토픽 추가

| 토픽 | 형식 | 보내는 노드 → 받는 노드 |
|---|---|---|
| `/us/lf` … `/us/rr` | `sensor_msgs/Range` | serial_sender → park_mission |
| `/arduino/calib_ok` | `std_msgs/Bool` | serial_sender → (확인용) |
| `/parking_enable` | `std_msgs/Bool` | mission_manager → serial_sender, park_mission |
| `/mission_select` | `std_msgs/String` | key_control → mission_manager |
| `/mission_status` | `std_msgs/String` | mission_manager → key_control(표시) |
| `/cmd_park` | `geometry_msgs/Twist` | park_mission → decision_auto (`linear.x` 0~1·음수 후진, `angular.z` STN·+왼쪽) |
| `/park_state` | `std_msgs/String` | park_mission → key_control(표시) |

## 4. 실행

```
# 시간 측정
ros2 launch s1_stack s1_stack.launch.py mode:=time_trial
ros2 run lane_trace lane_trace --ros-args --params-file $S1_CFG
ros2 run s1_stack key_control
# 미션(장애물·횡단보도 o / 주차 p)
ros2 launch s1_stack s1_stack.launch.py mode:=mission
ros2 run sign_detect sign_detect --ros-args --params-file $S1_CFG     # 장애물·횡단보도 미션
ros2 run lane_trace lane_trace --ros-args --params-file $S1_CFG
ros2 run obs_evade obs_evade --ros-args --params-file $S1_CFG          # 장애물·횡단보도 미션
ros2 run s1_stack key_control
```

## 5. 확인한 것 / 확인하지 못한 것

확인(오프라인):
- 펌웨어: avr-gcc로 빌드(10,818 B), simavr에서 측정 순서·180 ms 주기·값·US:OFF·중복 US:ON·측정 중 조향 추종·반사파 없음 11항목 통과.
- pytest 19개 통과. colcon 빌드 통과(RoboStack Humble, `--symlink-install` 없이).
- 시뮬레이터 조합 시험 2,016번: 칸 안 주차 2,016/2,016, 충돌 0, 주차+OUT 통과 1,958(97.1 %, 실패는 모두 OUT 바로 앞 정지).
- 무작위 방해 요소 시험 300번: 300/300. 실제 ROS 노드 + 가짜 아두이노 실시간 시험 3조합: 모두 성공(자세한 값은 `parking_design.md` 6장).
- 시간 측정 모드: `require_signals=false`, `stop_line_mode=false` 적용, 차선 명령만으로 `/cmd_auto` 출력, 주차 선택 무시.

확인하지 못함(실차 필요):
- 실제 HC-SR04가 주차된 차 앞면(높이 19 cm)을 1.4 m까지 안정적으로 재는지, 반각 15° 가정.
- 실제 회전 반경·90° 시간·주차 속도(`mode_mission.yaml`의 실측값 칸), 조향 데드밴드 보정(`center_comp`).
- 측정 중(최대 10 ms) 조향 제어 지연의 실차 영향.
- 런치 파일 전체 실행(joy, usb_cam, sllidar 패키지가 시험 환경에 없어 `ros2 run`으로 같은 파라미터 파일을 줘서 시험).
