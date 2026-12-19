# S1 학습 조향 추가분 n1 (실차용 수정판 r32 위에 적용)

2024년 ROS1 `race` 패키지(학습된 조향 모델 `best_ss.h5`와 그 실행 코드)를 ROS 2 Humble로 옮긴 것이다. 시간 측정 경기(트랙 두 바퀴)에서 `lane_trace` 대신 새 노드 `steer_net`을 켜면, 학습된 모델이 차선 카메라 영상을 보고 `/cmd_lane`을 낸다. 출발·정지·모드 전환과 r32의 안전 동작은 기존 노드가 그대로 맡는다.

**전제: 차선 카메라를 2024년에 모델을 학습할 때와 같은 위치·각도로 단다.** 이 전제가 맞는지, 그리고 이 차로 트랙을 도는지는 실차에서만 확인할 수 있다. 아래 「확인한 것」은 모두 오프라인(실차 아님)이다. 실차에 쓰기 전에 「실차에서 할 것」을 한다.

## 들어 있는 것

| 경로 | 내용 |
|---|---|
| `S1/steer_net/` | 새 패키지. 노드 `steer_net`, 모델 `model/best_ss.onnx`, 설정 `config/steer_net.yaml`, 시험 27개, 변환 도구 `tools/h5_to_onnx.py` |
| `S1/scripts/net_tools/net_watch.py` | 켜져 있는 steer_net의 출력을 0.5초마다 한 줄로 보여 줌(분류 확률, 조향, 차선의 위치·각, 계산 시간) |
| `S1/scripts/net_tools/net_replay.py` | 녹화한 영상(bag이나 영상 파일 폴더)에 같은 계산을 돌려 분류 비율·조향 분포를 냄 |
| `S1/scripts/match_tools/match_check.py` | 옵션 `--driver net` 추가(기본값 `lane`은 r32와 같은 동작). r32에서 바뀐 파일은 이것 하나다 |
| `patches/n1_match_check_driver.patch` | 위 변경의 패치(r32에 `git apply`한 결과가 위 파일과 바이트까지 같음) |
| `tools/port_check/` | 원 ROS1 코드와 옮긴 코드의 출력을 비교하는 도구 |
| `tools/fault_net/` | steer_net을 r32의 실제 노드와 함께 돌리는 통합·고장 넣기 시험(가상 rclpy), 시험 영상 40장 |
| `tools/model_check/` | 모델 변환 확인 도구(원본 환경 기준 출력, 계산 엔진 비교, 해상도 영향) |
| `results/` | 위 시험들의 출력 |

r32의 주행 노드(decision_auto, cmd_mux, serial_sender, joy_to_twist, mission_manager, park_mission), 펌웨어, launch, 설정 파일은 바꾸지 않았다.

## 옮긴 것과 달라진 점

원 코드는 노드 셋이었다. 하나로 합쳤다.

| 원 ROS1 파일 | 하는 일 | 옮긴 곳 |
|---|---|---|
| `DecisionMaker_for_race.py` | 영상 → 모델(왼쪽·가운데·오른쪽) → 최근 4장 가중 평균 → 조향 −16…+16(+ = 왼쪽) | `model_runner.py`, `steer_logic.py`의 `SteerFilter` |
| `jungho_lane_masking_for_race.py` | 오른쪽 차선 하나로 작은 보정 −5…+5 | `lane_assist.py` |
| `final_node.py` | 모델이 직진(0)일 때만 보정을 더해 아두이노로 보냄. 키 a/s로 출발·정지 | `steer_logic.py`의 `LaneAverage`, `fuse` |

`DecisionandlaneMaker_for_race.py`(2024-08-07)는 옮기지 않았다. 위 세 파일(2024-08-15)보다 앞선 통합판이고, 조건식 `a > 12 & b > 3`이 연산 순서 때문에 적힌 뜻대로 계산되지 않는다.

일부러 다르게 한 것:

- 출력이 아두이노 직접 명령이 아니라 `/cmd_lane`(Twist)이다. 원 코드의 키 a/s 출발·정지는 없고, 조이스틱·`key_control`과 `cmd_mux`를 쓴다.
- 속도는 `linear_speed × th_scale`로 정한다. 원 코드에는 속도 명령이 없었다(펌웨어가 정한 것으로 보이나 그 펌웨어가 없다).
- 영상이 0.3초 넘게 안 오면 속도 0을 낸다. 원 코드는 마지막 영상으로 계속 조향했다.
- 분류가 4개 모이기 전에는 속도 0을 낸다. 원 코드는 이때 분류 번호(1~3)를 조향값으로 냈다.
- 새 영상이 왔을 때만 모델을 돌린다. 원 코드는 32 Hz로 같은 영상을 다시 넣기도 했다.
- 직선이 하나도 검출되지 않은 영상에서 차선 보정을 0으로 한다. 원 코드는 그 영상에서 예외로 멈췄다.
- 모델을 TensorFlow가 아니라 ONNX 파일로 돌린다. `best_ss.h5`는 Keras 3(TensorFlow 2.16 이후의 기본)에서 열리지 않았다. TensorFlow 2.12는 열지만 numpy를 자기에 맞는 판으로 바꿔 설치한다(시험 환경에서는 1.23.5).

## 적용

r32 전체판을 `~/s1_ws/src/S1`에 설치한 상태에서:

```bash
unzip S1_steer_net_추가분_n1.zip -d ~/tmp_n1
cp -a ~/tmp_n1/S1_steer_net_추가분_n1/S1/. ~/s1_ws/src/S1/        # steer_net, net_tools가 더해지고 match_check.py가 바뀜
pip install onnxruntime "numpy<2.0"
cd ~/s1_ws && colcon build --symlink-install && source install/setup.bash
cd ~/s1_ws/src/S1/steer_net && python3 -m pytest -q test            # 27개 통과해야 한다
```

`onnxruntime`을 설치할 수 없으면 OpenCV(`cv2.dnn`)로 돌아가지만 느리다(아래 표). 시험 가운데 `test_model_runner.py`는 이 노트북의 계산 엔진이 원본(Keras 2.12)과 같은 확률을 내는지 본다.

## 실행(시간 측정 경기)

```bash
ros2 launch s1_stack s1_stack.launch.py mode:=time_trial
ros2 run steer_net steer_net --ros-args --params-file ~/s1_ws/src/S1/steer_net/config/steer_net.yaml
ros2 run s1_stack key_control
python3 ~/s1_ws/src/S1/scripts/match_tools/match_check.py --mode time_trial --driver net
python3 ~/s1_ws/src/S1/scripts/net_tools/net_watch.py                # 확인용
```

`lane_trace`, `sign_detect`, `obs_evade`는 켜지 않는다. 속도는 22장처럼 `ros2 param set /serial_sender th_scale <값>`으로 올린다. 조향 배율은 `ros2 param set /steer_net stn_per_unit <값>`으로 노드를 끄지 않고 바꾼다.

## 카메라 장착의 기준

2024년 코드는 640×480 화면에서 오른쪽 차선이 **y = 300에서 x 550, 화면 가로줄과 이루는 각 1.11 rad**일 때를 기준으로 삼았다(`jungho_lane_masking_for_race.py`의 `guide_x`, `guide_slope`). `net_watch.py`가 보여 주는 「차선 x·각」이 이 값이다. 직선 구간 2차로 가운데에 차를 세우고 이 값이 기준 근처가 되게 카메라를 맞춘다.

교재 그림 11-4 (가)의 카메라 화면에서 같은 계산을 하면 x 548, 각 1.17 rad로 기준에 가깝고, 모델은 이 화면을 가운데(확률 0.999)로 읽었다. 다만 그림에서 잘라 키운 영상 한 장이고, 이 화면이 2024년 장착과 같은지는 그림만으로 확정할 수 없다.

## 확인한 것(오프라인, 실차 아님)

대상 노트북과 같은 판으로 맞춘 환경(Python 3.10.20, numpy 1.26.4, OpenCV 4.5.4, onnxruntime 1.23.2)에서 했다. ROS 2는 시험 환경에 없어 r32와 같은 가상 rclpy를 썼다.

**1. 모델 변환** (`results/model_equivalence.txt`)

- 기준: 모델을 저장한 것과 같은 TensorFlow 2.12.0 / Keras 2.12.0에서 원 코드와 같은 호출로 시험 영상 40장의 확률을 얻었다.
- onnxruntime: 확률 최대 차 2.5×10⁻⁶, 분류 40/40 일치. OpenCV 4.5.4: 최대 차 4.2×10⁻⁶, 분류 40/40 일치.
- 모델 파일: 가중치 9,742,627개, 39 MB. SHA-256은 `SHA256SUMS.txt`와 `results/h5_to_onnx.txt`.

| 계산 엔진(시험 환경: 2.1 GHz CPU 2개) | 한 장 |
|---|---|
| onnxruntime, 스레드 1개 / 2개 | 약 35 ms / 약 19 ms |
| OpenCV 4.5.4, 스레드 1개 / 2개 | 약 110 ms / 약 54 ms |
| 원본(Keras 2.12) | 약 53 ms |

카메라 간격은 33 ms다. 계산이 이보다 길면 steer_net은 가장 새 영상만 쓰고 나머지는 건너뛴다.

**2. 원 코드와 같은 계산인지** (`results/port_check.txt`) — 원 ROS1 파일을 고치지 않고 불러와 같은 입력을 넣었다. 8/8 항목 일치.

- 가중 평균: 분류 4개 조합 81가지 전부, 무작위 분류 100,000장 — 다른 값 0.
- 차선 보정 평균 + 최종 조향: 무작위 600,000번(원 코드의 ±17 가지 포함) — 다른 값 0.
- 차선 보정: 영상 3,240장(시험 영상 40장 + 합성 도로 3,200장) 중 원 코드가 값을 낸 3,209장에서 모두 같은 값(0이 아닌 보정 1,307장). 나머지 31장은 원 코드가 예외로 멈춘 영상이고 옮긴 코드는 0을 냈다.

**3. 단위 시험** 27개 통과(`results/pytest_steer_net.txt`).

**4. r32 노드와의 통합·고장 넣기** (`results/fault_net.txt`) — steer_net, decision_auto, cmd_mux, serial_sender, mission_manager의 실제 파일을 실제 설정 파일 값으로 함께 돌렸다. 24/24 통과.

| 경우 | 결과 |
|---|---|
| 가운데·왼쪽·오른쪽으로 읽는 화면(실제 모델) | 시리얼 `TH:450 STN:0` / `STN:698` / `STN:-698` |
| 차선이 기준보다 30픽셀 왼쪽(모델 직진) | 보정 +3 → `STN:131`. `lane_assist: false`면 `STN:0` |
| 320×240 rgb8 영상(launch의 cam_lane 형식) | 받아서 같은 결과 |
| 주행 중 카메라 영상이 끊김 | 0.35초 뒤 시리얼 TH 0 |
| 주행 중 steer_net이 죽음 | 0.45초 뒤 TH 0(decision_auto의 차선 입력 끊김 정지) |
| steer_net을 끄고 다시 켬 | 처음 명령은 속도 0, 분류 4개를 모은 뒤 주행 |
| 영상이 3장만 옴 / 2 Hz로만 옴 / 형식이 다름 / 모델 출력이 NaN | 주행 명령 없음. 노드는 죽지 않음 |
| mission_manager 없음·죽음, decision_auto 죽음·재시작 | r32의 정지 동작이 그대로 걸림(재시작 뒤 정지 → 자동을 거쳐야 출발) |

**5. r32가 그대로인지** — 이 추가분을 넣은 소스 트리에서 r32의 고장 넣기 시험 27/27, 기능 시험 25개 통과(`results/fault_tests_r32_on_net_tree.txt`, `results/pytest_r32_on_net_tree.txt`).

## 확인하지 못한 것

- **실제 ROS 2 Humble에서의 실행.** `colcon build`, `ros2 run`, 설정 파일 읽기, `ros2 param set`, cv_bridge 변환, QoS·DDS, `count_publishers`의 실제 동작, `match_check.py --driver net`의 실제 실행. 가상 rclpy는 이것들을 흉내 내지 않는다.
  작업 중에 가상 rclpy가 놓친 rclpy 규칙 위반 한 건(같은 줄에서 로그 심각도를 바꿔 부르면 실제 rclpy는 예외를 냄)을 코드 검토로 찾아 고치고, 가상 rclpy가 그 규칙을 따르게 했다. 같은 종류가 더 없다고는 보장하지 못하므로 실차 시험 1에서 노드를 켜고 카메라를 가렸다 떼며 로그를 본다.
- **실제 트랙 영상에서 모델이 맞게 읽는지.** 실제 카메라 화면은 교재 그림에서 얻은 한 장뿐이다.
- **이 차가 이 모델로 트랙을 도는지**, 조향 배율(`stn_per_unit`)과 속도.
- 대상 노트북의 계산 시간. `net_replay.py`의 bag 읽기(rclpy가 있어야 해서 영상 폴더로만 시험했다).

## 알려진 한계와 조심할 점

- **조향 배율은 가정값이다.** 모델의 조향 −16…+16이 바퀴 각으로 얼마였는지는 2024년 펌웨어가 정했는데 그 펌웨어가 없다. `stn_per_unit: 43.6`은 「1단위 = 1°」로 보고 lane_trace와 같은 환산을 쓴 값이다. 실차 시험 5에서 맞춘다.
- **`lane_trace`를 함께 켜면 steer_net이 막지 못한다.** steer_net은 속도 0을 내고 1초마다 오류를 알리지만, 다른 노드가 보내는 `/cmd_lane`은 그대로 decision_auto에 들어간다(시험에서는 다른 노드의 명령이 그대로 나갔다). 출발 전에 `match_check.py --driver net`으로 확인한다.
- **영상이 끊겼다 돌아오면 사람이 누르지 않아도 다시 달린다.** r32의 차선 입력 끊김과 같은 동작이다(주차 고장처럼 정지를 유지하지 않는다).
- **작은 조향은 바퀴까지 가지 않는다.** serial_sender는 STN 50 미만을 0으로 하고, 펌웨어는 지금 각에서 4°(STN 133) 이내의 명령에 움직이지 않는다. 그래서 3단위 이하의 차선 보정은 바퀴에 나타나지 않을 수 있다. 2024년 펌웨어도 그랬는지는 알 수 없다.
- **카메라 해상도.** 모델은 640×480 영상으로 학습했고, 지금 launch는 cam_lane을 320×240으로 받아 steer_net이 두 배로 늘린다. 640×480 영상을 줄였다 늘려 어림해 보면(`results/resolution_study.txt`) 모델의 분류는 시험 영상 40장 중 39장이 같았으나(다른 한 장은 잡음 영상), 차선 보정은 합성 도로 1,000장 중 보정이 나오던 430장에서 97장이 0이 되었다. 실차 시험 2·3에서 보정이 잘 나오지 않으면 `s1_stack.launch.py`의 cam_lane `image_width`·`image_height`를 640·480으로 바꿔 비교한다(현장 기록은 640×480에서 영상이 많이 빠진다고 적고 있으므로 영상 수도 함께 본다).
- **모델이 '오른쪽'을 드물게 낸다.** 도면 트랙 시뮬레이터 영상 24장(학습한 영상과 다르므로 참고만)에서, 차가 오른쪽으로 벗어난 자세 8곳 중 7곳을 왼쪽으로 읽었지만 왼쪽으로 벗어난 자세 8곳은 모두 가운데로 읽었고 오른쪽은 한 번도 없었다. 반시계로 도는 트랙이라 학습 영상에 오른쪽이 적었을 것으로 보인다. 오른쪽으로 되돌리는 일은 차선 보정이 맡는 구조이므로 `lane_assist`는 켜 두기를 권한다.

## 실차에서 할 것

r32 README의 원칙을 따른다. 바퀴를 띄운 상태에서 먼저 하고, 바닥 시험은 사람이 비상 정지를 잡고 한다. 합격 기준은 시험 전에 숫자로 정하고, 차량·노트북, 코드 SHA-256, 설정 값, 배터리, bag 경로, 확인자와 날짜를 기록한다.

| 번호 | 시험 | 볼 것 |
|---|---|---|
| 1 | 설치 | `pytest` 27개 통과. steer_net 시작 로그의 계산 엔진이 onnxruntime. `net_watch`의 계산 시간과 영상 수(장/초). 카메라 USB를 뽑았다 꽂고, `lane_trace`를 잠깐 함께 켰다 꺼도 steer_net이 죽지 않고 `STOP:` 로그를 냄(바퀴를 띄우고) |
| 2 | 카메라 장착 | 정지 모드, 직선 구간 2차로 가운데. `net_watch`의 차선 x·각이 기준(550, 1.11) 근처, 분류는 가운데 |
| 3 | 분류 확인 | 수동으로 한 바퀴 몰거나 손으로 밀며 `net_watch`를 보고 bag을 녹화. 직선 = 가운데, 왼쪽 커브 = 왼쪽, S자 오른쪽 커브에서 무엇을 내는지. `net_replay.py`로 분류 비율 기록. **여기서 맞지 않으면 주행 시험으로 가지 않는다** |
| 4 | 조향 방향 | 바퀴를 띄우고 자동(A). 왼쪽으로 읽는 장면에서 바퀴가 왼쪽으로. 반대면 `invert_steer: true` |
| 5 | 저속 주행 | `th_scale` 450에서 직선 → 왼쪽 커브 → 한 바퀴. 커브를 돌지 못하면 `stn_per_unit`을 5씩 올리고, 좌우로 크게 흔들리면 내림. `lane_assist` true/false 비교 |
| 6 | 고장 | 주행 중 카메라 USB를 뽑음, steer_net을 Ctrl+C로 끔: 명령 0까지의 시간과 실제 정지 거리(r32 H03·H12와 같은 방법). `lane_trace`를 함께 켠 채 `match_check --driver net`이 잡는지 |
| 7 | 두 바퀴 | 22장의 시간 측정 경기 진행 그대로. 시간, 침범·이탈 횟수 기록. 그 뒤 속도를 50씩 올림 |

## 출처

- 원 코드와 모델: `race.zip`의 `race/scripts/`(2024-07~08). `best_ss.h5`의 SHA-256 `d875d056127f566b61d64530d7eab549a65cc31b029017582913e9693dbe7580`.
- 기준 코드와 안전 동작: 「S1 실차용 수정판 r32」와 그 README, `tools/fault/`.
- 카메라 기준값의 뜻(guide_x, guide_slope): `jungho_lane_masking_for_race.py`와 `S1/lane_trace/lane_trace/lane_trace.py`의 `lane_detect()`.
- 조향 환산(1 rad = 2500 STN)과 최대 750: `lane_trace.py` 909행, `front_1019.yaml`의 `steer_max_v3`. 펌웨어 불감대 4°: `S1.ino`의 `STEER_HYST_DEG`. STN 50 미만 0: `s1_stack.yaml`의 `stn_deadzone`.
