# steer_net

학습된 조향 모델로 차선 카메라 영상을 보고 `/cmd_lane`을 내는 노드다. 시간 측정 경기에서 `lane_trace` 대신 켠다.
2024년 ROS1 `race` 패키지(`DecisionMaker_for_race.py`, `jungho_lane_masking_for_race.py`, `final_node.py`)를 옮겼다.

설치: `pip install onnxruntime "numpy<2.0"` (없으면 OpenCV로 돌아가지만 느리다)

```
ros2 launch s1_stack s1_stack.launch.py mode:=time_trial
ros2 run steer_net steer_net --ros-args --params-file ~/s1_ws/src/S1/steer_net/config/steer_net.yaml
python3 ~/s1_ws/src/S1/scripts/match_tools/match_check.py --mode time_trial --driver net
```

| 파일 | 내용 |
|---|---|
| `steer_net/steer_net.py` | 노드. 영상이 끊기거나 분류가 4개 모이기 전, `/cmd_lane`을 보내는 노드가 또 있을 때는 속도 0 |
| `steer_net/steer_logic.py` | 분류 → 조향 계산(가중 평균, 차선 보정 평균, 합치기, STN 환산) |
| `steer_net/lane_assist.py` | 오른쪽 차선 하나로 내는 보정과, 카메라 장착 확인용 차선 위치·각 |
| `steer_net/model_runner.py` | `model/best_ss.onnx`를 onnxruntime이나 OpenCV로 계산 |
| `model/best_ss.onnx` | `best_ss.h5`(Keras 2.12)를 `tools/h5_to_onnx.py`로 옮긴 모델. 입력 640×480 BGR 0~255, 출력 왼쪽·가운데·오른쪽 확률 |
| `config/steer_net.yaml` | 설정. `stn_per_unit`(조향 배율)은 실차에서 맞춘다 |
| `test/` | `python3 -m pytest -q test` — 27개. ROS 없이 돈다 |

토픽: 받는 것 `/cam_lane/image_raw`(sensor_msgs/Image). 내는 것 `/cmd_lane`(geometry_msgs/Twist, `linear.x` 0~1, `angular.z` STN·+왼쪽),
`/steer_net/state`(std_msgs/Float32MultiArray: 확률 3개, 모델 조향, 차선 보정, 최종 조향, 계산 ms, 차선 x, 차선 각).

전제와 한계, 확인한 것과 실차에서 할 것은 추가분(S1_steer_net_추가분_n1)의 `README.md`에 있다.
