#!/usr/bin/env python3
# steer_net: 학습된 조향 모델로 차선 카메라 영상을 보고 /cmd_lane을 내는 노드. 시간 측정 경기에서 lane_trace '대신' 켠다.
#
#   /cam_lane/image_raw (usb_cam) → steer_net → /cmd_lane → decision_auto → cmd_mux → serial_sender → 아두이노
#
# 2024년 ROS1 race 패키지의 세 노드를 하나로 옮긴 것이다.
#   DecisionMaker_for_race.py        영상 → 모델(왼쪽·가운데·오른쪽) → 최근 4장 가중 평균 → 조향 −16…+16
#   jungho_lane_masking_for_race.py  오른쪽 차선 하나로 작은 보정 −5…+5 (lane_assist 파라미터로 끌 수 있음)
#   final_node.py                    모델이 직진(0)이라고 할 때만 보정을 더함
# 원 코드와 다른 점
#   - 출력이 아두이노 직접 명령(Int16)이 아니라 /cmd_lane(Twist)이다. 출발·정지·모드 전환과 안전 동작은
#     기존 노드(decision_auto, cmd_mux, serial_sender, 펌웨어)가 그대로 맡는다. 원 코드의 키 a/s 출발·정지는 없다.
#   - 속도는 linear_speed × serial_sender의 th_scale로 정한다(원 코드는 속도 명령이 없었다).
#   - 영상이 image_timeout_s 넘게 안 오면 속도 0을 낸다(원 코드는 마지막 영상으로 계속 조향했다).
#   - 분류가 4개 모이기 전에는 속도 0을 낸다(원 코드는 분류 번호를 조향값으로 냈다).
#   - /cmd_lane을 보내는 노드가 또 있으면(lane_trace를 함께 켬) 속도 0을 내고 오류를 알린다.
#   - 새 영상이 왔을 때만 모델을 돌린다(원 코드는 32 Hz로 같은 영상을 다시 넣기도 했다).
import os
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Float32MultiArray

from obs_evade.lane_pose import lane_view
from steer_net.lane_assist import lane_measure
from steer_net.model_runner import SteerModel
from steer_net.steer_logic import LaneAverage, SteerFilter, class_from_prob, fuse, steer_to_stn, to_model_image

CMD_TOPIC = '/cmd_lane'
# 노드를 켤 때만 읽는 값(실행 중에 ros2 param set으로 바꾸려 하면 거부한다)
FIXED_PARAMS = ('model_path', 'backend', 'threads', 'image_topic', 'stn_max', 'image_timeout_s', 'rate_hz',
                'slow_infer_ms')


DUAL_PARAMS = ('dual_view', 'dual_dy', 'dual_dx_left', 'dual_dx_right', 'dual_gain_left', 'dual_gain_right', 'dual_tau_s',
               'curve_slow', 'speed_straight', 'speed_curve', 'speed_stn_low', 'speed_stn_high', 'speed_up_s',
               'lane_center', 'lane_center_weight', 'lane_center_max', 'lane_center_tau_s',
               'lane_center_hold_s', 'lane_center_s_guard')
BOOL_PARAMS = ('dual_view', 'curve_slow', 'lane_center')
DUAL_WEIGHTS = (1, 2, 4, 5)     # 최근 4장의 가중치(SteerFilter와 같음, 뒤가 가장 새 영상)


def shift_xy(image, dx, dy):
    """영상을 가로 dx, 세로 dy px 옮긴다(+ = 오른쪽·아래, 640x480 기준). 빈 곳은 가장자리 색으로 채운다."""
    m = np.float32([[1, 0, dx], [0, 1, dy]])
    return cv2.warpAffine(image, m, (image.shape[1], image.shape[0]), borderMode=cv2.BORDER_REPLICATE)


def dual_stn(history, gain_left, gain_right):
    """최근 (P(왼쪽), P(오른쪽)) 목록 → STN(+ = 왼쪽). 4장이 모이기 전에는 None."""
    if len(history) < len(DUAL_WEIGHTS):
        return None
    w = np.array(DUAL_WEIGHTS, dtype=float) / sum(DUAL_WEIGHTS)
    left, right = w @ np.array(history[-len(DUAL_WEIGHTS):], dtype=float)
    return float(gain_left * left - gain_right * right)


def smooth(prev, value, dt, tau):
    """값이 tau초에 걸쳐 따라가게 늦춘다(1차 필터). prev가 None이거나 tau가 0 이하면 value 그대로."""
    if prev is None or tau <= 0.0:
        return value
    return prev + (1.0 - float(np.exp(-max(dt, 0.0) / tau))) * (value - prev)


def curve_speed(stn, prev, dt, d):
    """조향 크기(STN)에 따른 속도(0~1). speed_stn_low 이하면 speed_straight, speed_stn_high 이상이면 speed_curve,
    그 사이는 직선으로 잇는다. 줄일 때는 바로, 올릴 때는 speed_up_s초에 걸쳐 올린다. 출발할 때(prev None)는 커브 속도부터."""
    fast, slow = float(d['speed_straight']), float(d['speed_curve'])
    target = float(np.interp(abs(stn), (float(d['speed_stn_low']), float(d['speed_stn_high'])), (fast, slow)))
    if prev is None:
        prev = min(fast, slow)
    if target > prev and float(d['speed_up_s']) > 0.0:
        target = min(target, prev + abs(fast - slow) * max(dt, 0.0) / float(d['speed_up_s']))
    return max(0.0, min(1.0, target))


def lane_center_target(stn, ref, weight, limit):
    """모델 조향 stn에 더할 차선 가운데 보정(STN). 차선 기준 조향 ref 쪽으로 weight만큼 당기고 ±limit로 자른다.
    ref가 None(차선을 못 봄)이면 0."""
    if ref is None:
        return 0.0
    return float(np.clip(weight * (ref - stn), -limit, limit))


def safe_correction(stn, corr, limit, bend, dash, edge, crosswalk, guard):
    """차선 화면으로 본 상황에 맞게 보정(corr)을 고친다(2026-12-22 17:25 주행). 값이 None이면 그 조건은 안 봄.
      횡단보도: 줄무늬를 차선으로 잘못 보므로 보정하지 않음(모델만으로 직진)
      점선이 오른쪽으로 꺾임(S자)·차가 점선에 붙거나 넘음: 왼쪽(+) 보정을 줄이거나 막음
      왼쪽 커브에서 오른쪽 실선에 붙음: 왼쪽으로 최대(1000)까지 꺾을 수 있게 함"""
    if crosswalk:
        return 0.0
    if bend is not None and bend > guard:
        corr = min(corr, 0.0)
    if dash is not None:
        corr = min(corr, limit * float(np.clip(1.0 - (dash - 0.05) / 0.15, 0.0, 1.0)))
    if edge is not None and (bend is None or bend <= guard):
        corr = max(corr, float(np.clip((0.42 - edge) / 0.2, 0.0, 1.0)) * (1000.0 - stn))
    return corr


def shift_image(image, dx):
    """영상을 가로로 dx px 옮긴다(+ = 오른쪽, 640x480 기준). 빈 곳은 가장자리 색으로 채운다. 0이면 그대로 돌려준다.
    카메라를 옆으로 돌린 것과 비슷한 효과로, 모델이 보는 차선 위치를 옮긴다(차가 붙는 위치를 바꿈)."""
    if not dx:
        return image
    m = np.float32([[1, 0, dx], [0, 1, 0]])
    return cv2.warpAffine(image, m, (image.shape[1], image.shape[0]), borderMode=cv2.BORDER_REPLICATE)


class SteerNet(Node):
    def __init__(self):
        super().__init__('steer_net')
        any_type = ParameterDescriptor(dynamic_typing=True)     # 설정 파일에 1.0 대신 1이라고 적어도 받게

        # 모델 파일. 비워 두면 패키지에 들어 있는 model/best_ss.onnx
        self.declare_parameter('model_path', '')
        # 계산 엔진: auto(onnxruntime이 있으면 그것, 없으면 opencv) | onnxruntime | opencv
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('threads', 2, any_type)
        self.declare_parameter('image_topic', '/cam_lane/image_raw')
        # 전진 속도(linear.x, 0~1). serial_sender의 th_scale과 곱해져 실제 TH가 된다(lane_trace와 같은 뜻)
        self.declare_parameter('linear_speed', 1.0, any_type)
        # 조향 1단위(원 코드의 −16…+16)를 STN 몇으로 보낼지. 실차에서 재서 정한다(config/steer_net.yaml 설명)
        self.declare_parameter('stn_per_unit', 43.6, any_type)
        self.declare_parameter('stn_max', 1000.0, any_type)
        # 바퀴가 반대로 꺾이면 true(실차 시험 4에서 확인)
        self.declare_parameter('invert_steer', False)
        # 오른쪽 차선 보정(원 코드의 jungho_lane_masking + final_node). false면 모델 조향만 쓴다
        self.declare_parameter('lane_assist', True)
        # 모델에 넣는 영상을 가로로 옮기는 px(+ = 오른쪽, 640x480 기준). 0이면 그대로. 실행 중에 바꿀 수 있다
        self.declare_parameter('image_shift_px', 0.0, any_type)
        # 두 위치 보기(2026-12-22 team3): 같은 영상을 두 위치로 옮겨 모델에 두 번 넣고, 왼쪽 확률은 dual_dx_left에서,
        # 오른쪽 확률은 dual_dx_right에서 읽어 STN = gain_left·P왼 − gain_right·P오. 카메라 각도가 학습 때와 달라 한
        # 위치로는 한쪽 커브만 맞기 때문. 켜면 image_shift_px, stn_per_unit, lane_assist는 쓰지 않는다
        self.declare_parameter('dual_view', False)
        self.declare_parameter('dual_dy', 50.0, any_type)
        self.declare_parameter('dual_dx_left', -120.0, any_type)
        self.declare_parameter('dual_dx_right', -20.0, any_type)
        self.declare_parameter('dual_gain_left', 550.0, any_type)
        self.declare_parameter('dual_gain_right', 450.0, any_type)
        # 조향을 늦추는 시간(초). 모델이 차선 기반 주행보다 0.5~0.75초 먼저 조향을 바꿔 커브 끝에서 일찍 푸는 것을 줄임. 0이면 끔
        self.declare_parameter('dual_tau_s', 0.0, any_type)
        # 커브 감속(2026-12-22 team3, dual_view일 때만): 조향을 크게 꺾을수록 속도를 낮춘다. 켜면 linear_speed는 쓰지 않는다
        self.declare_parameter('curve_slow', False)
        self.declare_parameter('speed_straight', 0.7, any_type)
        self.declare_parameter('speed_curve', 0.45, any_type)
        self.declare_parameter('speed_stn_low', 200.0, any_type)
        self.declare_parameter('speed_stn_high', 400.0, any_type)
        self.declare_parameter('speed_up_s', 1.0, any_type)
        # 차선 가운데 보정(2026-12-22 team3, dual_view일 때만): 모델은 차가 차선 안에서 치우친 것을 모르므로, lane_trace가
        # 계산한 조향 쪽으로 lane_center_weight만큼 당긴다. lane_trace는 /cmd_lane을 /lane_ref로 이름을 바꿔 켠다.
        # 차선을 못 보거나, 1차선이거나, 차선 변경 중이면 보정을 0으로 되돌린다(모델만으로 달림)
        self.declare_parameter('lane_center', False)
        self.declare_parameter('lane_center_weight', 0.6, any_type)
        self.declare_parameter('lane_center_max', 450.0, any_type)
        self.declare_parameter('lane_center_tau_s', 0.2, any_type)
        # 차선을 놓쳐도(점선 사이 등) 마지막으로 본 차선 기준 조향을 이 시간만큼 더 씀(초)
        self.declare_parameter('lane_center_hold_s', 0.5, any_type)
        # 점선이 앞으로 1 m에 이만큼(m) 넘게 오른쪽으로 꺾이면 왼쪽 보정을 하지 않음(S자에서 왼쪽 보정이 점선을 넘게 함,
        # 2026-12-22 17:00). 왼쪽 커브는 −0.2 이하, S자는 +0.1~+0.4였음. 9처럼 크게 하면 이것과
        # 횡단보도·점선·오른쪽 실선 조건(safe_correction)을 모두 끔
        self.declare_parameter('lane_center_s_guard', 9.0, any_type)
        # 영상이 이 시간보다 오래 안 오면 속도 0
        self.declare_parameter('image_timeout_s', 0.3, any_type)
        self.declare_parameter('rate_hz', 30.0, any_type)
        # 모델 한 번이 이보다 오래 걸리면 경고(영상 간격 33 ms보다 길면 처리하지 못한 영상은 건너뛴다)
        self.declare_parameter('slow_infer_ms', 100.0, any_type)

        def gp(name):
            return self.get_parameter(name).value

        self.linear_speed = float(gp('linear_speed'))
        self.stn_per_unit = float(gp('stn_per_unit'))
        self.stn_max = float(gp('stn_max'))
        self.invert_steer = bool(gp('invert_steer'))
        self.lane_assist = bool(gp('lane_assist'))
        self.image_shift_px = float(gp('image_shift_px'))
        self.image_timeout = float(gp('image_timeout_s'))
        self.slow_infer_ms = float(gp('slow_infer_ms'))
        self.dual = {n: gp(n) for n in DUAL_PARAMS}
        self.dual_history = []
        self.dual_smooth = None         # 늦춘 조향(STN)과 그 시각
        self.dual_speed = None          # 직전 속도(커브 감속)
        self.lane_corr = None           # 지금 더하고 있는 차선 가운데 보정(STN)
        self.lane_cmd = None            # 가장 새 /lane_ref 조향(차선을 봤는지는 바로 뒤에 오는 /lane_detected로 앎)
        self.lane_ref = None            # 차선을 본 영상의 (조향, 시각)
        self.view = {}                  # lane_view 값별 마지막 (값, 시각)
        self.crosswalk_t = None         # 횡단보도를 마지막으로 본 시각
        self.lane_busy = [False, False]  # [1차선(/lane_change_flag), 차선 변경 중(/lane_changing)]
        rate_hz = float(gp('rate_hz'))
        self.check_values(self.linear_speed, self.stn_per_unit)
        if rate_hz <= 0 or self.image_timeout <= 0:
            raise ValueError('rate_hz와 image_timeout_s는 0보다 커야 함')

        model_path = str(gp('model_path')) or os.path.join(
            get_package_share_directory('steer_net'), 'model', 'best_ss.onnx')
        self.model = SteerModel(model_path, backend=str(gp('backend')), threads=int(gp('threads')))
        self.get_logger().info(f'model {model_path} ({self.model.backend}), linear_speed {self.linear_speed}, '
                               f'stn_per_unit {self.stn_per_unit}, lane_assist {self.lane_assist}, image_shift_px {self.image_shift_px}')

        self.bridge = CvBridge()
        self.steer_filter = SteerFilter()
        self.lane_average = LaneAverage()
        self.latest_msg = None          # 가장 새 영상(메시지 그대로)
        self.latest_time = None         # 그 영상을 받은 시각(초)
        self.latest_seq = 0             # 받은 영상 번호
        self.done_seq = 0               # 모델에 넣은 마지막 영상 번호
        self.last_cmd = None            # 마지막으로 낸 주행 명령(새 영상이 없을 때 다시 보냄)
        self.last_stn = 0.0             # 마지막 조향(STN). 멈출 때 바퀴를 그 자리에 둔다

        self.add_on_set_parameters_callback(self.on_params)
        self.sub_image = self.create_subscription(Image, str(gp('image_topic')), self.on_image, qos_profile_sensor_data)
        self.create_subscription(Twist, '/lane_ref', self.on_lane_ref, 10)
        self.create_subscription(Bool, '/lane_detected', self.on_lane_seen, 10)
        self.create_subscription(Float32, '/stop_line_y', self.on_stop_line, 10)
        self.create_subscription(Bool, '/lane_change_flag', lambda m: self.on_lane_busy(0, m), 10)
        self.create_subscription(Bool, '/lane_changing', lambda m: self.on_lane_busy(1, m), 10)
        self.pub_cmd = self.create_publisher(Twist, CMD_TOPIC, 10)
        # 기록·확인용: [P(왼쪽), P(가운데), P(오른쪽), 모델 조향, 차선 보정, 최종 조향, 모델 시간(ms),
        #              오른쪽 차선의 x(y=300, 픽셀), 그 각(rad)] — 차선을 못 찾았거나 lane_assist가 꺼져 있으면 뒤 둘은 −1
        self.pub_state = self.create_publisher(Float32MultiArray, '/steer_net/state', 10)
        self.timer = self.create_timer(1.0 / rate_hz, self.on_timer)

    @staticmethod
    def check_values(linear_speed, stn_per_unit):
        if not 0.0 <= linear_speed <= 1.0:
            raise ValueError(f'linear_speed는 0~1: {linear_speed}')
        if not 0.0 < stn_per_unit <= 100.0:
            raise ValueError(f'stn_per_unit은 0 초과 100 이하: {stn_per_unit}')

    def on_params(self, params):
        """ros2 param set으로 노드를 다시 켜지 않고 바꿀 수 있는 값: linear_speed, stn_per_unit, invert_steer, lane_assist.
        범위 밖이면 거부하고 기존 값을 유지한다."""
        speed, per_unit = self.linear_speed, self.stn_per_unit
        invert, assist = self.invert_steer, self.lane_assist
        shift = self.image_shift_px
        dual = dict(self.dual)
        for p in params:
            if p.name == 'linear_speed':
                speed = float(p.value)
            elif p.name == 'stn_per_unit':
                per_unit = float(p.value)
            elif p.name == 'invert_steer':
                invert = bool(p.value)
            elif p.name == 'lane_assist':
                assist = bool(p.value)
            elif p.name == 'image_shift_px':
                shift = float(p.value)
            elif p.name in DUAL_PARAMS:
                dual[p.name] = bool(p.value) if p.name in BOOL_PARAMS else float(p.value)
            elif p.name in FIXED_PARAMS:
                return SetParametersResult(successful=False, reason=f'{p.name}은 실행 중에 바꿀 수 없음(노드를 다시 켬)')
        if abs(shift) > 200:
            return SetParametersResult(successful=False, reason=f'image_shift_px는 ±200 이내: {shift}')
        if not (0.0 <= dual['speed_curve'] <= 1.0 and 0.0 <= dual['speed_straight'] <= 1.0
                and dual['speed_stn_low'] < dual['speed_stn_high']):
            return SetParametersResult(successful=False, reason='speed_straight·speed_curve는 0~1, speed_stn_low < speed_stn_high')
        if not (0.0 <= dual['lane_center_weight'] <= 1.0 and 0.0 <= dual['lane_center_max'] <= 1000.0):
            return SetParametersResult(successful=False, reason='lane_center_weight는 0~1, lane_center_max는 0~1000')
        try:
            self.check_values(speed, per_unit)
        except ValueError as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.linear_speed, self.stn_per_unit = speed, per_unit
        self.invert_steer, self.lane_assist = invert, assist
        self.image_shift_px = shift
        self.dual = dual
        self.get_logger().info(f'linear_speed {speed}, stn_per_unit {per_unit}, '
                               f'invert_steer {invert}, lane_assist {assist}, image_shift_px {shift}, {dual}')
        return SetParametersResult(successful=True)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_lane_ref(self, msg):
        self.lane_cmd = float(msg.angular.z)

    def on_lane_seen(self, msg):
        if msg.data and self.lane_cmd is not None:
            self.lane_ref = (self.lane_cmd, self.now())

    def on_lane_busy(self, i, msg):
        self.lane_busy[i] = bool(msg.data)
        if msg.data:
            self.lane_ref = None        # 차선이 바뀌므로 전에 본 값은 버림

    def lane_ref_stn(self):
        """지금 믿을 수 있는 차선 기준 조향(STN). 못 쓰는 상황이면 None."""
        if not self.dual['lane_center'] or self.lane_ref is None or any(self.lane_busy):
            return None
        return self.lane_ref[0] if self.now() - self.lane_ref[1] <= float(self.dual['lane_center_hold_s']) else None

    def on_stop_line(self, msg):
        """lane_trace가 찾은 횡단보도 정지선(없으면 −1)"""
        if msg.data > 0.0:
            self.crosswalk_t = self.now()

    def fix_correction(self, image, stn, corr):
        """차선 화면을 보고 보정을 고친다(safe_correction). 점선 사이 빈 곳에서는 마지막 값을 lane_center_hold_s 동안 씀"""
        guard = float(self.dual['lane_center_s_guard'])
        if guard >= 9.0 or any(self.lane_busy):
            return corr
        now, hold = self.now(), float(self.dual['lane_center_hold_s'])
        view = lane_view(image)
        if view['stripes']:
            self.crosswalk_t = now
        for k in ('bend', 'dash', 'edge'):
            if view[k] is not None:
                self.view[k] = (view[k], now)
        v = {k: self.view[k][0] if k in self.view and now - self.view[k][1] <= hold else None for k in ('bend', 'dash', 'edge')}
        crosswalk = self.crosswalk_t is not None and now - self.crosswalk_t <= 0.7
        return safe_correction(stn, corr, float(self.dual['lane_center_max']), v['bend'], v['dash'], v['edge'], crosswalk, guard)

    def on_image(self, msg):
        """영상은 받아 두기만 한다. 모델은 타이머에서 가장 새 영상 한 장에만 돌린다(밀린 영상은 건너뜀)."""
        self.latest_msg = msg
        self.latest_time = self.now()
        self.latest_seq += 1

    def publish_stop(self, reason, level='warn'):
        """속도 0. 조향은 마지막 값을 그대로 둔다(멈추면서 바퀴를 돌리지 않게). 가중 평균도 처음부터 다시 모은다."""
        self.steer_filter.reset()
        self.lane_average.reset()
        self.dual_history = []
        self.dual_smooth = None
        self.dual_speed = None
        self.lane_corr = None
        self.last_cmd = None
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = float(self.last_stn)
        self.pub_cmd.publish(cmd)
        # rclpy는 로그를 부른 줄마다 심각도를 기억하고 달라지면 예외를 내므로, 두 심각도를 서로 다른 줄에서 부른다
        if level == 'error':
            self.get_logger().error(f'STOP: {reason}', throttle_duration_sec=1.0)
        else:
            self.get_logger().warn(f'STOP: {reason}', throttle_duration_sec=1.0)

    def on_timer(self):
        # ① 다른 노드도 /cmd_lane을 보내고 있으면(lane_trace를 함께 켬) 두 명령이 섞인다 → 정지
        if self.count_publishers(CMD_TOPIC) > 1:
            self.publish_stop(f'{CMD_TOPIC}을 보내는 노드가 둘 이상(lane_trace를 끈다)', level='error')
            return
        # ② 영상이 없거나 오래됨 → 정지
        now = self.now()
        if self.latest_time is None or now - self.latest_time > self.image_timeout:
            self.publish_stop('no camera image')
            return
        # ③ 새 영상이 아니면 직전 명령을 다시 보낸다(가중 평균에 같은 영상을 두 번 넣지 않음)
        if self.latest_seq == self.done_seq:
            if self.last_cmd is not None:
                self.pub_cmd.publish(self.last_cmd)
            return
        self.done_seq = self.latest_seq

        # ④ 모델과 차선 보정
        try:
            image = to_model_image(self.bridge.imgmsg_to_cv2(self.latest_msg, desired_encoding='bgr8'))
            if self.dual['dual_view']:
                self.run_dual(image)
                return
            image = shift_image(image, self.image_shift_px)
            t0 = time.perf_counter()
            prob = self.model.predict(image)
            infer_ms = (time.perf_counter() - t0) * 1000.0
            net_steer = self.steer_filter.push(class_from_prob(prob))
            lane = lane_measure(image) if self.lane_assist else (0.0, 0, -1.0, -1.0)
            lane_corr = self.lane_average.push(lane[0]) if self.lane_assist else 0
        except Exception as e:                                  # 영상 형식·모델 오류: 죽지 않고 정지 명령을 낸다
            self.publish_stop(f'{type(e).__name__}: {e}', level='error')
            return
        if infer_ms > self.slow_infer_ms:
            self.get_logger().warn(f'model {infer_ms:.0f} ms (> {self.slow_infer_ms:.0f})', throttle_duration_sec=2.0)

        # ⑤ 분류가 4개 모이기 전에는 출발하지 않는다
        if net_steer is None:
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = float(self.last_stn)
            self.last_cmd = cmd
            self.pub_cmd.publish(cmd)
            self.publish_state(prob, 0, lane_corr, 0, infer_ms, lane)
            return

        # ⑥ 조향 → /cmd_lane
        steer = fuse(net_steer, lane_corr)
        self.last_stn = steer_to_stn(steer, self.stn_per_unit, self.stn_max, self.invert_steer)
        cmd = Twist()
        cmd.linear.x = float(self.linear_speed)
        cmd.angular.z = float(self.last_stn)
        self.last_cmd = cmd
        self.pub_cmd.publish(cmd)
        self.publish_state(prob, net_steer, lane_corr, steer, infer_ms, lane)

    def run_dual(self, image):
        """두 위치 보기로 조향을 구해 /cmd_lane을 낸다(dual_view 설명 참고)."""
        d = self.dual
        t0 = time.perf_counter()
        left = self.model.predict(shift_xy(image, float(d['dual_dx_left']), float(d['dual_dy'])))[0]
        right = self.model.predict(shift_xy(image, float(d['dual_dx_right']), float(d['dual_dy'])))[2]
        infer_ms = (time.perf_counter() - t0) * 1000.0
        if infer_ms > self.slow_infer_ms:
            self.get_logger().warn(f'dual {infer_ms:.0f} ms (> {self.slow_infer_ms:.0f})', throttle_duration_sec=2.0)
        self.dual_history = (self.dual_history + [(left, right)])[-len(DUAL_WEIGHTS):]
        stn = dual_stn(self.dual_history, float(d['dual_gain_left']), float(d['dual_gain_right']))
        cmd = Twist()
        model_stn, corr = self.last_stn, 0.0
        if stn is not None:
            now = time.perf_counter()
            dt, raw = 0.0, stn
            if self.dual_smooth is not None:
                dt = now - self.dual_smooth[1]
                stn = smooth(self.dual_smooth[0], stn, dt, float(d['dual_tau_s']))
            self.dual_smooth = (stn, now)
            model_stn = stn
            if d['lane_center']:
                target = lane_center_target(stn, self.lane_ref_stn(), float(d['lane_center_weight']), float(d['lane_center_max']))
                target = self.fix_correction(image, stn, target)
                corr = smooth(0.0 if self.lane_corr is None else self.lane_corr, target, dt, float(d['lane_center_tau_s']))
                stn += corr
            self.lane_corr = corr
            self.last_stn = steer_to_stn(stn, 1.0, self.stn_max, self.invert_steer)
            if d['curve_slow']:
                # 늦추기 전 조향(먼저 반응)과 늦춘 조향 중 큰 쪽으로 정해, 커브 전에 줄이고 다 돌 때까지 유지
                self.dual_speed = curve_speed(max(abs(raw), abs(stn)), self.dual_speed, dt, d)
                cmd.linear.x = float(self.dual_speed)
            else:
                cmd.linear.x = float(self.linear_speed)
        cmd.angular.z = float(self.last_stn)
        self.last_cmd = cmd
        self.pub_cmd.publish(cmd)
        # 기록: 조향 칸은 STN 그대로(모델, 차선 보정, 최종), 차선 칸은 쓰지 않으므로 −1
        self.publish_state((left, 0.0, right), model_stn, corr, self.last_stn, infer_ms, (0.0, 0, -1.0, -1.0))

    def publish_state(self, prob, net_steer, lane_corr, steer, infer_ms, lane):
        msg = Float32MultiArray()
        msg.data = [float(prob[0]), float(prob[1]), float(prob[2]),
                    float(net_steer), float(lane_corr), float(steer), float(infer_ms),
                    float(lane[2]), float(lane[3])]
        self.pub_state.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SteerNet()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C로 끌 때 오류 메시지 없이 끝냄
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
