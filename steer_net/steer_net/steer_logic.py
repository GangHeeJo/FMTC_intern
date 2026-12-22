#!/usr/bin/env python3
"""steer_logic: 학습된 조향 모델의 출력(분류)을 조향 명령으로 바꾸는 계산. ROS와 무관해 따로 시험할 수 있다.

2024년 ROS1 코드(race 패키지)의 계산을 그대로 옮겼다.
    DecisionMaker_for_race.py  control_choose()        → SteerFilter
    final_node.py              lane_masking_callback() → LaneAverage
    final_node.py              arduino_command_pub()   → fuse()

조향 단위: 원 코드의 값(−16 … +16, + = 왼쪽)을 그대로 쓴다. 이 값이 바퀴 각으로 얼마인지는 2024년 펌웨어가
정했는데 그 펌웨어가 남아 있지 않다. 그래서 STN으로 바꾸는 배율(stn_per_unit)은 실차에서 재서 정한다.
"""
import cv2
import numpy as np

CLASS_LEFT, CLASS_MIDDLE, CLASS_RIGHT = 1, 2, 3     # 모델 출력 0·1·2에 1을 더한 값(원 코드와 같음)
CLASS_NAMES = {CLASS_LEFT: 'left', CLASS_MIDDLE: 'middle', CLASS_RIGHT: 'right'}
STEER_UNIT_MAX = 16                                 # 분류가 한쪽으로만 이어질 때의 조향 크기
IMAGE_W, IMAGE_H = 640, 480                         # 모델이 학습한 영상 크기


def class_from_prob(prob):
    """모델 출력(왼쪽·가운데·오른쪽 확률 3개) → 분류 번호 1·2·3"""
    p = np.asarray(prob, dtype=np.float64).reshape(-1)
    if p.shape[0] != 3 or not np.all(np.isfinite(p)):
        raise ValueError(f'모델 출력이 확률 3개가 아님: {prob}')
    return int(np.argmax(p)) + 1


class SteerFilter:
    """최근 4개 분류의 가중 평균으로 조향값을 만든다(원 코드 control_choose).

    평균 = (5·c[3] + 4·c[2] + 2·c[1] + c[0]) / 12   (c[3]이 가장 새 분류)
    조향 = round(−16 × 평균 + 32)                  → 왼쪽만 이어지면 +16, 가운데 0, 오른쪽 −16
    분류가 4개 모이기 전에는 None을 돌려준다. 원 코드는 이때 분류 번호(1~3)를 조향값으로 그대로 냈다.
    """

    def __init__(self):
        self.history = []

    def reset(self):
        self.history = []

    def push(self, cls):
        if cls not in CLASS_NAMES:
            raise ValueError(f'분류 번호는 1·2·3: {cls}')
        self.history.append(cls)
        if len(self.history) < 4:
            return None
        c = self.history
        mean_val = (5 * c[3] + 4 * c[2] + 2 * c[1] + c[0]) / 12
        steer = round(-16 * mean_val + 32)
        self.history.pop(0)
        return steer


class LaneAverage:
    """차선 보정값의 최근 3개 평균을 정수로(원 코드 final_node의 큐).

    원 코드는 보정값을 Float32 토픽으로 받았으므로 여기서도 float32로 한 번 바꿔 같은 값이 되게 한다.
    """

    def __init__(self):
        self.values = []

    def reset(self):
        self.values = []

    def push(self, value):
        if len(self.values) == 3:
            self.values.pop(0)
        self.values.append(float(np.float32(value)))
        return round(sum(self.values) / len(self.values))


def fuse(net_steer, lane_corr):
    """모델 조향과 차선 보정을 합친다(원 코드 final_node.arduino_command_pub).

    차선 보정은 모델이 '직진(0)'이라고 할 때만 더한다. 모델이 한쪽 끝(±16)이고 보정이 같은 쪽으로 크면 1을 더하는
    가지도 원 코드에 있지만, 보정값은 ±5로 잘리므로 실제로는 타지 않는다(원 코드를 그대로 옮겨 둠).
    """
    if lane_corr != 0:
        if net_steer == 0:
            return round(net_steer + lane_corr)
        if net_steer == 16 and lane_corr > 8:
            return net_steer + 1
        if net_steer == -16 and lane_corr < -8:
            return net_steer - 1
    return net_steer


def steer_to_stn(steer, stn_per_unit, stn_max=1000.0, invert=False):
    """조향값(+ = 왼쪽) → /cmd_lane의 angular.z(STN, + = 왼쪽). ±stn_max로 자른다."""
    stn = float(steer) * float(stn_per_unit)
    if invert:
        stn = -stn
    return max(-float(stn_max), min(float(stn_max), stn))


def to_model_image(image):
    """카메라 영상(BGR)을 모델 입력 크기 640×480으로. 크기가 다르면 lane_trace와 같은 방법으로 늘린다."""
    if image is None or image.ndim != 3 or image.shape[2] != 3:
        raise ValueError('BGR 3채널 영상이 아님')
    if image.shape[1] != IMAGE_W or image.shape[0] != IMAGE_H:
        image = cv2.resize(image, (IMAGE_W, IMAGE_H), interpolation=cv2.INTER_LINEAR)
    return np.ascontiguousarray(image, dtype=np.uint8)
