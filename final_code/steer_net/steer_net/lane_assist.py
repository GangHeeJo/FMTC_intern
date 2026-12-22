#!/usr/bin/env python3
"""lane_assist: 오른쪽 차선 하나를 보고 내는 작은 조향 보정(−5 … +5, + = 왼쪽). ROS와 무관하다.

2024년 ROS1 코드 jungho_lane_masking_for_race.py의 lane_detect()를 옮겼다. 계산과 상수는 그대로다.
원 코드가 예외로 멈추던 경우만 다르게 했다(그 프레임의 보정을 0으로 한다).
    1. 직선이 하나도 검출되지 않은 프레임(원 코드: 변수 i가 없어 예외). 시험 영상 3,240장 중 31장이 이 경우였다
    2. 맞춘 직선이 수평이라 y = 300과 만나는 x를 구할 수 없는 프레임(원 코드: 정수 변환 예외)
원 코드의 색 확인(check_pixel_color)은 화면 끝 3픽셀 안이면 예외를 내게 되어 있으나, 관심 영역 조건 때문에 그런
직선(중점 x ≥ 628)은 색 확인 전에 걸러져 실제로는 일어나지 않는다. 여기서는 그 경우 흰색이 아니라고 답하게만 해 두었다.

보는 영역과 기준값은 640×480 화면, 2024년 카메라 장착 위치를 전제로 한다.
"""
import warnings

import cv2
import numpy as np

# ---- 원 코드의 상수 ----
CROP_START, CROP_END = (100, 220), (640, 450)   # 엣지를 남기는 사각형(왼쪽 위, 오른쪽 아래)
M1, N1 = 0.3, (620, 380)                        # 관심 영역 경계 ①: 이 사선보다 위쪽
M2, N2 = 8, (630, 400)                          # 관심 영역 경계 ②: 이 사선보다 아래쪽
RIGHT1, RIGHT2 = 330, 640                       # 중점의 x 범위
MIN_SLOPE = 0.4
WHITE_THRESHOLD = 180
Y_VALUE = 300                                   # 이 높이에서 차선의 x를 읽는다
GUIDE_X = 550                                   # 차가 차로 가운데일 때 그 x
GUIDE_ANGLE = 1.11                              # 그때 차선의 각(rad). 원 코드의 guide_slope — 장착 확인용으로만 쓴다
GAIN = 5 / (600 - GUIDE_X)                      # x 오차 1픽셀당 보정 0.1
STEER_LIMIT = 5
MAX_LINES = 3                                   # 이보다 많이 잡히면 횡단보도로 보고 보정 0


def auto_canny(image, sigma=0.33):
    """밝기 중앙값으로 문턱을 정하는 Canny(원 코드와 같음: 문턱은 흐린 영상에서, 엣지는 원본에서)"""
    image_blur = cv2.GaussianBlur(image, (3, 3), 0)
    v = np.median(image_blur)
    lower = int(max(0, (1.0 - sigma) * v))
    upper = int(min(255, (1.0 + sigma) * v))
    return cv2.Canny(image, lower, upper)


def image_crop(image, start_point, end_point):
    mask = np.zeros(image.shape[:2], dtype=np.uint8)
    cv2.rectangle(mask, start_point, end_point, 255, thickness=cv2.FILLED)
    return cv2.bitwise_and(image, image, mask=mask)


def is_white(image, x, y, threshold=WHITE_THRESHOLD):
    """(x, y)나 그 좌우 3픽셀이 흰색인지. 화면 끝 3픽셀 안이면 False(원 코드는 예외를 내지만 그런 입력은 오지 않는다)"""
    if x < 3 or x >= image.shape[1] - 3 or y < 0 or y >= image.shape[0]:
        return False
    return any(all(int(c) >= threshold for c in image[y, xx]) for xx in (x, x - 3, x + 3))


def select_lines(image, lines):
    """검출된 직선 가운데 오른쪽 차선으로 인정하는 것의 양 끝점 목록과 개수"""
    points, count = [], 0
    for line in lines:
        x1, y1, x2, y2 = (int(v) for v in line[0])
        slope = float('inf') if x2 == x1 else (y2 - y1) / (x2 - x1)
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        if (RIGHT1 < mx < RIGHT2
                and M1 * (mx - N1[0]) + (N1[1] - my) > 0
                and M2 * (mx - N2[0]) + (N2[1] - my) < 0
                and abs(slope) > MIN_SLOPE
                and is_white(image, int(mx), int(my))):
            points.append((x1, y1))
            points.append((x2, y2))
            count += 1
    return points, count


def find_lines(image):
    """영상에서 직선 후보를 찾는다(Canny 엣지 → 보는 사각형만 남김 → 확률적 Hough). 없으면 None"""
    edge = auto_canny(image)
    edge_crop = image_crop(edge, CROP_START, CROP_END)
    return cv2.HoughLinesP(edge_crop, rho=1, theta=np.pi / 180, threshold=20, minLineLength=70, maxLineGap=10)


def measure_from_lines(image, lines):
    """직선 후보 → (보정값 −5…+5, 인정한 직선 수, 차선의 x, 차선의 각).

    인정한 직선의 끝점들에 직선을 맞추고, 그 직선이 y = 300에서 지나는 x가 기준(550)보다 왼쪽이면 +(왼쪽으로),
    오른쪽이면 −로 보정한다. 직선이 없거나 4개 이상(횡단보도)이면 보정은 0이다.
    차선의 x(y = 300에서, 픽셀)와 각(화면 가로줄과 이루는 각, rad)은 카메라 장착을 확인하는 데 쓴다. 2024년 코드의
    기준은 x 550, 각 1.11이다. 맞춘 직선이 없으면 둘 다 −1이다.
    """
    if lines is None:
        return 0.0, 0, -1.0, -1.0
    points, count = select_lines(image, lines)
    if count == 0:
        return 0.0, 0, -1.0, -1.0
    arr = np.array(points)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')                      # 끝점의 x가 모두 같을 때의 polyfit 경고
        slope_fit, y_intercept_fit = np.polyfit(arr[:, 0], arr[:, 1], deg=1)
    if slope_fit == 0 or not np.isfinite(slope_fit) or not np.isfinite(y_intercept_fit):
        return 0.0, count, -1.0, -1.0
    x_value = int((Y_VALUE - y_intercept_fit) / slope_fit)
    angle = float(np.arctan(abs(slope_fit)))
    if count > MAX_LINES:
        return 0.0, count, float(x_value), angle
    steering = GAIN * (GUIDE_X - x_value)
    steering = max(-STEER_LIMIT, min(STEER_LIMIT, steering))
    return float(steering), count, float(x_value), angle


def correction_from_lines(image, lines):
    """직선 후보 → (보정값 −5…+5, 인정한 직선 수)"""
    return measure_from_lines(image, lines)[:2]


def lane_measure(image):
    """640×480 BGR 영상 → (보정값, 인정한 직선 수, 차선의 x, 차선의 각)"""
    return measure_from_lines(image, find_lines(image))


def lane_correction(image):
    """640×480 BGR 영상 → (보정값 −5…+5, 인정한 직선 수)"""
    return lane_measure(image)[:2]
