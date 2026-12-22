#!/usr/bin/env python3
"""model_runner: 학습된 조향 모델 파일(best_ss.onnx)을 읽어 영상 한 장의 분류 확률 3개를 내놓는다. ROS와 무관하다.

모델 파일은 2024년 race 패키지의 best_ss.h5(Keras 2.12)를 tools/h5_to_onnx.py로 옮긴 것이다.
    입력  [1, 3, 480, 640] float32, BGR 순서, 0~255 그대로(정규화 없음 — 원 코드가 영상을 그대로 넣었다)
    출력  [1, 3] 확률(왼쪽, 가운데, 오른쪽)

계산 엔진은 둘 중 하나를 쓴다.
    onnxruntime  (pip install onnxruntime)   기본. 빠르다
    opencv       (cv2.dnn, 따로 설치할 것 없음)  onnxruntime이 없을 때
"""
import os

import cv2
import numpy as np

INPUT_SHAPE = (480, 640, 3)
BACKENDS = ('auto', 'onnxruntime', 'opencv')


class SteerModel:
    def __init__(self, path, backend='auto', threads=2):
        if backend not in BACKENDS:
            raise ValueError(f"backend는 {'/'.join(BACKENDS)} 중 하나: {backend}")
        if not os.path.isfile(path):
            raise FileNotFoundError(f'모델 파일이 없음: {path}')
        self.path = path
        self.threads = int(threads)
        self.backend = None
        self._session = None
        self._net = None
        if backend in ('auto', 'onnxruntime'):
            try:
                self._open_onnxruntime()
            except ImportError:
                if backend == 'onnxruntime':
                    raise
        if self.backend is None:
            self._open_opencv()

    def _open_onnxruntime(self):
        import onnxruntime as ort
        options = ort.SessionOptions()
        if self.threads > 0:
            options.intra_op_num_threads = self.threads
        self._session = ort.InferenceSession(self.path, options, providers=['CPUExecutionProvider'])
        self._input_name = self._session.get_inputs()[0].name
        self.backend = 'onnxruntime'

    def _open_opencv(self):
        self._net = cv2.dnn.readNetFromONNX(self.path)
        if self.threads > 0:
            cv2.setNumThreads(self.threads)
        self.backend = 'opencv'

    def predict(self, image):
        """640×480 BGR uint8 영상 → 확률 3개(왼쪽, 가운데, 오른쪽)"""
        if image.shape != INPUT_SHAPE or image.dtype != np.uint8:
            raise ValueError(f'모델 입력은 {INPUT_SHAPE} uint8: {image.shape} {image.dtype}')
        blob = np.ascontiguousarray(image.transpose(2, 0, 1)[None], dtype=np.float32)
        if self.backend == 'onnxruntime':
            out = self._session.run(None, {self._input_name: blob})[0]
        else:
            self._net.setInput(blob)
            out = self._net.forward()
        prob = np.asarray(out, dtype=np.float64).reshape(-1)
        if prob.shape[0] != 3 or not np.all(np.isfinite(prob)):
            raise RuntimeError(f'모델 출력이 확률 3개가 아님: {out}')
        return prob
