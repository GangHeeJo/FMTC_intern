"""model_runner 시험: 이 노트북의 계산 엔진이 원본(Keras 2.12)과 같은 확률을 내는지.

기준값은 TensorFlow 2.12.0 / Keras 2.12.0에서 best_ss.h5에 같은 영상을 넣어 얻었다(2026-12-15).
"""
import os

import numpy as np
import pytest

from steer_net.model_runner import SteerModel
from steer_net.steer_logic import class_from_prob

MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'model', 'best_ss.onnx')
# 단색 영상 → Keras 2.12의 확률(왼쪽, 가운데, 오른쪽)
REFERENCE = {
    0: (0.34592, 0.57555, 0.07853),
    128: (0.36909, 0.54886, 0.08205),
    255: (0.25533, 0.26962, 0.47505),
}


def available_backends():
    names = ['opencv']
    try:
        import onnxruntime  # noqa: F401
        names.insert(0, 'onnxruntime')
    except ImportError:
        pass
    return names


@pytest.mark.parametrize('backend', available_backends())
def test_matches_keras_reference(backend):
    model = SteerModel(MODEL, backend=backend, threads=2)
    assert model.backend == backend
    for value, expect in REFERENCE.items():
        prob = model.predict(np.full((480, 640, 3), value, np.uint8))
        assert prob == pytest.approx(expect, abs=2e-4)
        assert prob.sum() == pytest.approx(1.0, abs=1e-4)
    assert class_from_prob(model.predict(np.full((480, 640, 3), 128, np.uint8))) == 2
    assert class_from_prob(model.predict(np.full((480, 640, 3), 255, np.uint8))) == 3


def test_auto_backend_opens():
    assert SteerModel(MODEL).backend in ('onnxruntime', 'opencv')


def test_rejects_wrong_input():
    model = SteerModel(MODEL)
    with pytest.raises(ValueError):
        model.predict(np.zeros((240, 320, 3), np.uint8))
    with pytest.raises(ValueError):
        model.predict(np.zeros((480, 640, 3), np.float32))


def test_missing_file_and_bad_backend():
    with pytest.raises(FileNotFoundError):
        SteerModel('/no/such/model.onnx')
    with pytest.raises(ValueError):
        SteerModel(MODEL, backend='tensorflow')
