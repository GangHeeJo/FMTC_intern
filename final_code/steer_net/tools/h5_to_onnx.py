#!/usr/bin/env python3
"""h5_to_onnx: 2024년 race 패키지의 Keras 모델(best_ss.h5)을 ONNX로 옮긴다. TensorFlow가 없어도 된다.

    pip install h5py onnx
    python3 h5_to_onnx.py best_ss.h5 ../model/best_ss.onnx

차량 노트북에서는 실행할 필요가 없다(model/best_ss.onnx가 이미 들어 있다). 모델 파일이 어떻게 만들어졌는지
남기고, 같은 구조의 다른 h5를 받았을 때 다시 만들 수 있게 둔 도구다.

옮기는 방법
- h5 안의 모델 구성(model_config)을 읽어 층을 차례로 ONNX 연산으로 바꾼다. 아는 층(Conv2D 3×3 same, LeakyReLU,
  MaxPooling2D 2×2, BatchNormalization, Flatten, Dropout, Dense)이 아니면 멈춘다.
- Keras는 영상을 [높이, 너비, 채널] 순서로, ONNX의 합성곱은 [채널, 높이, 너비] 순서로 다룬다. 합성곱 가중치의 축을
  바꾸고, Flatten 바로 뒤 Dense의 가중치 행 순서를 바꿔 같은 계산이 되게 한다(그래서 ONNX 안에 축 바꾸기 연산이 없다).
- 입력: [N, 3, 480, 640] float32, BGR, 0~255.  출력: [N, 3] 확률(왼쪽, 가운데, 오른쪽).
"""
import hashlib
import json
import sys

import h5py
import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def convert(src, dst):
    f = h5py.File(src, 'r')
    raw = f.attrs['model_config']
    cfg = json.loads(raw.decode() if isinstance(raw, bytes) else raw)
    layers = cfg['config']['layers']
    weights = f['model_weights']

    # 층이 한 줄로 이어져 있는지 확인(가지가 있으면 이 도구로 옮길 수 없다)
    prev = None
    for layer in layers:
        inbound = layer.get('inbound_nodes', [])
        if inbound and inbound[0][0][0] != prev:
            raise SystemExit(f"층 {layer['name']}의 입력이 바로 앞 층이 아님")
        prev = layer['name']

    def w(layer_name, var):
        return np.array(weights[layer_name][layer_name][var + ':0'], dtype=np.float32)

    nodes, inits = [], []

    def const(name, arr):
        inits.append(numpy_helper.from_array(np.ascontiguousarray(arr), name))
        return name

    cur, k = 'image', 0
    shape = None            # 지금 텐서의 [높이, 너비, 채널]
    flat_shape = None       # Flatten 직전의 [높이, 너비, 채널] — 다음 Dense의 행 순서를 바꾸는 데 씀
    for layer in layers:
        kind, c, name = layer['class_name'], layer['config'], layer['name']
        if kind == 'InputLayer':
            _, h, wd, ch = c['batch_input_shape']
            if (h, wd, ch) != (480, 640, 3):
                raise SystemExit(f'입력 크기가 480×640×3이 아님: {c["batch_input_shape"]}')
            shape = [h, wd, ch]
            continue
        if kind == 'Dropout':
            continue                                        # 추론에서는 아무 일도 하지 않는다
        k += 1
        out = f't{k}'
        if kind == 'Conv2D':
            ok = (c['padding'] == 'same' and c['strides'] == [1, 1] and c['kernel_size'] == [3, 3]
                  and c['use_bias'] and c['data_format'] == 'channels_last' and c['activation'] == 'linear'
                  and c['dilation_rate'] == [1, 1])
            if not ok:
                raise SystemExit(f'{name}: 이 도구가 아는 Conv2D 설정이 아님')
            kernel = w(name, 'kernel').transpose(3, 2, 0, 1)     # [높이,너비,입력,출력] → [출력,입력,높이,너비]
            nodes.append(helper.make_node(
                'Conv', [cur, const(name + '_k', kernel), const(name + '_b', w(name, 'bias'))],
                [out], kernel_shape=[3, 3], pads=[1, 1, 1, 1]))
            shape[2] = c['filters']
        elif kind == 'Activation':
            act = c['activation']
            if not (isinstance(act, dict) and act['class_name'] == 'LeakyReLU'):
                raise SystemExit(f'{name}: LeakyReLU가 아닌 활성 함수 {act}')
            nodes.append(helper.make_node('LeakyRelu', [cur], [out], alpha=float(act['config']['alpha'])))
        elif kind == 'MaxPooling2D':
            if not (c['pool_size'] == [2, 2] and c['strides'] == [2, 2] and c['padding'] == 'valid'):
                raise SystemExit(f'{name}: 이 도구가 아는 MaxPooling2D 설정이 아님')
            nodes.append(helper.make_node('MaxPool', [cur], [out], kernel_shape=[2, 2], strides=[2, 2]))
            shape[0], shape[1] = shape[0] // 2, shape[1] // 2
        elif kind == 'BatchNormalization':
            if c['axis'] not in ([3], 3, -1):
                raise SystemExit(f'{name}: 채널 축이 아닌 BatchNormalization')
            nodes.append(helper.make_node(
                'BatchNormalization',
                [cur, const(name + '_gamma', w(name, 'gamma')), const(name + '_beta', w(name, 'beta')),
                 const(name + '_mean', w(name, 'moving_mean')), const(name + '_var', w(name, 'moving_variance'))],
                [out], epsilon=float(c['epsilon'])))
        elif kind == 'Flatten':
            nodes.append(helper.make_node('Flatten', [cur], [out], axis=1))
            flat_shape = list(shape)
        elif kind == 'Dense':
            if not c['use_bias']:
                raise SystemExit(f'{name}: bias 없는 Dense')
            kernel = w(name, 'kernel')                                   # [입력, 출력]
            if flat_shape is not None:                                   # Flatten 바로 뒤: 행 순서를 [높,너,채] → [채,높,너]
                h, wd, ch = flat_shape
                kernel = kernel.reshape(h, wd, ch, -1).transpose(2, 0, 1, 3).reshape(h * wd * ch, -1)
                flat_shape = None
            gemm_out = out if c['activation'] == 'linear' else out + '_lin'
            # 가중치를 [출력, 입력]으로 뒤집어 넣고 transB=1로 둔다(PyTorch가 내보내는 것과 같은 꼴 — OpenCV 4.5.4의
            # ONNX 읽기는 이 꼴만 제대로 읽는다)
            nodes.append(helper.make_node(
                'Gemm', [cur, const(name + '_k', kernel.T), const(name + '_b', w(name, 'bias'))],
                [gemm_out], transB=1))
            if c['activation'] == 'softmax':
                nodes.append(helper.make_node('Softmax', [gemm_out], [out], axis=1))
            elif c['activation'] != 'linear':
                raise SystemExit(f"{name}: 이 도구가 모르는 Dense 활성 함수 {c['activation']}")
        else:
            raise SystemExit(f'이 도구가 모르는 층: {kind}')
        cur = out

    nodes.append(helper.make_node('Identity', [cur], ['prob']))
    graph = helper.make_graph(
        nodes, 'best_ss',
        [helper.make_tensor_value_info('image', TensorProto.FLOAT, ['N', 3, 480, 640])],
        [helper.make_tensor_value_info('prob', TensorProto.FLOAT, ['N', 3])], inits)
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 11)], producer_name='S1 h5_to_onnx')
    model.ir_version = 7                    # 오래된 onnxruntime·OpenCV도 읽을 수 있는 판
    info = {
        'source_file': 'best_ss.h5 (race package, 2024)',
        'source_sha256': sha256(src),
        'source_keras_version': str(f.attrs.get('keras_version', '')),
        'input': 'N x 3 x 480 x 640 float32, BGR, 0-255 (no normalization)',
        'output': 'N x 3 probabilities: left, middle, right',
    }
    for key, value in info.items():
        prop = model.metadata_props.add()
        prop.key, prop.value = key, value
    onnx.checker.check_model(model)
    onnx.save(model, dst)
    n_weights = sum(int(np.prod(t.dims)) for t in inits)
    print(f'{dst}: 연산 {len(nodes)}개, 가중치 {n_weights:,}개')
    for key, value in info.items():
        print(f'  {key}: {value}')
    print(f'  onnx_sha256: {sha256(dst)}')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    convert(sys.argv[1], sys.argv[2])
