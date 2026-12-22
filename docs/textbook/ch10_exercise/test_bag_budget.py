"""10장 코드 만들기 시험: bag_budget이 영상 크기·기록량·남은 시간을 맞게 셈하고 bag 정보를 읽는지 본다.

    python3 -m pytest -q test_bag_budget.py

metadata_b16_*.yaml은 교재 10.6절에서 실제로 기록한 bag 세 개의 metadata.yaml이다.
"""
import os
import shutil
import subprocess
import sys

import pytest

from bag_budget import image_bytes, minutes_left, missing_topics, rate, read_metadata

HERE = os.path.dirname(os.path.abspath(__file__))


def meta_file(name):
    return os.path.join(HERE, f'metadata_{name}.yaml')


def test_image_bytes():
    assert image_bytes(320, 240) == 230400            # 차선 카메라: echo의 data 길이와 같음
    assert image_bytes(640, 480, 'rgb8') == 921600    # 정면 카메라
    assert image_bytes(640, 480, 'bgr8') == 921600
    assert image_bytes(320, 240, 'mono8') == 76800
    assert image_bytes(320, 240, 'yuv422') == 153600


def test_image_bytes_rejects_bad_input():
    with pytest.raises(ValueError):
        image_bytes(320, 240, 'jpeg')
    with pytest.raises(ValueError):
        image_bytes(0, 240)
    with pytest.raises(ValueError):
        image_bytes(320, -1)


def test_rate_sums_streams():
    assert rate([]) == 0
    assert rate([(230400, 30)]) == pytest.approx(6912000)
    assert rate([(230400, 30), (3260, 10), (40, 5.6)]) == pytest.approx(6912000 + 32600 + 224)
    with pytest.raises(ValueError):
        rate([(230400, -30)])
    with pytest.raises(ValueError):
        rate([(-1, 30)])


def test_minutes_left():
    # 빈 공간 26 GB, 차선 영상 6.912 MB/s, 5 GB 남김 → 21e9 / 6.912e6 / 60 ≈ 50.6분
    assert minutes_left(26e9, 6.912e6) == pytest.approx(50.64, abs=0.01)
    assert minutes_left(26e9, 6.912e6, reserve_bytes=0) == pytest.approx(62.69, abs=0.01)
    assert minutes_left(4e9, 6.912e6) == 0.0          # 남겨 둘 5 GB보다 적음
    assert minutes_left(5e9, 6.912e6) == 0.0
    with pytest.raises(ValueError):
        minutes_left(26e9, 0)


def test_read_metadata_lane():
    m = read_metadata(meta_file('b16_lane'))
    assert m['storage'] == 'sqlite3'
    assert m['duration_s'] == pytest.approx(11.650288098)
    assert m['messages'] == 808
    assert m['counts'] == {'/scan': 116, '/joy': 346, '/cam_lane/image_raw': 346}
    assert m['files'] == ['b16_lane_0.db3']


def test_read_metadata_accepts_bag_folder(tmp_path):
    bag = tmp_path / 'b16_ctrl'
    bag.mkdir()
    shutil.copy(meta_file('b16_ctrl'), bag / 'metadata.yaml')
    m = read_metadata(str(bag))
    assert m['messages'] == 718
    assert m['counts']['/joy'] == 344


def test_missing_topics():
    ctrl = read_metadata(meta_file('b16_ctrl'))
    # /cmd_out은 기록하라고 적었지만 발행자가 없어 bag에 아예 없다
    assert missing_topics(ctrl, ['/joy', '/cmd_out', '/scan']) == ['/cmd_out']
    assert missing_topics(ctrl, ['/joy', '/scan']) == []
    allb = read_metadata(meta_file('b16_all'))
    # -a로 기록: /arduino/calib_ok는 들어 있지만 0개(기록 전에 한 번 보내고 끝남)
    assert allb['counts']['/arduino/calib_ok'] == 0
    assert missing_topics(allb, ['/cmd_out', '/arduino/calib_ok', '/joy']) == ['/cmd_out', '/arduino/calib_ok']


def test_size_matches_recorded_bag():
    # 기록한 영상 346장의 data만 더한 값이 bag_events --gaps의 79.7 MB와 맞아야 한다
    m = read_metadata(meta_file('b16_lane'))
    assert m['counts']['/cam_lane/image_raw'] * image_bytes(320, 240) / 1e6 == pytest.approx(79.7, abs=0.05)


def test_command_line():
    r = subprocess.run([sys.executable, os.path.join(HERE, 'bag_budget.py'), 'plan', '--image', '320x240@30',
                        '--free', '26', '--reserve', '5'], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert '6.9 MB/s' in r.stdout and '51분' in r.stdout
    r = subprocess.run([sys.executable, os.path.join(HERE, 'bag_budget.py'), 'check', meta_file('b16_ctrl'),
                        '--want', '/joy', '/cmd_out'], capture_output=True, text=True)
    assert r.returncode == 1 and '/cmd_out' in r.stdout
