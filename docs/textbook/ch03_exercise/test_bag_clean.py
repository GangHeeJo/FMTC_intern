"""3장 코드 만들기 시험: bag_clean.sh가 오래된 bag부터 지우고, 지우면 안 되는 것은 남기는지 본다.

    cd ~/s1_ws/src/S1/docs/textbook/ch03_exercise      # 여기에 bag_clean.sh를 만든다
    python3 -m pytest -q test_bag_clean.py

진짜 디스크를 채우지 않도록, 시험은 BAG_CLEAN_FREE_BYTES로 '지금 빈 공간'을 정해 주고
bag 안의 파일은 크기만 큰 빈 파일(sparse)로 만든다. 1 GB = 10^9 바이트.
"""
import os
import subprocess
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.environ.get('BAG_CLEAN', os.path.join(HERE, 'bag_clean.sh'))
G = 1_000_000_000


def make_bag(root, name, size, age_h, meta=True):
    """root 아래에 bag 폴더 하나: metadata.yaml + size 바이트짜리 .db3, 수정 시각은 age_h시간 전"""
    d = root / name
    d.mkdir()
    if meta:
        (d / 'metadata.yaml').write_text('rosbag2_bagfile_information:\n  version: 5\n')
    with open(d / f'{name}_0.db3', 'wb') as f:
        f.truncate(size - (len('rosbag2_bagfile_information:\n  version: 5\n') if meta else 0))
    t = time.time() - age_h * 3600
    for p in list(d.iterdir()) + [d]:
        os.utime(p, (t, t))
    return d


def run(args, free=None):
    env = dict(os.environ)
    if free is not None:
        env['BAG_CLEAN_FREE_BYTES'] = str(int(free))
    r = subprocess.run(['bash', SCRIPT] + args, capture_output=True, text=True, env=env)
    return r.returncode, r.stdout.strip().splitlines(), r.stderr


@pytest.fixture
def bags(tmp_path):
    make_bag(tmp_path, 'b1', int(1.5 * G), 40)
    make_bag(tmp_path, 'b2', 1 * G, 30)
    make_bag(tmp_path, 'b3', 2 * G, 20)
    make_bag(tmp_path, 'b4', 3 * G, 1)
    return tmp_path


def names(root):
    return sorted(p.name for p in root.iterdir())


def test_enough_space_deletes_nothing(bags):
    rc, out, _ = run([str(bags)], free=10 * G)
    assert rc == 0
    assert out == ['빈 공간 10 GB (기준 5 GB)']
    assert names(bags) == ['b1', 'b2', 'b3', 'b4']


def test_oldest_first_until_enough(bags):
    rc, out, _ = run([str(bags)], free=3 * G)
    assert rc == 0
    assert out == ['지움 b1 1500 MB', '지움 b2 1000 MB', '빈 공간 5 GB (기준 5 GB)']
    assert names(bags) == ['b3', 'b4']


def test_newest_bag_is_never_deleted(bags):
    rc, out, _ = run([str(bags)], free=0)
    assert rc == 1                                   # 다 지워도 4.5 GB < 5 GB
    assert names(bags) == ['b4']
    assert out[-1] == '빈 공간 4 GB (기준 5 GB)'


def test_dry_run_deletes_nothing(bags):
    rc, out, _ = run(['-n', str(bags)], free=3 * G)
    assert rc == 0
    assert out == ['지울 것 b1 1500 MB', '지울 것 b2 1000 MB', '빈 공간 5 GB (기준 5 GB)']
    assert names(bags) == ['b1', 'b2', 'b3', 'b4']


def test_keep_option(bags):
    rc, out, _ = run(['-k', '1', str(bags)], free=0.5 * G)
    assert rc == 0
    assert out == ['지움 b1 1500 MB', '빈 공간 2 GB (기준 1 GB)']


def test_only_bag_folders_are_touched(tmp_path):
    make_bag(tmp_path, 'notes', 2 * G, 100, meta=False)       # metadata.yaml이 없는 폴더
    (tmp_path / 'readme.txt').write_text('지우면 안 됨')
    make_bag(tmp_path, 'old', 1 * G, 50)
    make_bag(tmp_path, 'new', 1 * G, 1)
    rc, out, _ = run([str(tmp_path)], free=0)
    assert rc == 1
    assert names(tmp_path) == ['new', 'notes', 'readme.txt']


def test_order_is_by_time_not_name(tmp_path):
    make_bag(tmp_path, 'z_old', 1 * G, 50)
    make_bag(tmp_path, 'a_mid', 1 * G, 10)
    make_bag(tmp_path, 'm_new', 1 * G, 1)
    rc, out, _ = run(['-k', '1', str(tmp_path)], free=0.2 * G)
    assert out[0] == '지움 z_old 1000 MB'
    assert names(tmp_path) == ['a_mid', 'm_new']


def test_names_with_spaces(tmp_path):
    make_bag(tmp_path, 'run 1', 1 * G, 50)
    make_bag(tmp_path, 'run 2', 1 * G, 1)
    rc, out, _ = run(['-k', '1', str(tmp_path)], free=0.5 * G)
    assert rc == 0 and out[0] == '지움 run 1 1000 MB'
    assert names(tmp_path) == ['run 2']


def test_bad_input(tmp_path):
    rc, _, err = run([str(tmp_path / '없음')], free=0)
    assert rc == 2 and err
    rc, _, err = run(['-k', '다섯', str(tmp_path)], free=0)
    assert rc == 2 and err


def test_stops_exactly_at_limit(bags):
    rc, out, _ = run([str(bags)], free=3.5 * G)        # b1을 지우면 정확히 5 GB
    assert rc == 0
    assert out == ['지움 b1 1500 MB', '빈 공간 5 GB (기준 5 GB)']
