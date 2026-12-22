"""8장 코드 만들기 시험: s1_basics의 launch 파일과 설정 파일.

    cd ~/s1_ws/src/s1_basics
    python3 -m pytest -q test/test_demo_launch.py

앞의 넷은 파일만 본다. 마지막 시험은 빌드한 뒤(source ~/s1_ws/install/setup.bash) 실제로 launch를 켜 보고,
빌드하지 않았으면 건너뛴다(s로 표시).
"""
import ast
import importlib.util
import os
import shutil
import signal
import subprocess
import time
from glob import glob

import pytest
import yaml

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAME = 's1_basics'
LAUNCH = os.path.join(PKG_DIR, 'launch', 'demo.launch.py')
CONFIG = os.path.join(PKG_DIR, 'config', 'demo.yaml')


def data_files():
    """setup.py의 data_files를 패키지 폴더에서 계산한 값(glob 포함)"""
    tree = ast.parse(open(os.path.join(PKG_DIR, 'setup.py'), encoding='utf-8').read())
    env = {'glob': glob, 'os': os}
    here = os.getcwd()
    os.chdir(PKG_DIR)
    try:
        for st in tree.body:
            if isinstance(st, ast.Assign) and isinstance(st.targets[0], ast.Name):
                env[st.targets[0].id] = eval(compile(ast.Expression(st.value), 'setup.py', 'eval'), dict(env))
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'setup':
                for kw in node.keywords:
                    if kw.arg == 'data_files':
                        return {d: sorted(f) for d, f in eval(compile(ast.Expression(kw.value), 'setup.py', 'eval'), dict(env))}
    finally:
        os.chdir(here)
    return {}


def test_files():
    assert os.path.isfile(LAUNCH), 'launch/demo.launch.py 없음'
    assert os.path.isfile(CONFIG), 'config/demo.yaml 없음'


def test_setup_installs_launch_and_config():
    files = data_files()
    assert 'launch/demo.launch.py' in files.get(f'share/{NAME}/launch', []), 'launch 파일을 share/s1_basics/launch에 설치하지 않음'
    assert 'config/demo.yaml' in files.get(f'share/{NAME}/config', []), '설정 파일을 share/s1_basics/config에 설치하지 않음'


def test_config_yaml():
    d = yaml.safe_load(open(CONFIG, encoding='utf-8'))
    for node in ('twist_talker', 'twist_listener'):
        assert node in d, f'{node} 항목 없음(키는 노드 이름)'
        assert 'ros__parameters' in d[node], f'{node} 아래 ros__parameters 없음'
    t, ls = d['twist_talker']['ros__parameters'], d['twist_listener']['ros__parameters']
    assert t.get('topic') and t.get('topic') == ls.get('topic'), '두 노드의 topic이 같아야 함'


def load_ld():
    pytest.importorskip('launch_ros')
    spec = importlib.util.spec_from_file_location('demo_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.generate_launch_description()


def test_launch_description():
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    ents = load_ld().entities
    args = {e.name: ''.join(s.text for s in e.default_value) for e in ents if isinstance(e, DeclareLaunchArgument)}
    assert args == {'speed': '0.5', 'th_scale': '450'}, f'launch 인자: {args}'
    nodes = {(e.node_package, e.node_executable) for e in ents if isinstance(e, Node)}
    assert nodes == {(NAME, 'twist_talker'), (NAME, 'twist_listener')}, f'노드: {nodes}'


def built():
    if not shutil.which('ros2'):
        return False
    r = subprocess.run(['ros2', 'pkg', 'prefix', NAME], capture_output=True, text=True)
    return r.returncode == 0 and os.path.isfile(os.path.join(r.stdout.strip(), 'share', NAME, 'launch', 'demo.launch.py'))


@pytest.mark.skipif(not built(), reason='빌드하지 않았거나 install/setup.bash를 불러오지 않음')
def test_launch_runs_with_arguments():
    p = subprocess.Popen(['ros2', 'launch', NAME, 'demo.launch.py', 'speed:=0.3', 'th_scale:=300'],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    time.sleep(6)
    os.killpg(p.pid, signal.SIGINT)
    try:
        out, _ = p.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        out, _ = p.communicate()
    assert 'sent linear.x=0.30' in out, 'speed 인자가 talker에 가지 않음'
    assert '"TH:90 STN:' in out, 'th_scale 인자가 listener에 가지 않음(0.3 × 300 = 90)'
