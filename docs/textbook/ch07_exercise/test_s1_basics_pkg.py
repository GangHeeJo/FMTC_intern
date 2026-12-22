"""7장 코드 만들기 시험: s1_basics 패키지가 colcon·ros2 run이 찾을 수 있는 모양인지 본다.

    cd ~/s1_ws/src/s1_basics
    python3 -m pytest -q test/test_s1_basics_pkg.py

빌드하지 않고 파일만 읽는다(ROS 없이 돌아간다). 빌드와 실행 확인은 본문의 명령으로 한다.
"""
import ast
import configparser
import os
import xml.etree.ElementTree as ET
from glob import glob

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAME = 's1_basics'
NODES = {'twist_talker', 'twist_listener'}


def path(*p):
    return os.path.join(PKG_DIR, *p)


def setup_kwargs():
    """setup.py의 setup(...)에 넘긴 값들. package_name 같은 변수는 파일 안의 대입으로 푼다."""
    tree = ast.parse(open(path('setup.py'), encoding='utf-8').read())
    env = {'os': os, 'glob': glob}
    here = os.getcwd()
    os.chdir(PKG_DIR)          # glob('launch/*.py')처럼 패키지 폴더 기준 경로를 풀기 위해
    try:
        return _setup_kwargs(tree, env)
    finally:
        os.chdir(here)


def _setup_kwargs(tree, env):
    for st in tree.body:
        if isinstance(st, ast.Assign) and len(st.targets) == 1 and isinstance(st.targets[0], ast.Name):
            try:
                env[st.targets[0].id] = eval(compile(ast.Expression(st.value), 'setup.py', 'eval'), {}, dict(env))
            except Exception:
                pass
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'setup':
            out = {}
            for kw in node.keywords:
                try:
                    out[kw.arg] = eval(compile(ast.Expression(kw.value), 'setup.py', 'eval'), {}, dict(env))
                except Exception:
                    out[kw.arg] = None          # find_packages(...)처럼 여기서 풀지 않는 값
            return out
    raise AssertionError('setup.py에 setup(...) 호출이 없다')


def test_layout():
    for p in ('package.xml', 'setup.py', 'setup.cfg', os.path.join('resource', NAME), os.path.join(NAME, '__init__.py')):
        assert os.path.isfile(path(p)), f'{p} 없음'
    assert os.path.basename(PKG_DIR) == NAME, '폴더 이름과 패키지 이름이 다르다'


def test_package_xml():
    root = ET.parse(path('package.xml')).getroot()
    assert root.tag == 'package' and root.get('format') == '3'
    assert root.findtext('name') == NAME
    assert root.findtext('export/build_type') == 'ament_python'
    deps = {e.text for e in root if e.tag in ('depend', 'exec_depend')}
    assert {'rclpy', 'geometry_msgs'} <= deps, f'실행에 필요한 의존성 빠짐: {deps}'


def test_setup_py():
    kw = setup_kwargs()
    assert kw.get('name') == NAME
    files = {d: list(f) for d, f in (kw.get('data_files') or [])}
    assert files.get('share/ament_index/resource_index/packages') == ['resource/' + NAME], '패키지 표식 파일을 설치하지 않음'
    assert 'package.xml' in files.get('share/' + NAME, []), 'package.xml을 설치하지 않음'
    root = ET.parse(path('package.xml')).getroot()
    assert kw.get('version') == root.findtext('version'), 'setup.py와 package.xml의 version이 다르다'


def test_entry_points():
    scripts = (setup_kwargs().get('entry_points') or {}).get('console_scripts', [])
    found = {}
    for s in scripts:
        exe, target = (x.strip() for x in s.split('='))
        found[exe] = target
    assert set(found) == NODES, f'실행 파일 이름: {sorted(found)}'
    for exe, target in found.items():
        mod, func = target.split(':')
        assert mod == f'{NAME}.{exe}', f'{exe} → {mod}'
        src = path(*mod.split('.')) + '.py'
        assert os.path.isfile(src), f'{src} 없음'
        funcs = {n.name for n in ast.parse(open(src, encoding='utf-8').read()).body if isinstance(n, ast.FunctionDef)}
        assert func in funcs, f'{src}에 {func}() 없음'


def test_setup_cfg():
    cfg = configparser.ConfigParser()
    assert cfg.read(path('setup.cfg'))
    assert cfg.get('develop', 'script_dir') == f'$base/lib/{NAME}'
    assert cfg.get('install', 'install_scripts') == f'$base/lib/{NAME}'
