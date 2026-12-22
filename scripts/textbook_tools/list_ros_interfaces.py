#!/usr/bin/env python3
"""list_ros_interfaces: 기준 코드의 노드마다 토픽(발행·구독)과 파라미터(이름·코드 기본값)를 뽑는다(교재 부록 B).

    python3 list_ros_interfaces.py                 # 사람이 읽는 목록
    python3 list_ros_interfaces.py --json out.json # 부록 표를 만들 때 쓰는 json

코드를 실행하지 않고 파이썬 구문 트리(ast)로 읽는다. 토픽 이름이 파라미터로 정해지면 그 파라미터의 기본값을 쓴다.
설정 파일(config/*.yaml)의 값은 --yaml로 함께 읽어 '설정 값' 칸을 채운다.
"""
import argparse
import ast
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
FILES = (
    's1_stack/s1_stack/joy_to_twist.py', 's1_stack/s1_stack/cmd_mux.py', 's1_stack/s1_stack/serial_sender.py',
    's1_stack/s1_stack/decision_auto.py', 's1_stack/s1_stack/key_control.py', 's1_stack/s1_stack/mission_manager.py',
    's1_stack/s1_stack/park_mission.py', 'lane_trace/lane_trace/lane_trace.py', 'obs_evade/obs_evade/obs_evade.py',
    'sign_detect/sign_detect/sign_detect.py',
)


def lit(node, env):
    """식 → 값(문자열·숫자·참거짓·목록). 모르면 그 식의 소스"""
    try:
        return ast.literal_eval(node)
    except Exception:
        pass
    if isinstance(node, ast.Name) and node.id in env:
        return env[node.id]
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        v = lit(node.operand, env)
        if isinstance(v, (int, float)):
            return -v
    return '<' + ast.unparse(node) + '>'


def type_name(node):
    return ast.unparse(node).split('.')[-1]


def module_consts(path):
    tree = ast.parse(open(path, encoding='utf-8').read().replace('\r', ''))
    env = {}
    for st in tree.body:
        if isinstance(st, ast.Assign) and len(st.targets) == 1 and isinstance(st.targets[0], ast.Name):
            try:
                env[st.targets[0].id] = ast.literal_eval(st.value)
            except Exception:
                pass
    return env, tree


def park_params():
    """park_logic.ParkParams 데이터클래스의 (이름, 기본값, 줄) — park_mission이 모두 같은 이름의 파라미터로 받는다"""
    _env, tree = module_consts(os.path.join(ROOT, 's1_stack/s1_stack/park_logic.py'))
    for st in tree.body:
        if isinstance(st, ast.ClassDef) and st.name == 'ParkParams':
            for a in st.body:
                if isinstance(a, ast.AnnAssign) and isinstance(a.target, ast.Name):
                    v = lit(a.value, {}) if a.value is not None else None
                    if isinstance(v, str) and v.startswith('<field('):
                        v = lit(a.value.keywords[0].value.body, {})        # default_factory=lambda: [...]
                    yield a.target.id, v, a.lineno
    return


def imported_consts(tree):
    """from s1_stack.x import NAME 로 가져온 같은 패키지 상수"""
    env = {}
    for st in tree.body:
        if isinstance(st, ast.ImportFrom) and st.module and st.module.startswith('s1_stack.'):
            p = os.path.join(ROOT, 's1_stack', st.module.replace('.', '/') + '.py')
            if os.path.exists(p):
                e, _t = module_consts(p)
                for al in st.names:
                    if al.name in e:
                        env[al.name] = e[al.name]
    return env


def scan(path):
    src = open(path, encoding='utf-8').read().replace('\r', '')
    tree = ast.parse(src)
    env = imported_consts(tree)                # 모듈 상수
    for st in tree.body:
        if isinstance(st, ast.Assign) and len(st.targets) == 1 and isinstance(st.targets[0], ast.Name):
            try:
                env[st.targets[0].id] = ast.literal_eval(st.value)
            except Exception:
                pass
    res = dict(file=os.path.relpath(path, ROOT), node=None, params=[], pubs=[], subs=[])
    for n in ast.walk(tree):                   # for n, v in (('이름', 값), ...): dp(n, v)
        if isinstance(n, ast.For) and isinstance(n.iter, ast.Tuple) and isinstance(n.target, ast.Tuple):
            try:
                pairs = ast.literal_eval(n.iter)
            except Exception:
                continue
            if all(isinstance(p, tuple) and len(p) == 2 and isinstance(p[0], str) for p in pairs):
                for pn, pv in pairs:
                    res['params'].append(dict(name=pn, default=pv, line=n.lineno))
    pvars = {}                                 # self.x = self.get_parameter('p').value 같은 연결은 보지 않고, 파라미터 이름 → 기본값
    for n in ast.walk(tree):
        if not isinstance(n, ast.Call) or not isinstance(n.func, ast.Attribute):
            continue
        f = n.func.attr
        if f == '__init__' and n.args and isinstance(n.args[0], ast.Constant) and isinstance(n.args[0].value, str):
            res['node'] = res['node'] or n.args[0].value
        elif f == 'declare_parameter' and n.args:
            name = lit(n.args[0], env)
            dflt = lit(n.args[1], env) if len(n.args) > 1 else None
            if isinstance(dflt, str) and dflt.startswith('<') and 'self.' in dflt:
                dflt = '= ' + dflt.split('self.')[1].rstrip(')>')       # 다른 파라미터 값을 그대로 씀
            if name == '<f.name>':                                         # park_mission: ParkParams 전부
                for pn, pv, ln in park_params():
                    res['params'].append(dict(name=pn, default=pv, line=ln, src='park_logic.py'))
                continue
            if name == '<n>':                                              # lane_trace: (이름, 값) 묶음을 돌며 선언
                continue
            res['params'].append(dict(name=name, default=dflt, line=n.lineno))
            if isinstance(name, str):
                pvars[name] = dflt
        elif f in ('create_publisher', 'create_subscription') and len(n.args) >= 2:
            topic = n.args[1]
            t = lit(topic, env)
            if isinstance(topic, ast.JoinedStr):                           # f'/us/{n}' — US_NAMES·SENSORS를 돌며
                names = env.get('US_NAMES') or env.get('SENSORS')
                head = ''.join(v.value for v in topic.values if isinstance(v, ast.Constant))
                if names:
                    t = head + '{' + ','.join(names) + '}'
            if isinstance(t, str) and t.startswith('<'):
                # self.get_parameter('x').value 또는 그 값을 담은 변수
                s = ast.unparse(topic)
                for pname, pv in pvars.items():
                    if pname in s and isinstance(pv, str):
                        t = f'{pv} (파라미터 {pname})'
                        break
            item = dict(topic=t, type=type_name(n.args[0]), line=n.lineno)
            (res['pubs'] if f == 'create_publisher' else res['subs']).append(item)
    return res


def show(v):
    """값을 설정 파일에 적는 모양으로(true/false, 1.0과 1을 구별)"""
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, (list, tuple)):
        return '[' + ', '.join(show(x) for x in v) + ']'
    if isinstance(v, str):
        return v[1:-1] if v.startswith('<') else v if v.startswith('= ') else repr(v)
    return repr(v)


def load_yaml(paths):
    import yaml
    out = {}
    for p in paths:
        d = yaml.safe_load(open(p, encoding='utf-8')) or {}
        for node, body in d.items():
            prm = (body or {}).get('ros__parameters', {})
            for k, v in prm.items():
                out.setdefault(node.strip('/'), {}).setdefault(k, []).append((os.path.basename(p), v))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--json', help='결과를 json으로 저장')
    ap.add_argument('--yaml', nargs='*', default=[], help='함께 읽을 설정 파일')
    a = ap.parse_args()
    rows = [scan(os.path.join(ROOT, f)) for f in FILES]
    cfg = load_yaml(a.yaml) if a.yaml else {}
    for r in rows:
        r['config'] = {k: [(f, v, show(v)) for f, v in lst] for k, lst in cfg.get(r['node'], {}).items()}
        for p in r['params']:
            p['default_s'] = show(p['default'])
    if a.json:
        json.dump(rows, open(a.json, 'w', encoding='utf-8'), ensure_ascii=False, indent=1, default=str)
    for r in rows:
        print(f"== {r['node']}  ({r['file']})")
        for k in ('pubs', 'subs'):
            for i in r[k]:
                print(f"  {'발행' if k == 'pubs' else '구독'} {i['topic']}  [{i['type']}]  {i['line']}행")
        for p in r['params']:
            c = r['config'].get(p['name'])
            cs = ', '.join(f'{fn}: {vs}' for fn, _v, vs in (c or []))
            print(f"  파라미터 {p['name']}: {p['default_s']}" + (f"  (설정 {cs})" if c else '') + f"  {p['line']}행")
    return 0


if __name__ == '__main__':
    sys.exit(main())
