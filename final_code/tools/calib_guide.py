#!/usr/bin/env python3
# 카메라 보정(위아래+좌우): 차를 직선 차로 "정확히 가운데, 정면"에 세우고 실행하면 그 자리에서 검출기가 보는 차로 중앙(x)과 소실점(x)을
# 기준값(guide_x_v3, guide_vp_v3)으로 yaml에 써 준다. 카메라가 기준과 달라도 조향이 한쪽으로 치우치지 않게 하는 값.
# (측정은 주행 때와 같은 설정으로 해서, 이 자리에서 조향이 0이 되게 하는 값을 구함)
# 사용: PYTHONPATH=~/s1_final/lane_trace python3 calib_guide.py <yaml> [출력yaml]     (테스트: --img a.png b.png ... 로 사진 지정)
import sys, re, time, inspect, numpy as np, cv2, yaml
# 검출기 코드는 건드리지 않고, 읽어 들일 때만 지표 2줄(소실점 높이, 차로 폭)을 끼워 넣음
import importlib.util, types
_o = importlib.util.find_spec('lane_trace.lane_trace').origin
_src = open(_o, encoding='utf8').read()
_k = "'sides': ''.join(sorted(fits)), 'l_min': l_min})"
assert _k in _src, '검출기 코드가 예상과 다름'
_src = _src.replace(_k, _k + "\n    if 'L' in fits and 'R' in fits:\n        last_metrics['y_vp'] = float(y_vp); last_metrics['width'] = float(at(fits['R'], y_eval) - at(fits['L'], y_eval))", 1)
mod = types.ModuleType('lane_trace_calib'); mod.__file__ = _o; exec(compile(_src, _o, 'exec'), mod.__dict__)

args = sys.argv[1:]; imgs = []
if '--img' in args:
    i = args.index('--img'); imgs = [cv2.imread(f) for f in args[i+1:]]; args = args[:i]
src = args[0]; dst = args[1] if len(args) > 1 else src
P = yaml.safe_load(open(src, encoding='utf8'))
def find(d):
    for k, v in d.items():
        if k == 'ros__parameters' and 'guide_x_v3' in v: return v
        if isinstance(v, dict):
            r = find(v)
            if r: return r
p = dict({'guide_x_v3':289.0,'guide_vp_v3':296.0,'a_rad_v3':0.003,'b_rad_v3':0.004,'open_k_v3':7,'roi_top_v3':40,'roi_bot_v3':320,'y_eval_v3':300,'lane_width_v3':459.0,'vp_y_v3':-137.0,'l_rel_v3':0.6,'l_floor_v3':60,'steer_max_v3':0.4,'sides_v3':'LR','k_min_v3':0.25,'max_thick_v3':45.0,'track_frames_v3':15,'min_bottom_v3':-1,'a_rad_curve_v3':-1.0,'h_run_v3':0,'l_min':100,'s_max':255}); p.update(find(P)); P0 = dict(p)   # 빠진 값은 lane_trace 기본값

def measure(img, sides=None):
    if img.shape[1] != 640: img = cv2.resize(img, (640, 480))
    mod.last_metrics.clear()
    mod.lane_detect(img, float(p['guide_x_v3']), float(p['guide_vp_v3']), a_rad=float(p['a_rad_v3']), b_rad=float(p['b_rad_v3']), l_min=int(p['l_min']), s_max=int(p['s_max']), open_k=int(p['open_k_v3']), detector=3, roi_top=int(p['roi_top_v3']), roi_bot=int(p['roi_bot_v3']), y_eval=int(p['y_eval_v3']), lane_width=float(p['lane_width_v3']), vp_y=float(p['vp_y_v3']), l_rel=float(p['l_rel_v3']), l_floor=int(p['l_floor_v3']), steer_max=float(p['steer_max_v3']), sides=sides or str(p['sides_v3']), k_min=float(p['k_min_v3']), max_thick=float(p['max_thick_v3']), fit_top=None, y_look=None, track_frames=int(p['track_frames_v3']), y_look_curve=None, single_k_max=9.0, min_bottom=int(p['min_bottom_v3']) if int(p['min_bottom_v3']) >= 0 else None, a_rad_curve=float(p['a_rad_curve_v3']) if float(p['a_rad_curve_v3']) >= 0 else None, **({'h_run': int(p['h_run_v3'])} if 'h_run' in inspect.signature(mod.lane_detect_v3).parameters else {}))
    m = mod.last_metrics
    return dict(m) if m.get('sides') else None

if not imgs:
    import rclpy
    from sensor_msgs.msg import Image
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(); n = rclpy.create_node('calib_guide'); got = []
    def cb(m):
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3); got.append(cv2.cvtColor(a, cv2.COLOR_RGB2BGR))
    n.create_subscription(Image, '/cam_lane/image_raw', cb, qos_profile_sensor_data)
    t0 = time.time()
    while len(got) < 40 and time.time() - t0 < 20: rclpy.spin_once(n, timeout_sec=0.1)
    imgs = got
# 1) 위아래(카메라 높이·기울기): 양쪽 선이 보이는 프레임에서 소실점 높이(vp_y_v3)와 차로 폭(lane_width_v3)을 잼
G = [m for m in (measure(i, 'LR') for i in imgs) if m and 'width' in m]
upd = {}
if len(G) >= 5:
    w, vy = float(np.median([m['width'] for m in G])), float(np.median([m['y_vp'] for m in G]))
    print('위아래 보정: 양쪽 선 %d프레임, 차로 폭 %.0f (기존 %s), 소실점 높이 %.0f (기존 %s)' % (len(G), w, p['lane_width_v3'], vy, p['vp_y_v3']))
    if not (250 < w < 700 and -400 < vy < -20): print('  값이 비정상이라 위아래는 안 바꿈')
    elif abs(w - float(p['lane_width_v3'])) / float(p['lane_width_v3']) < 0.10: print('  차로 폭 차이 10% 미만: 측정 오차 범위라 위아래는 안 바꿈')
    else: upd = {'lane_width_v3': w, 'vp_y_v3': vy}; p.update(upd)
else: print('위아래 보정: 양쪽 선이 보인 프레임 %d개(5개 필요) -> 위아래는 안 바꿈 (왼쪽 점선 틈이면 차를 조금 앞뒤로 옮겨 다시)' % len(G))
# 2) 좌우: 위 값을 반영한 주행 설정 그대로 재서, 이 자리에서 조향이 0이 되는 guide_x_v3 / guide_vp_v3
M = [(m['x_value'], m['x_vp']) for m in (measure(i) for i in imgs) if m]
print('차선이 검출된 프레임 %d / %d' % (len(M), len(imgs)))
if len(M) < 5: sys.exit('차선이 안 보임: 차를 직선 차로 가운데에 세우고 다시. yaml 안 바꿈')
xs = np.array(M); gx, gv = float(np.median(xs[:, 0])), float(np.median(xs[:, 1]))
print('차로 중앙 x = %.0f (표준편차 %.1f), 소실점 x = %.0f (표준편차 %.1f)  | 기존 guide_x %s, guide_vp %s' % (gx, xs[:, 0].std(), gv, xs[:, 1].std(), P0['guide_x_v3'], P0['guide_vp_v3']))
if xs[:, 0].std() > 15: sys.exit('프레임마다 값이 흔들림(표준편차>15): 차를 고정하고 다시. yaml 안 바꿈')
upd.update({'guide_x_v3': gx, 'guide_vp_v3': gv})
t = open(src, encoding='utf8').read()
for k, v in upd.items(): t = re.sub(r'(?m)^(\s*%s:\s*)[-0-9.]+' % k, r'\g<1>%.4g' % v if k.startswith('lane') or k == 'vp_y_v3' else r'\g<1>%.0f' % v, t)
open(dst, 'w', encoding='utf8').write(t); print('[OK] 저장:', dst, {k: round(v, 1) for k, v in upd.items()})
