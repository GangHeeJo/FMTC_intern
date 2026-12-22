import sys,types,struct,sqlite3,importlib.util,re
from unittest.mock import MagicMock
import numpy as np,cv2
for m in ['rclpy','rclpy.node','rcl_interfaces','rcl_interfaces.msg','rclpy.qos','sensor_msgs','sensor_msgs.msg','std_msgs','std_msgs.msg','geometry_msgs','geometry_msgs.msg','cv_bridge']:
    sys.modules[m]=MagicMock()
class Node: pass
sys.modules['rclpy.node'].Node=Node
def load(path,name):
    s=importlib.util.spec_from_file_location(name,path); mod=importlib.util.module_from_spec(s); s.loader.exec_module(mod); return mod
D={'guide_x_v3':289.0,'guide_vp_v3':296.0,'a_rad_v3':0.003,'b_rad_v3':0.004,'open_k_v3':7,'roi_top_v3':40,'roi_bot_v3':320,'y_eval_v3':300,'lane_width_v3':459.0,'vp_y_v3':-137.0,'l_rel_v3':0.6,'l_floor_v3':60,'steer_max_v3':0.4,'sides_v3':'LR','k_min_v3':0.25,'max_thick_v3':45.0,'fit_top_v3':-1,'y_look_v3':-1,'guide_x_v3_l1':-1.0,'guide_vp_v3_l1':-1.0,'ki_v3':0.0,'int_max_v3':0.12,'track_frames_v3':15,'y_look_curve_v3':-1,'int_gate_v3':1.0,'single_k_max_v3':9.0,'min_bottom_v3':-1,'a_rad_curve_v3':-1.0,'h_run_v3':0,'l_min':100,'s_max':255}
def yaml_params(path):
    p=dict(D); on=False
    for ln in open(path,encoding='utf8'):
        if re.match(r'^lane_masking_node:',ln): on=True; continue
        if on and re.match(r'^\S',ln): break
        if on:
            m=re.match(r'^\s+([a-z_0-9]+):\s*([^#\s]+)',ln)
            if m and m.group(1) in p:
                v=m.group(2).strip("'\"")
                try: v=float(v) if '.' in v or 'e' in v else int(v)
                except: pass
                p[m.group(1)]=v
    return p
def frames(db,topic='/cam_lane/image_raw'):
    c=sqlite3.connect('file:'+db+'?mode=ro',uri=True)
    tid=c.execute('select id from topics where name=?',(topic,)).fetchone()[0]
    t0=None
    for ts,d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tid,)):
        if t0 is None: t0=ts
        b=d[4:]; al=lambda x:(x+3)&~3
        o=8; n=struct.unpack_from('<I',b,o)[0]; o=al(o+4+n)
        h,w=struct.unpack_from('<II',b,o); o+=8
        n=struct.unpack_from('<I',b,o)[0]; enc=b[o+4:o+4+n-1].decode(); o=o+4+n
        o+=1; o=al(o); o+=4
        n=struct.unpack_from('<I',b,o)[0]; a=np.frombuffer(b,np.uint8,n,o+4).reshape(h,w,-1)
        if enc=='rgb8': a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
        yield (ts-t0)/1e9,a
def run(mod,p,img):
    if img.shape[1]!=640: img=cv2.resize(img,(640,480),interpolation=cv2.INTER_LINEAR)
    import inspect
    extra={'h_run':int(p['h_run_v3'])} if 'h_run' in inspect.signature(mod.lane_detect_v3).parameters else {}
    ov,mk,st=mod.lane_detect(img,float(p['guide_x_v3']),float(p['guide_vp_v3']),a_rad=float(p['a_rad_v3']),b_rad=float(p['b_rad_v3']),l_min=int(p['l_min']),s_max=int(p['s_max']),open_k=int(p['open_k_v3']),detector=3,roi_top=int(p['roi_top_v3']),roi_bot=int(p['roi_bot_v3']),y_eval=int(p['y_eval_v3']),lane_width=float(p['lane_width_v3']),vp_y=float(p['vp_y_v3']),l_rel=float(p['l_rel_v3']),l_floor=int(p['l_floor_v3']),steer_max=float(p['steer_max_v3']),sides=str(p['sides_v3']),k_min=float(p['k_min_v3']),max_thick=float(p['max_thick_v3']),fit_top=None,y_look=None,track_frames=int(p['track_frames_v3']),y_look_curve=None,single_k_max=9.0,min_bottom=int(p['min_bottom_v3']) if int(p['min_bottom_v3'])>=0 else None,a_rad_curve=float(p['a_rad_curve_v3']) if float(p['a_rad_curve_v3'])>=0 else None,**extra)
    return ov,st

# ---------------------------------------------------------------------------------------------
# 사용: python3 tune_offline.py <lane_trace.py> <기준 yaml> <로스백 .db3> [...더 많은 .db3]
#   로스백의 '주행 중'(/cmd_out 속도 > 0.05) 프레임만 골라, min_bottom_v3 를 바꿔 가며
#   검출기를 오프라인으로 돌리고 점수가 가장 낮은 값을 알려 준다(게인은 대상 아님). 차는 움직이지 않는다.
# 점수 = 차선 못 찾음 % + 0.5 x 조향 포화(|0.29| 이상) % + 100 x 프레임 간 조향 변화(rad). 가중치는 임의이고 실차로 검증하지 않았다.
# 결과는 '추천'이다. 적용 뒤 직선 주행 로스백으로 반드시 확인한다.
def moving(db):
    c = sqlite3.connect('file:' + db + '?mode=ro', uri=True)
    r = c.execute("select id from topics where name='/cmd_out'").fetchone()
    if not r: return None
    t0 = c.execute('select min(timestamp) from messages').fetchone()[0]
    return np.array([(ts - t0) / 1e9 for ts, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (r[0],))
                     if struct.unpack_from('<d', d, 4)[0] > 0.05])

def score_cfg(mod, base, sel):
    sts = []
    for ts, img in sel:
        if hasattr(mod, '_v3_track'): mod._v3_track.clear()
        sts.append(run(mod, base, img)[1])
    n = len(sts); none = sum(s is None for s in sts); v = [s for s in sts if s is not None]
    sat = sum(abs(s) >= 0.29 for s in v)
    jit = float(np.mean(np.abs(np.diff(v)))) if len(v) > 1 else 0.0
    return 100 * none / max(1, n), 100 * sat / max(1, len(v)), jit

if __name__ == '__main__':
    lane_py, yml, *dbs = sys.argv[1:]
    mod = load(lane_py, 'm')
    base0 = yaml_params(yml)
    sel = []
    for db in dbs:
        mv = moving(db)
        if mv is None or len(mv) == 0: print('주행 구간 없음(cmd_out 없음):', db); continue
        sel += [f for f in frames(db) if np.min(np.abs(mv - f[0])) < 0.1][::5]
    print('주행 프레임 %d개' % len(sel))
    if not sel: sys.exit(1)
    rows = []
    for mb in (100, 110, 120, 130, 140, 150):
        for gs in (1.0,):   # 게인은 오프라인으로 못 고른다: 게인을 낮추면 출력이 작아져 '포화'와 '조향 변화'가 저절로 줄어 항상 낮은 게인이 뽑힘(1222 시험에서 확인). 게인은 실주행으로만 본다
            p = dict(base0); p['min_bottom_v3'] = mb
            p['a_rad_v3'] = base0['a_rad_v3'] * gs; p['b_rad_v3'] = base0['b_rad_v3'] * gs
            nn, sa, ji = score_cfg(mod, p, sel)
            rows.append((nn + 0.5 * sa + 100 * ji, mb, gs, nn, sa, ji))
    rows.sort()
    print('점수   min_bottom 게인배율  못찾음%  포화%  조향변화(rad)')
    for r in rows[:8]: print('%5.1f   %3d      x%.2f     %4.0f  %4.0f   %.3f' % r)
    b = rows[0]
    print('\n추천 값: min_bottom_v3: %d, a_rad_v3: %.4f, b_rad_v3: %.4f  (기준 yaml 값 x %.2f)' % (b[1], base0['a_rad_v3'] * b[2], base0['b_rad_v3'] * b[2], b[2]))
