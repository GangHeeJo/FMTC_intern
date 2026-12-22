#!/usr/bin/env python3
# 신호등 확인: 앞 카메라(/cam_front/image_raw)로 신호등이 제대로 보이는지(안 잘리는지, 충분히 큰지, 확신도) 판정하고 카메라를 어느 쪽으로 돌릴지 알려 준다.
# 차를 횡단보도 정지선 앞에 놓고 신호등을 켠 채로 실행. 사용: light_check.py [--yaml 설정.yaml] [--once out.png] [--img 사진.jpg(시험용)]
import argparse, glob, os, sys, time
import numpy as np

CLS = {0: '횡단보도', 1: '초록', 2: '빨강', 3: '노랑'}

def judge(boxes, w, h, light_conf=0.6, green_conf=0.5, min_area=2000, margin=6):
    """boxes: [(cls, conf, x1, y1, x2, y2)]. 반환 (상태, 안내문). 상태: OK / CUT / SMALL / LOW / NONE"""
    L = [b for b in boxes if b[0] in (1, 2, 3)]
    if not L:
        return 'NONE', '신호등이 안 보임: 신호등이 켜져 있는지, 카메라가 신호등 쪽을 향하는지 확인'
    c, conf, x1, y1, x2, y2 = max(L, key=lambda b: b[1])
    cut = [t for t, hit in (('위', y1 <= margin), ('아래', y2 >= h - margin), ('왼쪽', x1 <= margin), ('오른쪽', x2 >= w - margin)) if hit]
    if cut:
        d = {'위': '위로', '아래': '아래로', '왼쪽': '왼쪽으로', '오른쪽': '오른쪽으로'}[cut[0]]
        return 'CUT', '신호등이 화면 %s에서 잘림: 카메라를 %s 조금 돌리기' % (cut[0], d)
    need = green_conf if c == 1 else light_conf
    if conf < need:
        return 'LOW', '%s불 확신도 %.2f < %.2f: 카메라 초점·밝기·각도 확인' % (CLS[c], conf, need)
    area = (x2 - x1) * (y2 - y1)
    if area < min_area:
        return 'SMALL', '신호등이 작음(%d < %d): 정지선 앞 위치인지, 카메라가 너무 위/아래를 보는지 확인' % (area, min_area)
    return 'OK', '%s불 정상 인식 (확신도 %.2f, 크기 %d)' % (CLS[c], conf, area)

def recommend(confs, P, floor=0.47, margin=0.05):
    """켜진 신호등을 실제로 감지한 확신도(하위 10%)보다 margin 낮게 기준값을 제안. 꺼진 신호등 오검출(0.21~0.46)을 피하려 floor 아래로는 안 내림."""
    out = {}
    for c, key in ((1, 'green_conf'), (2, 'light_conf'), (3, 'light_conf')):
        v = sorted(confs.get(c, []))
        if len(v) < 5: continue
        new = max(floor, round(v[int(len(v) * 0.1)] - margin, 2))
        if new < P[key]: out[key] = min(out.get(key, P[key]), new)
    return out

def load_params(path):
    p = dict(light_conf=0.6, green_conf=0.5, min_bbox_size=2000)
    try:
        import yaml
        d = yaml.safe_load(open(path, encoding='utf8')).get('sign_detect', {}).get('ros__parameters', {})
        for k in p:
            if k in d: p[k] = float(d[k])
    except Exception: pass
    return p

def find_model():
    H = os.path.expanduser('~')
    for pat in (H + '/s1_ws/install/sign_detect/share/sign_detect/best_0808.pt', H + '/s1_ws/src/*/sign_detect/best_0808.pt', H + '/s1_final/sign_detect/best_0808.pt'):
        g = glob.glob(pat)
        if g: return g[0]
    return None

def detect(model, img):
    r = model(img, verbose=False)[0]
    return [(int(b.cls[0]), float(b.conf[0]), *[float(v) for v in b.xyxy[0]]) for b in r.boxes]

def draw(img, boxes, st, msg):
    import cv2
    out = img.copy()
    for c, conf, x1, y1, x2, y2 in boxes:
        col = (0, 200, 0) if c == 1 else (0, 0, 255) if c == 2 else (0, 200, 255) if c == 3 else (200, 200, 0)
        cv2.rectangle(out, (int(x1), int(y1)), (int(x2), int(y2)), col, 2)
        cv2.putText(out, '%s %.2f' % ({0: 'cross', 1: 'green', 2: 'red', 3: 'yellow'}[c], conf), (int(x1), max(15, int(y1) - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
    cv2.putText(out, st, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 200, 0) if st == 'OK' else (0, 0, 255), 2)
    cv2.putText(out, {'OK': 'light OK', 'NONE': 'no light in view', 'CUT': 'light cut at the frame edge: turn camera toward that side', 'LOW': 'low confidence: check focus / brightness / angle', 'SMALL': 'light too small'}[st], (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return out

def selftest():
    W, H = 640, 480
    assert judge([(2, .9, 300, 100, 340, 180)], W, H)[0] == 'OK'
    assert judge([], W, H)[0] == 'NONE'
    assert judge([(1, .9, 300, 0, 340, 80)], W, H)[0] == 'CUT' and '위' in judge([(1, .9, 300, 0, 340, 80)], W, H)[1]
    assert judge([(1, .9, 600, 100, 640, 180)], W, H)[0] == 'CUT'
    assert judge([(2, .5, 300, 100, 340, 180)], W, H)[0] == 'LOW'
    assert judge([(1, .55, 300, 100, 340, 180)], W, H)[0] == 'OK'          # 초록은 0.5부터
    assert judge([(3, .9, 300, 100, 320, 120)], W, H)[0] == 'SMALL'
    P = {'light_conf': 0.6, 'green_conf': 0.5}
    assert recommend({2: [0.59] * 10}, P) == {'light_conf': 0.54}          # 0.59로 잡히면 0.54로
    assert recommend({2: [0.9] * 10}, P) == {}                               # 충분히 높으면 안 바꿈
    assert recommend({2: [0.5] * 10}, P) == {'light_conf': 0.47}             # 바닥값 0.47
    assert recommend({1: [0.46] * 10}, P) == {'green_conf': 0.47}
    assert recommend({2: [0.59] * 3}, P) == {}                               # 표본 부족
    print('selftest OK')

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--yaml', default=os.path.expanduser('~/s1_final/front_final.yaml'))
    ap.add_argument('--once'); ap.add_argument('--img'); ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest: selftest(); sys.exit(0)
    P = load_params(a.yaml); mp = find_model()
    if not mp: print('[실패] 신호등 모델(best_0808.pt)을 못 찾음: 이 차의 sign_detect 패키지를 확인'); sys.exit(1)
    from ultralytics import YOLO
    import cv2
    model = YOLO(mp)
    def run(img):
        h, w = img.shape[:2]; b = detect(model, img)
        st, msg = judge(b, w, h, P['light_conf'], P['green_conf'], P['min_bbox_size']); return b, st, msg
    if a.img:
        img = cv2.imread(a.img); b, st, msg = run(img); print(st, msg)
        if a.once: cv2.imwrite(a.once, draw(img, b, st, msg))
        sys.exit(0)
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool
    from cv_bridge import CvBridge
    rclpy.init(); n = Node('light_check'); br = CvBridge(); last = {'img': None}
    sd = {'stop': None, 'green': None}      # 실제 sign_detect 노드의 판단(최근 5프레임 중 3 이상)
    n.create_subscription(Bool, '/light_stop', lambda m: sd.update(stop=m.data), 1)
    n.create_subscription(Bool, '/light_green', lambda m: sd.update(green=m.data), 1)
    def real():
        if sd['stop'] is None and sd['green'] is None: return 'sign_detect 응답 없음'
        return '실제 판단: ' + ('정지(빨강/노랑)' if sd['stop'] else '초록' if sd['green'] else '신호 없음')
    n.create_subscription(Image, '/cam_front/image_raw', lambda m: last.update(img=br.imgmsg_to_cv2(m, 'bgr8')), 1)
    gui = bool(os.environ.get('DISPLAY')) and not a.once; hist = []; t0 = time.time(); confs = {}
    def finish(code):
        print()
        for c in (2, 3, 1):
            v = sorted(confs.get(c, []))
            print('%s불: %s' % (CLS[c], '못 봄(기준값 그대로)' if len(v) < 5 else '%d번 감지, 확신도 %.2f~%.2f' % (len(v), v[0], v[-1])))
        for k, v in recommend(confs, P).items(): print('RECOMMEND %s=%.2f' % (k, v))
        sys.exit(code)
    while rclpy.ok() and time.time() - t0 < (20 if a.once else 1e9):
        rclpy.spin_once(n, timeout_sec=0.1)
        if last['img'] is None: continue
        img = last['img']; last['img'] = None
        b, st, msg = run(img); hist = (hist + [st])[-10:]
        stable = max(set(hist), key=hist.count)
        for x in b:
            if x[0] in (1, 2, 3): confs.setdefault(x[0], []).append(x[1])
        print('\r%-6s %s | %s' % (st, msg, real()) + ' ' * 10, end='', flush=True)
        if gui:
            fr = draw(img, b, st, msg); cv2.putText(fr, {'정지(빨강/노랑)': 'sign_detect: STOP', '초록': 'sign_detect: GREEN', '신호 없음': 'sign_detect: no light'}.get(real().replace('실제 판단: ', ''), 'sign_detect: no reply'), (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            cv2.imshow('light_check (q: 닫기)', fr)
            if cv2.waitKey(1) & 0xFF == ord('q'): break
        if a.once: cv2.imwrite(a.once, draw(img, b, st, msg))
    if a.once and not hist: print(); print('NONE 앞 카메라 영상을 못 받음: /cam_front 연결 확인'); sys.exit(1)
    finish(0)
