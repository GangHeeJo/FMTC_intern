#!/usr/bin/env python3
# 로스백(.db3) 한 개를 점수로 만든다. 낮을수록 좋다. 사용: python3 tune_score.py <.db3>
# 주행 중(/cmd_out 속도 > 0.05)만 본다: 차선 놓친 시간 %, 조향 포화(|조향| 750 이상) %, 조향 변화량. 오래 달릴수록 보너스.
# 가중치는 임의이고 실차로 검증하지 않았다. 사람이 영상과 같이 확인한다.
import sqlite3, struct, sys
import numpy as np
db = sys.argv[1]
c = sqlite3.connect('file:' + db + '?mode=ro', uri=True)
tp = {n: i for i, n in c.execute('select id,name from topics')}
t0 = c.execute('select min(timestamp) from messages').fetchone()[0]
def series(name, fmt):
    if name not in tp: return np.zeros((0, 2))
    out = []
    for ts, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],)):
        out.append(((ts - t0) / 1e9, fmt(d)))
    return np.array(out, float).reshape(-1, 2)
vx = series('/cmd_out', lambda d: struct.unpack_from('<d', d, 4)[0])
az = series('/cmd_out', lambda d: struct.unpack_from('<d', d, 4 + 40)[0])
ld = series('/lane_detected', lambda d: d[4])
mv = vx[:, 0][vx[:, 1] > 0.05] if len(vx) else np.array([])
if len(mv) < 5:
    print('SCORE 999 (주행 기록 없음)'); sys.exit(0)
a, b = mv.min(), mv.max(); dur = b - a
l = ld[(ld[:, 0] >= a) & (ld[:, 0] <= b)]
lost = 100 * float(np.mean(l[:, 1] == 0)) if len(l) else 100.0
s = az[(az[:, 0] >= a) & (az[:, 0] <= b)][:, 1]
sat = 100 * float(np.mean(np.abs(s) >= 750)) if len(s) else 0.0
jit = float(np.mean(np.abs(np.diff(s)))) / 1000 if len(s) > 1 else 0.0
score = lost + 0.5 * sat + 100 * jit - 2 * dur
print('주행 %.1f초  차선놓침 %.0f%%  조향포화 %.0f%%  조향변화 %.3f' % (dur, lost, sat, jit))
print('SCORE %.1f' % score)
