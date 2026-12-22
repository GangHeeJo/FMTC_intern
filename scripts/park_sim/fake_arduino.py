#!/usr/bin/env python3
"""fake_arduino: 가상 시리얼 포트(pty)에서 S1.ino처럼 동작하는 가짜 아두이노 + 주차장 시뮬레이터.

실제 ROS 노드(serial_sender, cmd_mux, decision_auto, mission_manager, park_mission)를 그대로 켜고
serial_sender의 port만 이 가짜 포트로 바꾸면, 차 없이 주차 미션 전체를 실시간으로 돌려 볼 수 있다.

  python3 fake_arduino.py --link /tmp/s1_fake_tty --slot 2 --start 0 --dmax 25 --out result.json

펌웨어 흉내: "TH:.. STN:.." 래치, 첫 명령(|TH|·|STN| > 10)부터 제어 시작, 2초 명령 끊김 정지,
조향 히스테리시스(4°/3°), "US:ON"/"US:OFF", 30ms마다 센서 1개(lf, rf, lm, rm, lr, rr) → "US:..." 한 줄,
포트를 열면 BOOT·CALIB 줄을 보냄.
"""
import argparse
import json
import math
import os
import pty
import random
import select
import time
import tty

import park_sim as ps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--link', default='/tmp/s1_fake_tty')
    ap.add_argument('--slot', type=int, default=2)
    ap.add_argument('--start', type=int, default=0)
    ap.add_argument('--dmax', type=float, default=25.0)
    ap.add_argument('--bias', type=float, default=0.0)
    ap.add_argument('--th-scale', type=float, default=450.0)
    ap.add_argument('--park-speed', type=float, default=0.7)
    ap.add_argument('--v', type=float, default=0.15, help='TH = park_speed × th_scale 일 때 실제 속도')
    ap.add_argument('--out', default='fake_result.json')
    ap.add_argument('--t-max', type=float, default=260.0)
    a = ap.parse_args()

    cfg = ps.SimCfg(slot=a.slot, start=a.start, dmax_deg=a.dmax, steer_bias_deg=a.bias, v_true=a.v)
    car = ps.Car()
    rng = random.Random(1)
    p = ps.ParkParams()
    ps.SENSOR_POS.update({'lf': p.us_x_front, 'rf': p.us_x_front, 'lm': p.us_x_mid, 'rm': p.us_x_mid,
                          'lr': p.us_x_rear, 'rr': p.us_x_rear})
    world = ps.World(cfg, car)

    master, slave = pty.openpty()
    tty.setraw(slave)
    name = os.ttyname(slave)
    if os.path.islink(a.link) or os.path.exists(a.link):
        os.remove(a.link)
    os.symlink(name, a.link)
    print(f'fake arduino on {name} -> {a.link}', flush=True)
    os.set_blocking(master, False)

    def send(line):
        try:
            os.write(master, (line + '\r\n').encode())
        except OSError:
            pass

    fx, fy = ps.STARTS[cfg.start]
    x, y, th = fx - car.wheelbase, fy + car.track / 2, 0.0
    v, a_nom, steer_active = 0.0, 0.0, False
    th_cmd, stn_cmd, activated, last_pkt = 0, 0, False, 0.0
    th_seen = {}
    us_on, us_i, us_next, us_vals = False, 0, 0.0, {}
    order = ['lf', 'rf', 'lm', 'rm', 'lr', 'rr']
    names = ['lf', 'lm', 'lr', 'rf', 'rm', 'rr']
    buf = b''
    booted = False
    t0 = time.monotonic()
    last = t0
    traj, still_since, parked_pose = [], None, None
    collided, min_clear, out_cross = False, 9.9, None
    fr = car.length - car.rear_overhang
    us_lines = 0
    while True:
        now = time.monotonic()
        t = now - t0
        if t > a.t_max:
            break
        dt = now - last
        last = now
        # ---- 받기
        r, _, _ = select.select([master], [], [], 0)
        if r:
            try:
                buf += os.read(master, 4096)
                if not booted:
                    booted = True
                    for ln in ('BOOT', 'CALIB:START', 'CALIB end1=799', 'CALIB end2=199', 'CALIB val_min=199',
                               'CALIB val_max=799', 'CALIB val_mid=499', 'CALIB mid_reached pot=502', 'CALIB:DONE'):
                        send(ln)
            except OSError:
                pass
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            s = raw.decode(errors='ignore').strip()
            if s.startswith('US:ON'):
                if not us_on:
                    us_on, us_i, us_next = True, 0, t
            elif s.startswith('US:OFF'):
                us_on = False
            elif s.startswith('TH:'):
                try:
                    tpart, spart = s.split()
                    th_i, stn_i = int(tpart[3:]), int(spart[4:])
                except ValueError:
                    send('UNKNOWN:' + s)
                    continue
                last_pkt = t
                if not activated and (abs(th_i) > 10 or abs(stn_i) > 10):
                    activated = True
                if activated:
                    th_cmd, stn_cmd = max(-1000, min(1000, th_i)), max(-1000, min(1000, stn_i))
                    if th_cmd:
                        th_seen[abs(th_cmd)] = th_seen.get(abs(th_cmd), 0) + 1     # 받은 TH 크기별 횟수(교재 24장)
            elif s:
                send('UNKNOWN:' + s)
        # ---- 펌웨어: 끊김 정지
        if activated and t - last_pkt > 2.0:
            th_cmd, stn_cmd = 0, 0
        # ---- 조향(히스테리시스)
        if activated:
            target = stn_cmd * 30.0 / 1000.0
            err = target - a_nom
            if not steer_active:
                if abs(err) > 4.0:
                    steer_active = True
            elif abs(err) <= 3.0:
                steer_active = False
            if steer_active:
                st = cfg.steer_rate * dt
                a_nom += max(-st, min(st, err))
        delta = math.radians(a_nom * cfg.dmax_deg / 30.0 + cfg.steer_bias_deg)
        # ---- 구동: 속도는 TH에 비례(park_speed × th_scale에서 v)
        v_tgt = th_cmd / (a.park_speed * a.th_scale) * a.v
        v += (v_tgt - v) * min(1.0, dt / cfg.tau)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += v * math.tan(delta) / car.wheelbase * dt
        # ---- 초음파
        if us_on and t >= us_next:
            us_vals[order[us_i]] = world.sense(x, y, th, order[us_i], rng)
            us_i += 1
            us_next += 0.03
            if us_i == 6:
                us_i = 0
                send('US:' + ','.join(str(-1 if us_vals.get(n) is None else int(round(us_vals[n] * 100)))
                                      for n in names))
                us_lines += 1
        # ---- 평가
        body = ps.rect_poly(x, y, th, fr, car.rear_overhang, car.width / 2)
        for poly in world.parked:
            d = ps.poly_dist(body, poly)
            min_clear = min(min_clear, d)
            collided |= d <= 0
        if abs(v) < 0.005 and y < -0.5:
            still_since = still_since or t
            if t - still_since > 2.0 and parked_pose is None:
                corners = body
                cx = ps.SLOT_CX[cfg.slot]
                parked_pose = dict(x=x, y=y, heading=math.degrees(th), lat_err=x - cx,
                                   front_depth=-max(py for _, py in corners[:2]))
        else:
            still_since = None
        fax = x + car.wheelbase * math.cos(th)
        if out_cross is None and fax >= ps.OUT_X:
            out_cross = (t, y + car.wheelbase * math.sin(th))
        if int(t * 10) != int((t - dt) * 10):
            traj.append((round(t, 2), round(x, 3), round(y, 3), round(math.degrees(th), 1), th_cmd, stn_cmd))
        if out_cross and abs(v) < 0.002 and th_cmd == 0 and t - out_cross[0] > 2.0:
            break
        time.sleep(0.004)

    res = dict(th_seen=th_seen, slot=a.slot, start=a.start, dmax=a.dmax, collided=collided, min_clear=min_clear,
               parked=parked_pose, out_cross=out_cross, us_lines=us_lines,
               out_ok=bool(out_cross and ps.OUT_Y[0] <= out_cross[1] <= ps.OUT_Y[1]),
               final=dict(x=x, y=y, heading=math.degrees(th)), traj=traj)
    with open(a.out, 'w') as f:
        json.dump(res, f)
    print('RESULT', json.dumps({k: res[k] for k in ('collided', 'min_clear', 'parked', 'out_cross', 'out_ok', 'us_lines', 'th_seen')}),
          flush=True)
    os.remove(a.link)


if __name__ == '__main__':
    main()
