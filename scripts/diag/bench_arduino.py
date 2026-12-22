#!/usr/bin/env python3
"""bench_arduino: 고장 진단 연습용 시험 아두이노(교재 25장). 가상 시리얼 포트(pty)에서 S1.ino의 통신 부분만 흉내 낸다.

    python3 bench_arduino.py --link /tmp/s1_bench_tty                     # serial_sender의 port를 이 이름으로
    python3 bench_arduino.py --link /tmp/s1_bench_tty --drop-at 20 --down 4   # 20초에 USB가 빠졌다가 4초 뒤 다시 꽂힘
    python3 bench_arduino.py --link /tmp/s1_bench_tty --calib-fail          # 가변저항(A4) 선이 빠진 차

흉내 내는 것(S1.ino 기준): 포트를 열면 BOOT·CALIB 줄, "TH:.. STN:.." 래치, |TH|나 |STN|이 10을 넘는 첫 명령부터
제어 시작, 마지막 명령 뒤 2초가 지나면 끊김 정지, 모르는 줄은 UNKNOWN. 모터·조향은 없다.
1초마다 한 줄씩 상태를 찍는다: 받은 명령 수(= 아두이노 LED가 깜빡인 횟수)와 그중 TH 0(정지 명령)의 수,
마지막 TH·STN, 상태, 그 1초 동안 STN이 달라졌으면 그 범위.
"""
import argparse
import os
import pty
import select
import sys
import time
import tty

CALIB_OK = ('BOOT', 'CALIB:START', 'CALIB end1=799', 'CALIB end2=199', 'CALIB val_min=199', 'CALIB val_max=799',
            'CALIB val_mid=499', 'CALIB mid_reached pot=502', 'CALIB:DONE')
CALIB_BAD = ('BOOT', 'CALIB:START', 'CALIB end1=405', 'CALIB end2=391', 'CALIB:FAILED span too small')
PACKET_TIMEOUT_S = 2.0      # S1.ino PACKET_TIMEOUT_MS


class Port:
    """pty 한 쌍과 그 이름을 가리키는 심볼릭 링크(= /dev/arduino_mega 같은 udev 이름)"""

    def __init__(self, link):
        self.link = link
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        os.set_blocking(self.master, False)
        if os.path.islink(link) or os.path.exists(link):
            os.remove(link)
        os.symlink(os.ttyname(slave), link)
        os.close(slave)          # 아무도 안 열면 master 읽기가 EIO → 누가 열었는지 알 수 있다

    def read(self):
        """(열림 여부, 받은 바이트). 상대가 포트를 닫았거나 아직 안 열었으면 열림 = False"""
        try:
            return True, os.read(self.master, 4096)
        except BlockingIOError:
            return True, b''
        except OSError:
            return False, b''

    def close(self):
        try:
            os.close(self.master)
        except OSError:
            pass
        if os.path.islink(self.link):
            os.remove(self.link)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--link', default='/tmp/s1_bench_tty')
    ap.add_argument('--seconds', type=float, default=60.0, help='이만큼 돌고 끝냄')
    ap.add_argument('--drop-at', type=float, default=-1.0, help='이 시각(초)에 USB가 빠진 것처럼 포트를 없앰')
    ap.add_argument('--down', type=float, default=4.0, help='빠져 있는 시간(초). 다시 꽂히면 새 포트로 BOOT부터')
    ap.add_argument('--calib-fail', action='store_true', help='조향 보정 실패(가변저항 선 빠짐)를 흉내 냄')
    a = ap.parse_args()

    port = Port(a.link)
    print(f'bench arduino on {a.link}', flush=True)
    t0 = time.monotonic()
    buf, booted, boot_at = b'', False, None
    th, stn, activated, last_pkt = 0, 0, False, None
    n_pkt, n_zero, n_unknown, next_report = 0, 0, 0, 1.0
    stn_seen = []
    down_until = None

    def send(line):
        try:
            os.write(port.master, (line + '\r\n').encode())
        except OSError:
            pass

    while True:
        t = time.monotonic() - t0
        if t > a.seconds:
            break
        # ---- USB 빠짐·다시 꽂힘
        if a.drop_at >= 0 and down_until is None and t >= a.drop_at:
            port.close()
            port = None
            down_until = t + a.down
            print(f'{t:5.1f} s  USB 빠짐(포트 없음)', flush=True)
        if port is None:
            if t >= down_until:
                port = Port(a.link)
                buf, booted, boot_at, activated, th, stn, last_pkt = b'', False, None, False, 0, 0, None
                a.drop_at = -1.0
                next_report = int(t) + 1.0
                n_pkt, n_zero, n_unknown, stn_seen = 0, 0, 0, []
                print(f'{t:5.1f} s  USB 다시 꽂힘(새 포트)', flush=True)
            else:
                time.sleep(0.01)
                continue
        # ---- 받기. 포트가 열리는 순간 아두이노는 리셋되어 BOOT와 조향 보정을 한다(serial_sender는 2초 기다림)
        select.select([port.master], [], [], 0.01)
        is_open, data = port.read()
        if is_open and not booted:
            booted, boot_at = True, t + 0.5
            print(f'{t:5.1f} s  포트 열림 → 리셋', flush=True)
        elif not is_open and booted:
            booted, boot_at, activated, th, stn, last_pkt = False, None, False, 0, 0, None
            print(f'{t:5.1f} s  포트 닫힘', flush=True)
        if boot_at is not None and t >= boot_at:
            boot_at = None
            for ln in (CALIB_BAD if a.calib_fail else CALIB_OK):
                send(ln)
        buf += data
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            s = raw.decode(errors='ignore').strip()
            if s.startswith('TH:'):
                try:
                    tp, sp = s.split()
                    th_i, stn_i = int(tp[3:]), int(sp[4:])
                except ValueError:
                    send('UNKNOWN:' + s)
                    n_unknown += 1
                    continue
                n_pkt += 1
                last_pkt = t
                if not activated and (abs(th_i) > 10 or abs(stn_i) > 10):
                    activated = True
                if activated:
                    th, stn = max(-1000, min(1000, th_i)), max(-1000, min(1000, stn_i))
                    n_zero += th == 0
                    stn_seen.append(stn)
            elif s.startswith(('US:', 'CAL:')):
                pass
            elif s:
                send('UNKNOWN:' + s)
                n_unknown += 1
        # ---- 끊김 정지(S1.ino loop)
        timed_out = activated and last_pkt is not None and t - last_pkt > PACKET_TIMEOUT_S
        if timed_out:
            th, stn = 0, 0
        # ---- 1초마다 상태
        if t >= next_report:
            if not activated:
                state = '대기(제어 시작 전)'
            elif timed_out:
                state = '끊김 정지'
            elif th == 0:
                state = '정지 명령'
            else:
                state = '달림'
            if a.calib_fail:
                state += '(조향 보정 실패: 조향 멈춤)'
            rng = f'  (STN {min(stn_seen)}~{max(stn_seen)})' if stn_seen and min(stn_seen) != max(stn_seen) else ''
            print(f'{t:5.1f} s  받은 명령 {n_pkt:3d}개(그중 TH 0: {n_zero:3d})  마지막 TH {th:5d} STN {stn:5d}  {state}'
                  + rng + (f'  UNKNOWN {n_unknown}' if n_unknown else ''), flush=True)
            n_pkt, n_zero, n_unknown = 0, 0, 0
            stn_seen = []
            next_report += 1.0
    if port is not None:
        port.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
