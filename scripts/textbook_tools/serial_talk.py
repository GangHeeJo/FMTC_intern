#!/usr/bin/env python3
"""serial_talk: ROS 없이 아두이노(S1.ino)와 시리얼로 직접 주고받는다(교재 5장). 첫 구동 점검과 고장 가리기에 쓴다.

    python3 serial_talk.py /dev/arduino_mega --listen 7
    python3 serial_talk.py /dev/arduino_mega --listen 7 --send "TH:200 STN:0" --for 2 --send "TH:0 STN:0" --for 1

--listen 초    : 처음에 아무것도 보내지 않고 받기만 한다(포트를 열면 실제 아두이노 메가는 다시 켜지고 조향 보정을 한다)
--send 줄      : 이 줄을 --every 초마다(기본 0.05 = serial_sender와 같은 20 Hz) 되풀이해 보낸다. 여러 번 줄 수 있다
--for 초       : 바로 앞 --send를 보낼 시간(기본 1)
--after 초     : 다 보낸 뒤 받기만 할 시간(기본 3). 명령을 끊은 뒤 아두이노가 스스로 멈추는 것(통신 끊김 정지)을 본다

화면: '+초 < 줄' 받은 줄, '+초 > 줄' 보낸 줄(되풀이는 처음 한 번과 개수). 시각은 포트를 연 때부터.
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    serial = None


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--listen', type=float, default=0.0)
    ap.add_argument('--every', type=float, default=0.05)
    ap.add_argument('--after', type=float, default=3.0)
    steps = []

    class SendAction(argparse.Action):
        def __call__(self, parser, ns, value, option_string=None):
            steps.append([value, 1.0])

    class ForAction(argparse.Action):
        def __call__(self, parser, ns, value, option_string=None):
            if not steps:
                parser.error('--for는 --send 뒤에 쓴다')
            steps[-1][1] = value

    ap.add_argument('--send', action=SendAction, metavar='줄')
    ap.add_argument('--for', action=ForAction, type=float, metavar='초', dest='for_')
    a = ap.parse_args(argv)
    a.steps = steps
    return a


class Talker:
    def __init__(self, ser):
        self.ser = ser
        self.t0 = time.monotonic()
        self.buf = b''

    def stamp(self):
        return f'+{time.monotonic() - self.t0:6.3f}'

    def poll(self):
        data = self.ser.read(self.ser.in_waiting or 1)
        self.buf += data
        while b'\n' in self.buf:
            raw, self.buf = self.buf.split(b'\n', 1)
            print(f'{self.stamp()} < {raw.decode("ascii", errors="replace").strip()}', flush=True)

    def listen(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll()

    def send_repeat(self, line, seconds, every):
        end = time.monotonic() + seconds
        n = 0
        nxt = time.monotonic()
        while time.monotonic() < end:
            if time.monotonic() >= nxt:
                self.ser.write((line + '\n').encode('ascii'))
                if n == 0:
                    print(f'{self.stamp()} > {line}', flush=True)
                n += 1
                nxt += every
            self.poll()
        if n > 1:
            print(f'{self.stamp()} > ({line} 모두 {n}번)', flush=True)


def main(argv=None):
    a = parse_args(argv)
    if serial is None:
        print('pyserial이 없음: pip install pyserial', file=sys.stderr)
        return 2
    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.01)
    except (serial.SerialException, OSError) as e:
        print(f'포트를 열지 못함: {e}', file=sys.stderr)
        return 1
    t = Talker(ser)
    print(f'{t.stamp()} 열림 {a.port} @ {a.baud}', flush=True)
    try:
        t.listen(a.listen)
        for line, sec in a.steps:
            t.send_repeat(line, sec, a.every)
        t.listen(a.after)
    except KeyboardInterrupt:
        ser.write(b'TH:0 STN:0\n')          # 끝내기 전에 멈춤 한 번
        print(f'{t.stamp()} > TH:0 STN:0 (Ctrl+C)', flush=True)
    finally:
        ser.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
