#!/usr/bin/env python3
"""serial_protocol: 아두이노(S1.ino)와 주고받는 텍스트 한 줄을 만들고 읽는 함수 모음(ROS와 상관없음).

노트북 → 아두이노
  "TH:<-1000..1000> STN:<-1000..1000>"   구동·조향
  "CAL:START"                            조향 보정 다시 하기
  "US:ON" / "US:OFF"                     초음파 측정 시작/정지
아두이노 → 노트북
  "US:<lf>,<lm>,<lr>,<rf>,<rm>,<rr>"     초음파 거리(cm), -1 = 반사파 없음
  "BOOT", "CALIB:START", "CALIB ...", "CALIB:DONE", "CALIB:FAILED ...", "UNKNOWN:..."
"""

US_NAMES = ('lf', 'lm', 'lr', 'rf', 'rm', 'rr')   # S1.ino가 보내는 순서


def format_th_stn(th, stn):
    return f"TH:{int(th)} STN:{int(stn)}\n"


def format_us(enable):
    return "US:ON\n" if enable else "US:OFF\n"


def parse_us_line(line):
    """"US:30,45,-1,99,149,12" → {'lf': 0.30, ..., 'lr': None, ...} (m). 형식이 틀리면 None"""
    line = line.strip()
    if not line.startswith('US:') or line.startswith('US:O'):
        return None
    parts = line[3:].split(',')
    if len(parts) != len(US_NAMES):
        return None
    out = {}
    for name, p in zip(US_NAMES, parts):
        try:
            cm = int(p)
        except ValueError:
            return None
        out[name] = None if cm <= 0 else cm / 100.0
    return out


def classify_line(line):
    """받은 줄의 종류: 'us' | 'calib_done' | 'calib_failed' | 'calib' | 'boot' | 'unknown' | 'other'"""
    s = line.strip()
    if s.startswith('US:'):
        return 'us'
    if s.startswith('CALIB:DONE'):
        return 'calib_done'
    if s.startswith('CALIB:FAILED'):
        return 'calib_failed'
    if s.startswith('CALIB'):
        return 'calib'
    if s == 'BOOT':
        return 'boot'
    if s.startswith('UNKNOWN:'):
        return 'unknown'
    return 'other'


class LineBuffer:
    """시리얼에서 조각조각 들어오는 바이트를 줄 단위로 잘라 준다"""

    def __init__(self, max_len=200):
        self.buf = b''
        self.max_len = max_len

    def feed(self, data: bytes):
        self.buf += data
        lines = []
        while b'\n' in self.buf:
            raw, self.buf = self.buf.split(b'\n', 1)
            lines.append(raw.decode('ascii', errors='replace').strip('\r'))
        if len(self.buf) > self.max_len:      # 줄바꿈 없이 너무 길면 버림(잡음)
            self.buf = b''
        return lines
