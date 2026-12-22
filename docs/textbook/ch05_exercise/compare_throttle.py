"""compare_throttle: 펌웨어의 TH → PWM 계산을 파이썬으로 옮기는 네 방법이 펌웨어 표와 몇 곳 다른지 센다(교재 5장 실험).

    python3 compare_throttle.py            # 같은 폴더의 fw_throttle.csv(2,201가지)와 대조
"""
import csv
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def f32(x):
    return struct.unpack('f', struct.pack('f', x))[0]


WAYS = {
    '① float64, int(x + 0.5)': lambda m: int(m / 1000 * 180 * 1.0 + 0.5),
    '② float64, round(x)': lambda m: round(m / 1000 * 180),
    '③ float64, int(x) (잘라 버림)': lambda m: int(m / 1000 * 180),
    '④ float32 흉내, int(x + 0.5)': lambda m: int(f32(f32(f32(f32(m) / f32(1000)) * f32(180)) + f32(0.5))),
}


def main(path):
    table = [(int(r['th']), int(r['pwm'])) for r in csv.DictReader(open(path, encoding='utf-8'))]
    for name, fn in WAYS.items():
        bad = []
        for th, want in table:
            mag = abs(max(-1000, min(1000, th)))
            got = 0 if mag == 0 else max(0, min(180, fn(mag)))
            if got != want:
                bad.append(abs(th))
        ex = sorted(set(bad))[:6]
        print(f'{name}: {len(bad)}곳 다름' + (f' (|TH| 예: {", ".join(map(str, ex))})' if bad else ''))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'fw_throttle.csv'))
