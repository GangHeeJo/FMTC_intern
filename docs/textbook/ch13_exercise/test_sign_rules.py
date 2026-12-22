"""13장 코드 만들기 시험: 같은 폴더의 sign_rules.py를 시험한다."""
from sign_rules import Vote, box_area, frame_flags

RED = 2
GREEN = 1
YELLOW = 3
CROSS = 0
BOX = (249.0, 120.0, 430.0, 190.0)          # 넓이 181 × 70 = 12670


def test_box_area():
    assert box_area(BOX) == 12670.0
    assert box_area((10.0, 10.0, 10.0, 50.0)) == 0.0


def test_light_threshold():
    assert frame_flags([(RED, 0.90, BOX)]) == (False, True, False)
    assert frame_flags([(YELLOW, 0.61, BOX)]) == (False, True, False)
    assert frame_flags([(RED, 0.60, BOX)]) == (False, False, False)          # '보다 커야' 함
    assert frame_flags([(GREEN, 0.83, BOX)]) == (False, False, True)


def test_two_classes_on_one_light():
    boxes = [(GREEN, 0.72, BOX), (RED, 0.33, BOX)]
    assert frame_flags(boxes) == (False, False, True)                        # 경기 설정 0.6
    assert frame_flags(boxes, light_conf=0.3) == (False, True, True)         # 예전 기본값 0.3


def test_min_size():
    small = (300.0, 130.0, 340.0, 170.0)                                     # 1600
    assert frame_flags([(RED, 0.95, small)]) == (False, False, False)
    assert frame_flags([(RED, 0.95, small)], min_bbox=1600) == (False, True, False)   # 같으면 통과
    assert frame_flags([(RED, 0.95, BOX)], min_bbox=15500) == (False, False, False)


def test_crosswalk():
    mid = (200.0, 300.0, 440.0, 400.0)
    edge = (0.0, 300.0, 120.0, 400.0)                                        # 가운데 x 60 < 64
    assert frame_flags([(CROSS, 0.7, mid)]) == (True, False, False)
    assert frame_flags([(CROSS, 0.7, edge)]) == (False, False, False)
    assert frame_flags([(CROSS, 0.5, mid)]) == (False, False, False)
    assert frame_flags([(CROSS, 0.7, mid)], light_conf=0.9) == (True, False, False)   # 횡단보도 기준은 0.5 고정


def test_vote():
    v = Vote(n=5, k=3)
    seq = [True, True, False, True, False, False, True, False, False, False]
    out = [v.update(x) for x in seq]
    assert out == [False, False, False, True, True, False, False, False, False, False]
    v2 = Vote()
    assert [v2.update(True) for _ in range(3)] == [False, False, True]
