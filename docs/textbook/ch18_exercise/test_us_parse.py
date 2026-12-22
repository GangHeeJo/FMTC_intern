"""18장 코드 만들기 시험: 같은 폴더의 us_parse.py를 시험한다."""
from us_parse import LineBuffer, parse_us_line


def test_order_and_unit():
    v = parse_us_line('US:30,45,120,99,149,12')
    assert v == {'lf': 0.30, 'lm': 0.45, 'lr': 1.20, 'rf': 0.99, 'rm': 1.49, 'rr': 0.12}


def test_no_echo():
    v = parse_us_line('US:-1,45,-1,0,149,-1')
    assert v['lf'] is None and v['lr'] is None and v['rf'] is None and v['rr'] is None
    assert v['lm'] == 0.45 and v['rm'] == 1.49


def test_line_end_and_spaces():
    assert parse_us_line('US:30,45,-1,99,149,12\r\n') == parse_us_line('  US:30,45,-1,99,149,12')
    assert parse_us_line('US:30,45,-1,99,149,12\r\n')['rr'] == 0.12


def test_bad_lines():
    for s in ('US:ON', 'US:OFF', 'US:1,2,3,4,5', 'US:1,2,3,4,5,6,7', 'US:1,2,x,4,5,6',
              'US:1,2,,4,5,6', 'TH:300 STN:0', 'CALIB:DONE', ''):
        assert parse_us_line(s) is None, s


def test_buffer_split_and_join():
    b = LineBuffer()
    assert b.feed(b'US:30,45,-1,') == []
    assert b.feed(b'99,149,12\r\nCALIB:DO') == ['US:30,45,-1,99,149,12']
    assert b.feed(b'NE\r\nBOOT\r\n') == ['CALIB:DONE', 'BOOT']


def test_buffer_drops_garbage():
    b = LineBuffer(max_len=200)
    assert b.feed(b'\xff' * 250) == []
    assert b.feed(b'US:1,2,3,4,5,6\r\n') == ['US:1,2,3,4,5,6']
