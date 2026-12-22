from s1_stack.serial_protocol import LineBuffer, classify_line, format_th_stn, format_us, parse_us_line


def test_parse_us_line():
    v = parse_us_line('US:30,45,-1,99,149,12')
    assert v == {'lf': 0.30, 'lm': 0.45, 'lr': None, 'rf': 0.99, 'rm': 1.49, 'rr': 0.12}


def test_parse_us_line_bad():
    assert parse_us_line('US:1,2,3') is None
    assert parse_us_line('US:a,2,3,4,5,6') is None
    assert parse_us_line('US:ON') is None
    assert parse_us_line('TH:0 STN:0') is None


def test_classify():
    assert classify_line('US:1,2,3,4,5,6') == 'us'
    assert classify_line('CALIB:DONE') == 'calib_done'
    assert classify_line('CALIB:FAILED span too small') == 'calib_failed'
    assert classify_line('CALIB val_min=199') == 'calib'
    assert classify_line('BOOT') == 'boot'
    assert classify_line('UNKNOWN:xx') == 'unknown'


def test_format():
    assert format_th_stn(300, -1000) == 'TH:300 STN:-1000\n'
    assert format_us(True) == 'US:ON\n' and format_us(False) == 'US:OFF\n'


def test_line_buffer_split():
    b = LineBuffer()
    assert b.feed(b'US:1,2,3,4') == []
    assert b.feed(b',5,6\r\nBO') == ['US:1,2,3,4,5,6']
    assert b.feed(b'OT\n') == ['BOOT']
