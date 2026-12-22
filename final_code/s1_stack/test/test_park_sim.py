"""시뮬레이터로 대표 조합을 돌려 주차·출차가 끝까지 되는지 확인(전체 조합은 scripts/park_sim/park_sim.py sweep)"""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'scripts', 'park_sim'))
park_sim = pytest.importorskip('park_sim')


@pytest.mark.parametrize('dmax,slot,start', [(20, 1, 0), (25, 2, 3), (30, 1, 2), (30, 2, 1)])
def test_park_and_exit(dmax, slot, start):
    r = park_sim.run(park_sim.SimCfg(slot=slot, start=start, dmax_deg=dmax, seed=start))
    assert r['state'] == 'DONE'
    assert not r['collided']
    assert r['parked']['ok']
    assert abs(r['parked']['lat_err']) < 0.15
    assert r['out_ok'] and r['overshoot_ok']
    assert r['t_end'] < 180      # 규정 4분 안
