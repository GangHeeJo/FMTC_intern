"""1장 코드 만들기 시험: race_rank.py가 규정집 ver.4.1의 순위 규칙을 그대로 따르는지 본다.

    cd ~/s1_ws/src/S1/docs/textbook/ch01_exercise
    python3 -m pytest -q test_race_rank.py

teams_example.csv의 expect 열은 손으로 매긴 최종 순위다.
"""
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, '..', '..', '..', 'scripts', 'textbook_tools', 'race_rank.py')
sys.path.insert(0, os.path.dirname(TOOL))
from race_rank import competition_rank, rank_all, read_records   # noqa: E402

EXAMPLE = os.path.join(HERE, 'teams_example.csv')


def rec(team, tt, done=True, score=None, evade=None):
    return {'team': team, 'tt_time': tt, 'tt_done': done, 'mission_score': score, 'evade_time': evade, 'expect': None}


def finals(rows):
    return {r['team']: r['final'] for r in rows}


def test_example_matches_hand_ranking():
    rows = rank_all(read_records(EXAMPLE))
    assert [r['team'] for r in rows] == list('BDAGCEKIFHLJMN')
    assert all(r['final'] == r['expect'] for r in rows)


def test_fastest_team_is_not_always_first():
    rows = {r['team']: r for r in rank_all(read_records(EXAMPLE))}
    assert rows['A']['tt_rank'] == 1 and rows['A']['final'] == 3
    assert rows['A']['total'] == rows['D']['total'] == 6          # 합산이 같으면 미션 순위가 높은 D가 앞


def test_mission_tie_broken_by_evade_time():
    rows = {r['team']: r for r in rank_all(read_records(EXAMPLE))}
    assert rows['B']['mission_rank'] == 1 and rows['D']['mission_rank'] == 2      # 둘 다 935점
    assert rows['I']['mission_rank'] == 6 and rows['C']['mission_rank'] == 7      # 둘 다 785점
    assert rows['F']['mission_rank'] == 10                                        # 회피 시간 없음


def test_only_twelve_finishers_enter_missions():
    rows = {r['team']: r for r in rank_all(read_records(EXAMPLE))}
    assert sum(r['in_mission'] for r in rows.values()) == 12
    assert not rows['M']['in_mission']            # 7분 안에 완주했지만 13번째
    assert not rows['N']['in_mission']            # 7분 안에 못 마침


def test_unfinished_team_cannot_enter_even_if_fast():
    rows = rank_all([rec('a', 300.0, done=False), rec('b', 400.0, score=500)])
    r = {x['team']: x for x in rows}
    assert r['a']['tt_rank'] == 1 and not r['a']['in_mission']
    assert finals(rows) == {'b': 1, 'a': 2}


def test_unfinished_flag_read_from_csv(tmp_path):
    f = tmp_path / 'two.csv'
    f.write_text('team,tt_time,tt_done,mission_score,evade_time\na,300,0,,\nb,400,1,500,\n', encoding='utf-8')
    r = {x['team']: x for x in rank_all(read_records(str(f)))}
    assert not r['a']['tt_done'] and not r['a']['in_mission'] and r['b']['final'] == 1


def test_evade_time_missing_goes_last_among_same_score():
    rows = rank_all([rec('a', 200.0, score=700), rec('b', 210.0, score=700, evade=80.0)])
    r = {x['team']: x for x in rows}
    assert r['b']['mission_rank'] == 1 and r['a']['mission_rank'] == 2


def test_competition_rank_shares_ties():
    items = [rec('a', 10.0), rec('b', 12.0), rec('c', 12.0), rec('d', 13.0)]
    assert competition_rank(items, key=lambda r: r['tt_time']) == {'a': 1, 'b': 2, 'c': 2, 'd': 4}


def test_bad_records_are_rejected(tmp_path):
    with pytest.raises(ValueError):
        rank_all([rec('a', 200.0)])                                  # 참가 팀인데 점수 없음
    with pytest.raises(ValueError):
        rank_all([rec('a', 500.0, done=False, score=600)])           # 못 나가는 팀에 점수
    bad = tmp_path / 'bad.csv'
    bad.write_text('team,tt_time,tt_done,mission_score,evade_time\na,200,1,1200,\n', encoding='utf-8')
    with pytest.raises(ValueError):
        read_records(str(bad))                                       # 1000점 넘음


def test_command_line_check(tmp_path):
    r = subprocess.run([sys.executable, TOOL, EXAMPLE, '--check'], capture_output=True, text=True)
    assert r.returncode == 0 and '14/14' in r.stdout
    wrong = tmp_path / 'wrong.csv'
    wrong.write_text(open(EXAMPLE, encoding='utf-8').read().replace('A,172.4,1,800,41.2,3', 'A,172.4,1,800,41.2,1'),
                     encoding='utf-8')
    r = subprocess.run([sys.executable, TOOL, str(wrong), '--check'], capture_output=True, text=True)
    assert r.returncode == 1 and '다름: A' in r.stdout
