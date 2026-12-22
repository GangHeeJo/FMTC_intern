#!/usr/bin/env python3
"""race_rank: 경기 기록으로 최종 순위를 매긴다(교재 1장). 규정집 ver.4.1의 2.1·2.2·2.3·2.5·3.1절을 그대로 옮겼다.

    python3 race_rank.py 기록.csv            # 순위표
    python3 race_rank.py 기록.csv --check    # expect 열(내가 손으로 매긴 최종 순위)과 맞는지 시험

기록 CSV의 열(첫 줄은 열 이름):
  team           팀 이름
  tt_time        시간 측정 경기 기록(초) = 두 바퀴 시간 + 벌점 시간. 7분 안에 못 마쳤으면 규정대로 셈한 시간
  tt_done        7분 안에 두 바퀴를 마쳤으면 1, 아니면 0
  mission_score  미션 경기 점수(0~1000). 미션 경기에 나가지 못했으면 비움
  evade_time     회피주행 완수 시간(초). 장애물 회피를 마치지 못했으면 비움
  expect         (선택) 손으로 매긴 최종 순위. --check에서 씀

규칙
  ① 시간 측정 순위: tt_time이 짧은 순(2.2절).
  ② 미션 경기 참가: 7분 안에 완주한 팀 가운데 tt_time 상위 12팀(2.1절, 3.1절).
  ③ 미션 순위: 점수가 높은 순, 같으면 회피주행 완수 시간이 짧은 순(2.5절).
  ④ 합산 순위 = ① + ③, 작은 순. 같으면 미션 순위가 높은 팀이 앞(2.5절).
규정에 없어 이 도구가 정한 것(해석, 표에 * 표시)
  · 기록이 똑같으면 같은 순위를 주고 다음 순위는 건너뛴다(1, 2, 2, 4).
  · 미션 경기에 나가지 못한 팀은 미션 경기에 나간 모든 팀 뒤에 시간 측정 순위대로 놓는다.
"""
import argparse
import csv
import math
import sys

MISSION_TEAMS = 12          # 미션 경기에 나가는 팀 수(2.1절)
MAX_SCORE = 1000            # 기본 500 + 주차 200 + 회피 200 + 횡단보도 100(2.3절)


def read_records(path):
    """CSV를 읽어 팀마다 사전 하나로 돌려준다. 빈 칸은 None."""
    rows = []
    with open(path, encoding='utf-8-sig', newline='') as f:
        for i, r in enumerate(csv.DictReader(f), start=2):
            try:
                rec = {
                    'team': r['team'].strip(),
                    'tt_time': float(r['tt_time']),
                    'tt_done': r['tt_done'].strip() == '1',
                    'mission_score': float(r['mission_score']) if r.get('mission_score', '').strip() else None,
                    'evade_time': float(r['evade_time']) if r.get('evade_time', '').strip() else None,
                    'expect': int(r['expect']) if r.get('expect', '').strip() else None,
                }
            except (KeyError, ValueError) as e:
                raise ValueError(f'{path} {i}행을 읽지 못함: {e}') from None
            if rec['mission_score'] is not None and not 0 <= rec['mission_score'] <= MAX_SCORE:
                raise ValueError(f"{rec['team']}: 미션 점수 {rec['mission_score']:g}는 0~{MAX_SCORE} 밖")
            rows.append(rec)
    return rows


def competition_rank(items, key):
    """key가 작은 순으로 순위를 매긴다. key가 같으면 같은 순위(1, 2, 2, 4). {team: 순위}"""
    order = sorted(items, key=key)
    ranks = {}
    for i, rec in enumerate(order):
        if i > 0 and key(rec) == key(order[i - 1]):
            ranks[rec['team']] = ranks[order[i - 1]['team']]
        else:
            ranks[rec['team']] = i + 1
    return ranks


def rank_all(records, mission_teams=MISSION_TEAMS):
    """최종 순위표(앞에서부터 1등) — 사전마다 tt_rank, in_mission, mission_rank, total, final을 더한다."""
    tt = competition_rank(records, key=lambda r: r['tt_time'])
    finishers = sorted((r for r in records if r['tt_done']), key=lambda r: r['tt_time'])
    entrants = {r['team'] for r in finishers[:mission_teams]}
    for r in records:
        if r['mission_score'] is not None and r['team'] not in entrants:
            raise ValueError(f"{r['team']}: 미션 경기에 나갈 수 없는 팀인데 미션 점수가 있음")
        if r['team'] in entrants and r['mission_score'] is None:
            raise ValueError(f"{r['team']}: 미션 경기 참가 팀인데 미션 점수가 비어 있음")
    playing = [r for r in records if r['team'] in entrants]
    mission = competition_rank(playing, key=lambda r: (-r['mission_score'],
                                                       r['evade_time'] if r['evade_time'] is not None else math.inf))
    out = []
    for r in records:
        row = dict(r, tt_rank=tt[r['team']], in_mission=r['team'] in entrants, mission_rank=mission.get(r['team']))
        row['total'] = row['tt_rank'] + row['mission_rank'] if row['in_mission'] else None
        out.append(row)
    # 미션 경기 팀: 합산 순위, 같으면 미션 순위. 나머지: 그 뒤에 시간 측정 순위(해석)
    key = (lambda r: (0, r['total'], r['mission_rank']) if r['in_mission'] else (1, r['tt_rank'], 0))
    final = competition_rank(out, key=key)
    for r in out:
        r['final'] = final[r['team']]
    return sorted(out, key=lambda r: (r['final'], r['team']))


def fmt_time(s):
    return f'{int(s // 60)}:{s % 60:05.2f}'


def table(rows):
    lines = [f"{'최종':>4}  {'팀':<10} {'시간 측정':>9} {'순위':>4}  {'미션 점수':>8} {'회피(s)':>7} {'순위':>4}  {'합산':>4}"]
    for r in rows:
        ms = f"{r['mission_score']:g}" if r['mission_score'] is not None else '-'
        ev = f"{r['evade_time']:.1f}" if r['evade_time'] is not None else '-'
        mr = str(r['mission_rank']) if r['mission_rank'] is not None else '-'
        tot = str(r['total']) if r['total'] is not None else '-'
        mark = '' if r['in_mission'] else ' *'
        done = '' if r['tt_done'] else '(미완주)'
        lines.append(f"{r['final']:>4}  {r['team']:<10} {fmt_time(r['tt_time']):>9} {r['tt_rank']:>4}  {ms:>8} {ev:>7} {mr:>4}  "
                     f"{tot:>4}{mark} {done}".rstrip())
    return lines


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv')
    ap.add_argument('--check', action='store_true', help='expect 열과 비교')
    ap.add_argument('--mission-teams', type=int, default=MISSION_TEAMS)
    a = ap.parse_args(argv)
    try:
        rows = rank_all(read_records(a.csv), a.mission_teams)
    except ValueError as e:
        print(f'오류: {e}', file=sys.stderr)
        return 2
    print('\n'.join(table(rows)))
    if any(not r['in_mission'] for r in rows):
        print('* 미션 경기에 나가지 못한 팀: 순위는 규정에 없어 이 도구의 해석으로 매김')
    if a.check:
        bad = [r for r in rows if r['expect'] is not None and r['expect'] != r['final']]
        n = sum(1 for r in rows if r['expect'] is not None)
        for r in bad:
            print(f"다름: {r['team']} 손으로 {r['expect']}등, 도구 {r['final']}등")
        print(f'시험: {n - len(bad)}/{n} 맞음')
        return 1 if bad or n == 0 else 0
    return 0


if __name__ == '__main__':
    sys.exit(main())
