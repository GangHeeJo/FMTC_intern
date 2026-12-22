#!/bin/bash
# 진행 상황을 총괄 저장소(FMTC_teams)의 이 조 파일에 적는다. 사용: report.sh "단계" "상태"
# register.sh 로 등록해서 ~/.s1_team(조 번호), ~/.s1_team_key(팀 키)가 있을 때만 동작. 실패해도 조용히 넘어간다(튜닝을 막지 않음).
N=$(cat ~/.s1_team 2>/dev/null); K=$(cat ~/.s1_team_key 2>/dev/null); [ -n "$N" ] && [ -n "$K" ] || exit 0
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
echo "$K" | base64 -d > "$T/k" 2>/dev/null && chmod 600 "$T/k" && [ -s "$T/k" ] || exit 0
export GIT_SSH_COMMAND="ssh -i $T/k -o IdentitiesOnly=yes -o StrictHostKeyChecking=accept-new -o UserKnownHostsFile=$T/kh -o ConnectTimeout=10 -p 443"
G="git -c user.name=team$N -c user.email=team$N@users.noreply.github.com"
timeout 25 git clone -q --depth 1 ssh://git@ssh.github.com/GangHeeJo/FMTC_teams.git "$T/r" 2>/dev/null || exit 0
F="$T/r/teams/team$N.json"
python3 - "$F" "$N" "$1" "$2" <<'PY' || exit 0
import json, sys, datetime, os
f, n, step, st = sys.argv[1:5]
try: d = json.load(open(f, encoding='utf8'))
except Exception: d = {'team': int(n)}
d['dev'] = ' '.join(n + ('O' if os.path.exists('/dev/' + p) else 'X') for n, p in [('아두이노', 'arduino_mega'), ('라이다', 'rplidar'), ('앞캠', 'cam_front'), ('차선캠', 'cam_lane')])
d['step'] = step; d['status'] = st; d['step_time'] = datetime.datetime.now().astimezone().isoformat(timespec='seconds')
json.dump(d, open(f, 'w', encoding='utf8'), ensure_ascii=False)
PY
cd "$T/r" && $G add -A && $G commit -q -m "team$N: $1 $2" 2>/dev/null || exit 0
for i in 1 2 3; do timeout 25 $G push -q origin HEAD:main 2>/dev/null && exit 0; $G pull -q --rebase origin main 2>/dev/null; done
exit 0
