#!/bin/bash
# 조별 SSH 접속 정보를 총괄 저장소(FMTC_teams)에 올린다. ssh 서버가 없으면 설치한다.
#   curl -fsSL https://raw.githubusercontent.com/GangHeeJo/FMTC_intern/1221/final_code/register.sh | bash
# 필요한 것: 조 번호, 총괄에게 받은 "팀 키"(한 줄). 비밀번호·키는 파일에 남기지 않고 올리는 정보에도 넣지 않는다.
[ -t 0 ] || exec < /dev/tty
echo "=== ssh 등록 ==="
fail(){ echo "[실패] $*"; exit 1; }
read -r -p "-> 조 번호(숫자만): " N; [[ "$N" =~ ^[0-9]+$ ]] || fail "조 번호는 숫자만 입력하세요"
echo; echo "=== 1/3 ssh 서버 ==="
SSH_OK=false
if ! [ -x /usr/sbin/sshd ]; then
  echo "[알림] ssh 서버가 없어 설치합니다 (비밀번호를 물으면 이 노트북 로그인 비밀번호)"
  sudo apt-get update -qq && sudo apt-get install -y openssh-server >/dev/null && echo "[OK] ssh 서버 설치됨" || echo "[실패] ssh 서버 설치 못 함 (인터넷 확인). 정보만 올립니다"
fi
if [ -x /usr/sbin/sshd ]; then
  systemctl is-active --quiet ssh || sudo systemctl enable --now ssh >/dev/null 2>&1
  if ss -ltn 2>/dev/null | grep -q ':22 '; then SSH_OK=true; echo "[OK] ssh 서버 켜져 있음 (포트 22)"; else echo "[실패] ssh 서버가 안 켜짐: sudo systemctl status ssh 로 확인"; fi
fi
echo; echo "=== 2/3 이 노트북 정보 ==="
U=$(whoami); H=$(hostname)
IPS=$(ip -4 -o addr show scope global 2>/dev/null | awk '{print $4}' | cut -d/ -f1)
IP=$(echo "$IPS" | grep -m1 '^10\.10\.'); [ -n "$IP" ] || IP=$(echo "$IPS" | head -1)
[ -n "$IP" ] || fail "IP를 못 찾음: 네트워크(유선/무선) 연결 확인"
echo "계정 $U, IP $IP (전체: $(echo $IPS | tr '\n' ' ')), 접속 명령: ssh $U@$IP"
echo; echo "=== 3/3 총괄 저장소에 올리기 ==="
K="${S1_TEAM_KEY:-}"; [ -n "$K" ] || { read -rs -p "-> 팀 키(총괄에게 받은 한 줄 붙여넣기, 화면에 안 보임): " K; echo; }
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
echo "$K" | base64 -d > "$T/k" 2>/dev/null && chmod 600 "$T/k" && [ -s "$T/k" ] || fail "팀 키 형식이 맞지 않음 (한 줄을 통째로 복사했는지 확인)"
export GIT_SSH_COMMAND="ssh -i $T/k -o IdentitiesOnly=yes -o StrictHostKeyChecking=accept-new -o UserKnownHostsFile=$T/kh -o ConnectTimeout=15 -p 443"
G="git -c user.name=team$N -c user.email=team$N@users.noreply.github.com"
git clone -q --depth 1 ssh://git@ssh.github.com/GangHeeJo/FMTC_teams.git "$T/r" 2>"$T/err" || { cat "$T/err" | tail -2; fail "저장소 접속 실패 (인터넷, 팀 키 확인)"; }
printf '{"team": %s, "user": "%s", "ip": "%s", "ssh": "ssh %s@%s", "ssh_active": %s, "host": "%s", "ros_domain_id": "%s", "updated": "%s"}\n' \
  "$N" "$U" "$IP" "$U" "$IP" "$SSH_OK" "$H" "${ROS_DOMAIN_ID:-}" "$(date -Iseconds)" > "$T/r/teams/team$N.json"
sed -i 's/}$/, "step": "0 ssh 등록", "status": "완료", "step_time": "'"$(date -Iseconds)"'"}/' "$T/r/teams/team$N.json"
cd "$T/r" && $G add -A && $G commit -q -m "team$N: $U@$IP" || fail "기록 실패"
for i in 1 2 3; do $G push -q origin HEAD:main 2>"$T/err" && { echo "[OK] 올렸습니다: 조 $N, $U@$IP, ssh 켜짐=$SSH_OK"; echo "총괄 아티팩트에서 확인할 수 있습니다."; (umask 077; echo "$N" > ~/.s1_team; echo "$K" > ~/.s1_team_key); echo "(이후 단계 진행 상황도 총괄 표에 자동으로 올라갑니다)"; bash "$(dirname "$0")/report.sh" "0 ssh 등록" "완료" >/dev/null 2>&1; exit 0; }; $G pull -q --rebase origin main 2>/dev/null; done
tail -2 "$T/err"; fail "올리기 실패 (다시 실행해 보세요)"
