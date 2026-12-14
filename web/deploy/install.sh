#!/usr/bin/env bash
# 파이1에 stella_web 자동 시작을 설치한다 (web 4.1). 여러 번 실행해도 된다.
#
#   bash web/deploy/install.sh ws://<로봇 주소>:<포트>
#
# 주소를 빼면 이 파이에서 켠 가짜 로봇(ws://127.0.0.1:9090)에 접속한다.
# 토큰은 처음 한 번 만들어 /etc/stella-web.env에만 둔다. 이미 있는 설정 파일은 바꾸지 않는다.
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
env_file=/etc/stella-web.env
robot_url="${1:-ws://127.0.0.1:9090}"

if [ "$(id -u)" -eq 0 ]; then
  echo "sudo 없이 실행하세요. 필요한 곳에서만 암호를 묻습니다." >&2
  exit 1
fi
if [[ "$repo" =~ [^A-Za-z0-9_./-] ]]; then
  echo "저장소 경로에 공백이나 특수 문자가 있으면 설치할 수 없습니다: $repo" >&2
  exit 1
fi
if [[ ! "$robot_url" =~ ^wss?://[A-Za-z0-9.:_-]+/?$ ]]; then
  echo "로봇 주소 형식이 아닙니다 (예: ws://<로봇 주소>:9090): $robot_url" >&2
  exit 1
fi

[ -x "$repo/.venv/bin/python" ] || python3 -m venv "$repo/.venv"
"$repo/.venv/bin/pip" install -q -r "$repo/requirements.txt"

if sudo test -e "$env_file"; then
  echo "기존 설정을 그대로 씁니다: $env_file"
else
  token="$(python3 -c 'import secrets; print(secrets.token_urlsafe(16))')"
  # 판단이 B-0.2로 올라오면 --judge-version을 지운다
  sudo install -m 600 /dev/stdin "$env_file" <<EOF
STELLA_WEB_TOKEN=$token
STELLA_WEB_ARGS=--host 0.0.0.0 --judge-host 0.0.0.0 --judge-version B-0.1 --robot-url $robot_url
EOF
  echo "설정을 만들었습니다: $env_file"
fi

sed -e "s|@USER@|$(id -un)|g" -e "s|@REPO@|$repo|g" "$repo/web/deploy/stella-web.service" |
  sudo install -m 644 /dev/stdin /etc/systemd/system/stella-web.service
sudo systemctl daemon-reload
sudo systemctl enable stella-web
sudo systemctl restart stella-web
sleep 3
systemctl --no-pager --lines=5 status stella-web
echo
echo "토큰 보기: sudo grep TOKEN $env_file"
echo "기록 보기: journalctl -u stella-web -f"
