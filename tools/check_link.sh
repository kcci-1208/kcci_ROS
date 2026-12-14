#!/usr/bin/env bash
# 연결 점검 (pi-hub 4.5). 서버(파이1)에서 실행한다. 읽기만 하고 주행 명령은 보내지 않는다.
#
#   ROBOT_HOST=<로봇 주소> JUDGE_HOST=<파이2 주소> STELLA_WEB_TOKEN=<토큰> bash tools/check_link.sh
#
# 환경 변수 (주소와 토큰은 저장소에 쓰지 않는다)
#   ROBOT_HOST         로봇 주소
#   ROBOT_PORT         rosbridge 포트. 기본 9090 [미정, 규약 A]
#   JUDGE_HOST         판단(파이2) 주소
#   WEB_URL            stella_web 주소. 기본 http://127.0.0.1:8080
#   STELLA_WEB_TOKEN   stella_web 토큰
#   PYTHON             aiohttp가 설치된 Python. 기본은 저장소의 .venv, 없으면 python3
#
# 종료 코드: 모두 정상이면 0, 실패하거나 점검하지 못한 항목이 있으면 1
set -u

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -z "${PYTHON:-}" ]; then
  PYTHON=python3
  for p in "$root/.venv/bin/python" "$root/.venv/Scripts/python.exe"; do
    if [ -x "$p" ]; then PYTHON="$p"; break; fi
  done
fi
export ROBOT_HOST="${ROBOT_HOST:-}" ROBOT_PORT="${ROBOT_PORT:-9090}"
export WEB_URL="${WEB_URL:-http://127.0.0.1:8080}" PYTHONUTF8=1
bad=0

check_ping() {  # 이름, 변수 이름, 주소
  if [ -z "$3" ]; then
    echo "[건너뜀] ping $1: $2 값이 없음"
    bad=1
    return
  fi
  local out
  case "$(uname -s)" in
    MINGW*|MSYS*) out="$(ping -n 5 -w 1000 "$3" 2>&1)" ;;      # Windows에서 시험할 때
    *)            out="$(ping -c 5 -i 0.2 -W 1 "$3" 2>&1)" ;;
  esac
  if [ $? -eq 0 ]; then
    # Linux 마지막 줄: rtt min/avg/max/mdev = 1.1/2.2/3.3/0.4 ms
    local rtt
    rtt="$(printf '%s\n' "$out" | sed -n 's|^rtt.*= [^/]*/\([^/]*\)/\([^/]*\)/.*|, 평균 \1 ms, 최대 \2 ms|p')"
    local loss
    loss="$(printf '%s\n' "$out" | grep -ao '[0-9.]*%' | head -n 1)"
    if [ "$loss" = "0%" ]; then
      echo "[정상] ping $1: 손실 0%$rtt"
    else
      echo "[실패] ping $1: 손실 ${loss:-모름}$rtt"
      bad=1
    fi
  else
    echo "[실패] ping $1: 응답 없음"
    bad=1
  fi
}

check_ping "로봇" ROBOT_HOST "$ROBOT_HOST"
check_ping "판단(파이2)" JUDGE_HOST "${JUDGE_HOST:-}"

"$PYTHON" - <<'PY' || bad=1
import asyncio
import json
import os
import sys
import time

try:
    import aiohttp
except ImportError:
    print("[실패] aiohttp가 없음: pip install -r requirements.txt 뒤에 다시 실행")
    sys.exit(1)

MEASURE_S = 3.0
MIN_HZ = 8.0      # [제안] 10 Hz로 줄여 구독하므로 8 Hz 이상이면 정상
failed = False


def report(ok, name, detail):
    global failed
    failed |= not ok
    print(f"[{'정상' if ok else '실패'}] {name}: {detail}", flush=True)


async def check_robot(session):
    host = os.environ["ROBOT_HOST"]
    if not host:
        global failed
        failed = True
        print("[건너뜀] 로봇 rosbridge, /odom 주기: ROBOT_HOST 값이 없음")
        return
    times, error = [], None
    try:
        async with asyncio.timeout(3):
            ws = await session.ws_connect(f"ws://{host}:{os.environ['ROBOT_PORT']}")
    except (aiohttp.ClientError, OSError, ValueError) as e:
        report(False, "로봇 rosbridge 접속", f"{type(e).__name__}. 로봇 전원, rosbridge 실행, 접근 제한을 확인")
        report(False, "/odom 주기", "접속하지 못해 잴 수 없음")
        return
    report(True, "로봇 rosbridge 접속", "연결됨")
    async with ws:
        await ws.send_str(json.dumps({"op": "subscribe", "topic": "/odom", "type": "nav_msgs/Odometry",
                                      "throttle_rate": 100}))
        try:
            async with asyncio.timeout(MEASURE_S):
                async for m in ws:
                    if m.type != aiohttp.WSMsgType.TEXT:
                        continue
                    msg = json.loads(m.data)
                    if msg.get("op") == "publish" and msg.get("topic") == "/odom":
                        times.append(time.monotonic())
                    elif msg.get("op") == "status" and msg.get("level") == "error":
                        error = msg.get("msg")
        except TimeoutError:
            pass
    if len(times) < 2:
        report(False, "/odom 주기", error or f"{MEASURE_S:.0f}초 동안 {len(times)}개. bringup 실행을 확인")
        return
    hz = (len(times) - 1) / (times[-1] - times[0])
    gap = max(b - a for a, b in zip(times, times[1:]))
    # 중간에 끊긴 경우도 잡도록 전체 시간으로 센 개수도 본다
    ok = hz >= MIN_HZ and len(times) >= MIN_HZ * MEASURE_S * 0.8
    report(ok, "/odom 주기", f"{hz:.1f} Hz, 가장 긴 간격 {gap * 1000:.0f} ms (10 Hz로 줄여 구독)")


async def check_server(session):
    """서버는 판단을 1개만 받으므로 직접 접속하지 않고 stella_web의 상태로 확인한다."""
    token = os.environ.get("STELLA_WEB_TOKEN", "").strip()
    name = "서버 ↔ 판단 연결"
    try:
        async with session.get(os.environ["WEB_URL"].rstrip("/") + "/api/status",
                               headers={"Authorization": f"Bearer {token}"} if token else {},
                               timeout=aiohttp.ClientTimeout(total=3)) as r:
            if r.status == 401:
                return report(False, name, "토큰이 없거나 틀림 (STELLA_WEB_TOKEN)")
            if r.status != 200:
                return report(False, name, f"stella_web 응답 {r.status}")
            links = (await r.json())["links"]
    except (aiohttp.ClientError, OSError, ValueError, KeyError) as e:
        return report(False, name, f"stella_web에 접속하지 못함 ({type(e).__name__})")
    text = {"ok": "정상", "lost": "끊김", "none": "접속한 적 없음"}
    report(links["pi1_pi2"] == "ok", name, text.get(links["pi1_pi2"], links["pi1_pi2"]))
    report(links["pi1_robot"] == "ok", "서버 ↔ 로봇 연결 (stella_web)",
           text.get(links["pi1_robot"], links["pi1_robot"]))


async def main():
    async with aiohttp.ClientSession() as session:
        await check_robot(session)
        await check_server(session)

asyncio.run(main())
sys.exit(1 if failed else 0)
PY

if [ "$bad" -eq 0 ]; then
  echo "결과: 모두 정상"
else
  echo "결과: 실패하거나 점검하지 못한 항목이 있음"
fi
exit "$bad"
