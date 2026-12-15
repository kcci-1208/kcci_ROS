"""stella_web: 서버(파이1) 웹 API (규약 C).

- web 1.3 관제 화면: `/`에서 `web/ui/`의 파일을 보낸다.
- web 2.1 `GET /api/status`: 로봇 값은 RobotLink(규약 A)에서 읽는다.
- web 2.4 자동 모드 값(`auto`)과 판단 연결(`pi1_pi2`)은 중계기(규약 B)에서 읽는다. 카메라는 아직 비어 있다.
- web 2.2 토큰 인증: `/api/` 요청은 `Authorization: Bearer <토큰>`이 맞아야 하고, 아니면 `401`.
  토큰은 환경 변수 `STELLA_WEB_TOKEN` [제안]에서만 읽는다.
- web 2.5 `POST /api/estop`: 판단을 거치지 않고 로봇 `/estop`을 바로 호출. 응답 없으면 `503`.
- web 2.3 `POST /api/auto`: 중계기의 자동 모드를 켜고 끈다. 켤 수 없는 상태면 `409`.
  `GET /api/status`가 2초 동안 없으면 중계기가 자동 모드를 끈다.
- pi-hub 4.7 중계기(Relay)를 같은 프로그램에서 함께 실행한다.

실행 (저장소 루트에서, 가짜 로봇을 먼저 띄운 뒤):
    STELLA_WEB_TOKEN=<토큰> python web/api/stella_web.py --robot-url ws://127.0.0.1:9090
"""
from __future__ import annotations

import argparse
import hmac
import logging
import os
import sys
from pathlib import Path
from typing import Optional

from aiohttp import web

sys.path.insert(0, str(Path(__file__).resolve().parent))
from events import EventLog  # noqa: E402
from relay import Relay  # noqa: E402
from robot_link import SCAN_TOPIC, RobotLink, RobotUnavailable  # noqa: E402

log = logging.getLogger("stella_web")

LINK_KEY = web.AppKey("robot_link", RobotLink)
RELAY_KEY = web.AppKey("relay", Relay)
ESTOP_TIMEOUT_KEY = web.AppKey("estop_timeout", float)
EVENTS_KEY = web.AppKey("events", EventLog)
ESTOP_SERVICE = "/estop"  # 규약 A: std_srvs/SetBool
UI_DIR = Path(__file__).resolve().parents[1] / "ui"
TOKEN_ENV = "STELLA_WEB_TOKEN"  # [제안] 환경 변수 이름


def error(status: int, reason: str) -> web.Response:
    """오류 응답 본문 {"error": "<짧은 이유>"} (규약 C-1.0 오류 응답)"""
    return web.json_response({"error": reason}, status=status)


def auth_middleware(token: str):
    """규약 C-1.0 연결과 인증: `/api/` 요청에 `Authorization: Bearer <토큰>` 확인. 없거나 틀리면 401.

    화면 파일(`/`, `/ui/`)은 브라우저가 처음 열 때 헤더를 붙일 수 없어 토큰 없이 보낸다.
    화면 파일에는 비밀 값을 넣지 않는다.
    """
    expected = token.encode()

    @web.middleware
    async def mw(request: web.Request, handler):
        if request.path.startswith("/api/"):
            scheme, _, given = request.headers.get("Authorization", "").partition(" ")
            if scheme != "Bearer" or not hmac.compare_digest(given.strip().encode(), expected):
                return error(401, "unauthorized")
        return await handler(request)
    return mw


def build_status(link: RobotLink, relay: Optional[Relay] = None) -> dict:
    """규약 C `GET /api/status` 응답 (docs/interfaces.md §4 예시 형식)."""
    # 라이다만 끊겼을 때도 비상정지 같은 안전 상태는 보여야 하므로 pi1_robot이 아니라 해당 토픽으로 판단한다
    safety_ok = link.connected and link.fresh("/safety_state")
    return {
        "auto": relay.auto_status() if relay else
                {"enabled": False, "state": None, "reason": None, "front_m": None, "person": None},
        "odom": link.odom(),
        # [제안] 안전 상태가 안 오면 마지막 값 대신 "unknown". 값 목록은 규약 A(safety 1.1)에서 확정
        "safety": (link.safety() or "unknown") if safety_ok else "unknown",
        "links": {
            # 이 요청이 들어왔다는 것 자체가 PC↔서버 연결. 끊김은 중계기가 판정해 자동 모드를 끈다
            "pc_pi1": "ok",
            "pi1_robot": link.link_state(),
            "pi1_pi2": relay.link_state() if relay else "none",
        },
        "sensors": {
            "scan": link.sensor_state(SCAN_TOPIC),
            "odom": link.sensor_state("/odom"),
            "camera": "none",  # 영상은 pi-hub 4.8·4.9
        },
    }


async def get_index(request: web.Request) -> web.FileResponse:
    return web.FileResponse(UI_DIR / "index.html")


async def ui_headers(request: web.Request, response: web.StreamResponse) -> None:
    """화면 파일 응답 헤더. 다른 사이트의 파일·끼워 넣기를 막고, 고친 화면이 바로 보이게 한다."""
    if not request.path.startswith("/api/"):
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Cache-Control"] = "no-cache"


async def get_status(request: web.Request) -> web.Response:
    relay = request.app.get(RELAY_KEY)
    if relay:
        relay.browser_seen()
    return web.json_response(build_status(request.app[LINK_KEY], relay))


async def get_log(request: web.Request) -> web.Response:
    """규약 C `GET /api/log` (선택, web 5.1): 최근 이벤트 `[{"t":…,"msg":"…"}]`, 오래된 것부터."""
    return web.json_response(request.app[EVENTS_KEY].items())


async def read_flag(request: web.Request, key: str) -> Optional[bool]:
    """요청 본문 `{"<key>": true|false}`의 값. 형식이 틀리면 None."""
    try:
        body = await request.json()
    except ValueError:
        return None
    value = body.get(key) if isinstance(body, dict) else None
    return value if isinstance(value, bool) else None


async def post_auto(request: web.Request) -> web.Response:
    """규약 C `POST /api/auto` (web 2.3). 요청 {"enable": true|false} → 응답 {"enabled": true|false}.

    로봇·판단이 끊겼거나 비상정지 중이면 409. 끄기는 판단이 끊겨 있어도 성공한다.
    409 본문(규약 C-1.0)은 {"error": "robot_lost"|"judge_lost"|"estop"|"safety_unknown"|"stopped"}.
    """
    enable = await read_flag(request, "enable")
    if enable is None:
        return error(400, "bad_request")
    relay = request.app.get(RELAY_KEY)
    if not enable:
        if relay:
            await relay.set_auto(False)
        return web.json_response({"enabled": False})
    reason = relay.start_block() if relay else "judge_lost"
    if reason is None and not (await relay.set_auto(True) and relay.auto):
        reason = relay.start_block() or "stopped"       # 켜는 사이에 끊겼거나 정지가 들어옴
    if reason:
        log.warning("자동 시작 거절: %s", reason)
        return error(409, reason)
    return web.json_response({"enabled": True})


async def post_estop(request: web.Request) -> web.Response:
    """규약 C `POST /api/estop` (web 2.5). 판단을 거치지 않고 로봇 `/estop`을 바로 호출한다.

    요청 {"engage": true|false} → 응답 {"engaged": true|false}.
    로봇이 연결되어 있지 않거나 시간 안에 응답하지 않으면 503 (규약 C-1.0 오류 응답).
    로봇이 success:false로 답해도 503, 요청 형식이 틀리면 400 (규약 C-1.0).
    발동하면 로봇의 답을 기다리지 않고 자동 모드도 끈다. 해제해도 다시 켜지지 않는다 (규약 C-1.0 규칙).
    """
    engage = await read_flag(request, "engage")
    if engage is None:
        return error(400, "bad_request")
    link = request.app[LINK_KEY]
    relay = request.app.get(RELAY_KEY)
    if engage and relay:
        relay.estop_hold = True         # 로봇이 답하지 않아도 유지한다. 해제가 확인되면 푼다
        relay.auto_off("비상정지 요청")
    try:
        values = await link.call_service(ESTOP_SERVICE, {"data": engage},
                                         request.app[ESTOP_TIMEOUT_KEY])
    except RobotUnavailable as e:
        log.error("비상정지 %s 확인 안 됨: %s", "발동" if engage else "해제", e)
        return error(503, "estop_not_confirmed")
    if not values.get("success"):
        log.error("비상정지 %s 실패: %s", "발동" if engage else "해제", values.get("message"))
        return error(503, "estop_not_confirmed")
    if relay:
        relay.estop_hold = engage
    log.warning("비상정지 %s (로봇 확인: %s)", "발동" if engage else "해제", values.get("message"))
    return web.json_response({"engaged": engage})


def create_app(link: RobotLink, token: Optional[str], estop_timeout_s: float = 1.0,
               relay: Optional[Relay] = None) -> web.Application:
    """token이 None이면 인증 없이 연다 (시험·로컬 확인용 `--no-auth`). relay가 없으면 중계 없이 연다."""
    app = web.Application(middlewares=[auth_middleware(token)] if token else [])
    app[LINK_KEY] = link
    app[ESTOP_TIMEOUT_KEY] = estop_timeout_s
    app[EVENTS_KEY] = events = EventLog()
    if relay:
        app[RELAY_KEY] = relay
    app.on_response_prepare.append(ui_headers)
    app.router.add_get("/", get_index)
    app.router.add_static("/ui/", UI_DIR)
    app.router.add_get("/api/status", get_status)
    app.router.add_post("/api/auto", post_auto)
    app.router.add_post("/api/estop", post_estop)
    app.router.add_get("/api/log", get_log)

    async def lifecycle(app: web.Application):
        events.attach()
        await link.start()
        try:
            if relay:
                await relay.start()
            yield
            if relay:
                await relay.stop()      # 로봇 연결이 살아 있을 때 0을 보내고 닫는다
        finally:
            await link.stop()
            events.detach()

    app.cleanup_ctx.append(lifecycle)
    return app


def main() -> None:
    ap = argparse.ArgumentParser(description="stella_web 웹 API (규약 C)")
    ap.add_argument("--host", default="127.0.0.1",
                    help="[제안] 기본은 이 컴퓨터만. 파이1에서 PC가 접속하려면 0.0.0.0")
    ap.add_argument("--port", type=int, default=8080, help="[제안] 웹 포트")
    ap.add_argument("--robot-url", default="ws://127.0.0.1:9090",
                    help="[미정] 로봇 rosbridge 주소 (기본: 가짜 로봇)")
    ap.add_argument("--stale", type=float, default=1.0,
                    help="[제안] /odom 등이 이 시간(초) 동안 안 오면 lost (스캔은 규약 A의 0.5초)")
    ap.add_argument("--estop-timeout", type=float, default=1.0,
                    help="[제안] 로봇이 비상정지에 이 시간(초) 안에 답하지 않으면 503")
    ap.add_argument("--judge-host", default="127.0.0.1",
                    help="[제안] 판단을 기다릴 주소. 파이2가 접속하려면 0.0.0.0")
    ap.add_argument("--judge-port", type=int, default=8765, help="[제안] 판단을 기다릴 포트")
    ap.add_argument("--judge-version", default="B-0.2", help="규약 B 버전. 판단과 같아야 한다")
    ap.add_argument("--max-v", type=float, default=0.15,
                    help="[결정 필요] 판단 cmd의 v 상한 m/s. 넘으면 무시한다")
    ap.add_argument("--browser-timeout", type=float, default=2.0,
                    help="규약 C: 브라우저 요청이 이 시간(초) 동안 없으면 자동 모드를 끈다")
    ap.add_argument("--no-auth", action="store_true",
                    help="[제안] 토큰 인증 끄기. 이 컴퓨터에서 시험할 때만 쓴다")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    token = os.environ.get(TOKEN_ENV, "").strip() or None
    if args.no_auth:
        log.warning("토큰 인증 꺼짐 (--no-auth). 다른 기기에서 접속할 수 있는 곳에서는 쓰지 말 것")
        token = None
    elif token is None:
        # [제안] 인증 없이 열리는 사고를 막기 위해 토큰이 없으면 시작하지 않는다
        sys.exit(f"환경 변수 {TOKEN_ENV}이(가) 없습니다. 토큰을 설정하거나 시험용이면 --no-auth를 쓰세요.")
    link = RobotLink(url=args.robot_url, stale_s=args.stale)
    relay = Relay(link, host=args.judge_host, port=args.judge_port,
                  version=args.judge_version, max_v=args.max_v,
                  browser_timeout_s=args.browser_timeout)
    web.run_app(create_app(link, token, args.estop_timeout, relay), host=args.host, port=args.port)


if __name__ == "__main__":
    main()
