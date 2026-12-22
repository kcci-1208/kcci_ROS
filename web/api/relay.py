"""서버 중계기 (pi-hub 4.7): 로봇(규약 A) ↔ 판단(규약 B).

- 판단의 WebSocket 접속을 기다리고, 접속하면 `hello`로 버전을 맞춘 뒤 `enable`을 1회 보낸다.
- RobotLink의 최신 값을 모아 0.1초마다 `sensor`로 보낸다.
- 판단의 `cmd`를 0.1초마다 로봇 `/cmd_vel_auto`로 보낸다. 값이 바뀌면 기다리지 않고 바로 보낸다 [제안].
- 자동 모드가 꺼져 있거나, 판단이 끊겼거나, `cmd`가 0.5초 동안 없으면 로봇에 0을 보낸다.
- web 2.3: 브라우저 요청이 2초 동안 없거나, 로봇·안전 상태가 끊겼거나, 비상정지 중이면 자동 모드를 끈다.
  꺼진 뒤에는 조건이 풀려도 저절로 켜지지 않는다.

영상 `frame`은 pi-hub 4.9에서 만든다.
메시지 형식은 docs/contracts-draft.md 규약 B.
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from dataclasses import dataclass, field
from typing import Optional

from aiohttp import WSMsgType, web

from robot_link import SCAN_TOPIC, RobotLink

log = logging.getLogger("relay")

PERIOD = 0.1            # 규약 A·B: sensor·cmd 주기
CMD_TIMEOUT = 0.5       # 규약 B-6: cmd가 이만큼 없으면 로봇에 0, 자동 모드 끔
HELLO_TIMEOUT = 2.0     # [제안] 접속 뒤 hello를 기다리는 시간
SEND_TIMEOUT = 0.5      # [제안] 판단이 이만큼 받지 못하면 연결을 끊는다
HEARTBEAT = 1.0         # [제안] 전원이 꺼진 판단이 자리를 차지하지 않게 WebSocket ping으로 확인
MAX_W = 1.0             # 규약 B-3: w -1.0 ~ 1.0
STATE_TIMEOUT = 0.5     # [제안] state가 이만큼 없으면 화면에 예전 값을 보내지 않는다 (cmd와 같은 기준)
SAFETY_STARTABLE = ("ok", "timeout", "boot")    # 규약 A mode 중 시작할 수 있는 값 (estop 제외)
# 규약 B `state`의 값 목록
STATES = ("IDLE", "FORWARD", "STOP", "TURN")
REASONS = ("none", "obstacle_front", "person", "no_free_space", "turn_timeout",
           "link_lost", "robot_lost", "disabled")


def finite(x) -> bool:
    try:
        return type(x) in (int, float) and math.isfinite(x)
    except OverflowError:       # float로 바꿀 수 없을 만큼 큰 정수
        return False


def scan_to_b(msg: Optional[dict]) -> dict:
    """`sensor_msgs/LaserScan` → 규약 B `scan`. 측정 범위를 벗어난 값(0, inf, NaN)은 null.

    개수는 줄이지 않는다 [제안]. 스캔이 없거나 형식이 틀리면 빈 ranges.
    """
    try:
        lo, hi = msg.get("range_min") or 0.0, msg.get("range_max") or math.inf
        angle_min, step = msg["angle_min"], msg["angle_increment"]
        if not (finite(angle_min) and finite(step)):
            raise ValueError("각도 값이 숫자가 아님")
        return {"angle_min": angle_min, "angle_step": step,
                "ranges": [r if finite(r) and r > 0 and lo <= r <= hi else None for r in msg["ranges"]]}
    except (AttributeError, KeyError, TypeError, ValueError):
        return {"angle_min": 0.0, "angle_step": 0.0, "ranges": []}


def decode(raw: str) -> Optional[dict]:
    """공통 필드(type, seq, t)를 확인한 JSON 객체. 형식이 틀리면 None."""
    try:
        m = json.loads(raw)
    except ValueError:
        return None
    if not isinstance(m, dict) or not isinstance(m.get("type"), str):
        return None
    if type(m.get("seq")) is not int or m["seq"] < 0 or not finite(m.get("t")):
        return None
    return m


@dataclass
class Relay:
    link: RobotLink
    host: str = "127.0.0.1"     # [제안] 기본은 이 컴퓨터만
    port: int = 8765            # [제안] 판단 클라이언트(hub/judge_client.py)의 기본값과 같음
    version: str = "B-0.2"
    max_v: float = 0.15         # [결정 필요] 규약 B-3 v 상한
    browser_timeout_s: float = 2.0      # 규약 C-1.0 규칙: 브라우저 요청이 이만큼 없으면 자동 모드 끔
    auto: bool = False
    state: Optional[dict] = None        # 판단이 보낸 마지막 `state`. 화면에는 auto_status()로 보낸다
    ever_connected: bool = False
    _ws: Optional[web.WebSocketResponse] = None     # hello를 마친 판단 (1개만)
    _cmd: tuple = (0.0, 0.0)
    _cmd_t: float = -math.inf
    _state_t: float = -math.inf
    _browser_t: float = -math.inf
    estop_hold: bool = False    # 화면에서 비상정지를 눌렀고 아직 해제를 확인하지 못함
    _tell_off: bool = False     # 서버가 자동 모드를 껐지만 아직 판단에 알리지 않음
    _seq: int = 0
    _wake: asyncio.Event = field(default_factory=asyncio.Event)
    _runner: Optional[web.AppRunner] = None
    _task: Optional[asyncio.Task] = None
    _closing: bool = False

    # ---- 실행 ----
    async def start(self) -> None:
        app = web.Application()
        app.router.add_get("/", self._handle)
        self._runner = web.AppRunner(app, access_log=None)
        await self._runner.setup()
        try:
            await web.TCPSite(self._runner, self.host, self.port).start()
        except OSError:
            await self._runner.cleanup()
            raise
        self.port = self._runner.addresses[0][1]
        self._task = asyncio.create_task(self._robot_loop(), name="relay_robot")
        log.info("판단 접속 대기: 포트 %d, 규약 %s", self.port, self.version)

    async def stop(self) -> None:
        """자동 모드를 끄고 로봇에 0을 보낸 뒤 닫는다."""
        # cancel()을 쓰지 않는다: 깨우기와 겹치면 Python 3.11의 wait_for가 취소를 삼켜 루프가 끝나지 않는다
        self._closing = True
        self.auto_off("서버 종료")
        if self._task:
            await self._task
        await self.link.send_cmd(0.0, 0.0)
        if self._ws is not None:
            await self._ws.close()
        if self._runner:
            await self._runner.cleanup()

    # ---- 자동 모드 ----
    def start_block(self) -> Optional[str]:
        """자동 모드를 켤 수 없는 이유. 켤 수 있으면 None (규약 C-1.0 오류 응답의 409)."""
        if self.link.link_state() != "ok":
            return "robot_lost"
        mode = self.link.safety() if self.link.fresh("/safety_state") else None
        # 로봇의 새 상태는 최대 0.1초 늦게 온다. 그 사이에 시작되지 않게 누른 사실도 함께 본다 [제안]
        if self.estop_hold or mode == "estop":
            return "estop"
        if mode not in SAFETY_STARTABLE:
            return "safety_unknown"     # [제안] 비상정지 중인지 알 수 없으면 켜지 않는다
        return None if self.link_state() == "ok" else "judge_lost"

    async def set_auto(self, on: bool) -> bool:
        """자동 모드를 켜고 끄고 판단에 `enable`을 보낸다. 켤 수 없는 상태면 False (start_block).

        돌려주는 값: 판단에 `enable`을 보냈으면 True. 끄기는 판단이 없어도 서버 쪽은 바로 꺼진다.
        """
        if not on:
            self.auto_off("사용자 정지")
            self._tell_off = True       # 이미 꺼져 있어도 판단에 알린다
            return await self._send_off()
        if self.start_block():
            return False
        # 서버가 방금 껐다면 그 사실을 먼저 알린다. 판단은 껐다 켜야 정지 잠금을 푼다
        if self._tell_off and not await self._send_off():
            return False
        ws = self._ws
        if ws is None or self.start_block():
            return False
        self._browser_t = time.monotonic()
        self.auto = True    # 보내기 전에 켜 둔다. 보내는 사이 끄기가 들어오면 끄기가 이긴다
        log.info("자동 모드 켬")
        return await self._send(ws, {"type": "enable", "on": True})     # 실패하면 _drop이 다시 끈다

    def auto_off(self, why: str) -> None:
        """자동 모드를 바로 끈다. 로봇에 0, 판단에 `enable on:false`는 로봇 명령 루프가 이어서 보낸다."""
        if self.auto:
            self.auto = False
            self._tell_off = True
            log.warning("자동 모드 끔: %s", why)
        self._wake.set()

    async def _send_off(self) -> bool:
        self._tell_off = False
        ws = self._ws
        return ws is not None and await self._send(ws, {"type": "enable", "on": False})

    def browser_seen(self) -> None:
        """브라우저의 `GET /api/status`가 왔다. 어느 브라우저인지는 구분하지 않는다 (규약 C-1.0 알려진 한계)."""
        self._browser_t = time.monotonic()

    def _must_stop(self, now: Optional[float] = None) -> Optional[str]:
        """자동 모드를 꺼야 하는 이유. 없으면 None. `now`는 `output()`과 같은 시각을 쓰기 위해 받는다."""
        now = time.monotonic() if now is None else now
        if not self._cmd_fresh(now):
            return f"판단 cmd가 {CMD_TIMEOUT}초 동안 없음"
        if self.link.link_state() != "ok":
            return "로봇 끊김"          # [제안] 라이다가 0.5초 끊긴 경우 포함
        if not self.link.fresh("/safety_state"):
            return "안전 상태 끊김"     # [제안] 안전 노드가 죽었다 살아나도 저절로 다시 출발하지 않게 한다
        if self.link.safety() == "estop":
            return "비상정지"           # [제안] 화면이 아닌 곳에서 발동한 경우 포함
        if now - self._browser_t > self.browser_timeout_s:
            return f"브라우저 요청이 {self.browser_timeout_s:g}초 동안 없음"
        return None

    def _cmd_fresh(self, now: Optional[float] = None) -> bool:
        now = time.monotonic() if now is None else now
        return now - self._cmd_t <= CMD_TIMEOUT

    def link_state(self) -> str:
        """규약 C `links.pi1_pi2` 값: ok / lost / none"""
        if self._ws is not None and self._cmd_fresh():
            return "ok"
        return "lost" if self.ever_connected else "none"

    def auto_status(self) -> dict:
        """규약 C `auto` 값 (web 2.4). 판단이 끊겼거나 `state`가 오래됐으면 enabled 말고는 None.

        [제안] 규약 B에 없는 값은 그 값만 None으로 바꾼다.
        """
        fresh = self.state is not None and time.monotonic() - self._state_t <= STATE_TIMEOUT
        s = self.state if fresh else {}
        state, reason, front, person = (s.get(k) for k in ("state", "reason", "front_m", "person"))
        return {"enabled": self.auto,
                "state": state if state in STATES else None,
                "reason": reason if reason in REASONS else None,
                "front_m": front if finite(front) and front >= 0 else None,
                "person": person if isinstance(person, bool) else None}

    # ---- 서버 → 로봇 ----
    def output(self, now: Optional[float] = None) -> tuple:
        """지금 로봇에 보낼 (v, w). 자동 모드이고 판단의 명령이 살아 있을 때만 0이 아니다."""
        if self.auto and self._ws is not None and self._cmd_fresh(now):
            return self._cmd
        return (0.0, 0.0)

    async def _robot_loop(self) -> None:
        """다른 일(판단 송신 등)이 막혀도 로봇 명령은 나가도록 따로 돈다."""
        last = None
        due = time.monotonic()
        while not self._closing:
            try:
                await asyncio.wait_for(self._wake.wait(), max(0.0, due - time.monotonic()))
            except asyncio.TimeoutError:
                pass
            self._wake.clear()
            try:
                # 시각은 한 번만 잰다. 따로 재면 0.5초 경계에서 "로봇엔 0, 자동 모드는 켜짐"이 한 주기 생긴다
                now = time.monotonic()
                why = self._must_stop(now) if self.auto else None
                if why:
                    self.auto_off(why)
                out = self.output(now)
                if out != last:
                    last, due = out, now + PERIOD       # 값이 바뀌면 바로 보내고 주기를 다시 센다
                    await self.link.send_cmd(*out)
                elif now >= due:
                    due = max(due + PERIOD, now)        # 타이머 오차가 쌓이지 않게 예정 시각 기준으로 센다
                    await self.link.send_cmd(*out)
                if self._tell_off:
                    await self._send_off()      # 로봇에 0을 보낸 다음에 판단에 알린다
            except Exception:  # 이 루프가 죽으면 로봇에 0도 못 보내므로 기록하고 계속한다
                log.exception("로봇 명령 루프 오류")
                due = time.monotonic() + PERIOD

    # ---- 서버 → 판단 ----
    async def _send(self, ws: web.WebSocketResponse, body: dict) -> bool:
        self._seq += 1
        text = json.dumps({**body, "seq": self._seq, "t": time.time()}, allow_nan=False)
        try:
            await asyncio.wait_for(ws.send_str(text), SEND_TIMEOUT)
            return True
        except (asyncio.TimeoutError, ConnectionError, RuntimeError) as e:
            log.warning("판단에 %s를 보내지 못함 (%s)", body["type"], type(e).__name__)
            if ws is self._ws:
                self._drop("판단에 보내지 못함")
            return False

    def sensor(self) -> dict:
        """규약 B `sensor` 본문."""
        return {"type": "sensor", "scan": scan_to_b(self.link.latest[SCAN_TOPIC].msg),
                "odom": self.link.odom(), "safety": self.link.safety(),
                "robot_ok": self.link.link_state() == "ok"}     # 규약 A-5와 같은 기준

    async def _sensor_loop(self, ws: web.WebSocketResponse) -> None:
        due = time.monotonic()
        while self._ws is ws:
            if not await self._send(ws, self.sensor()):
                break
            due = max(due + PERIOD, time.monotonic())   # 밀린 만큼 몰아 보내지 않는다
            await asyncio.sleep(due - time.monotonic())
        await ws.close()

    # ---- 판단 접속 ----
    def _drop(self, why: str) -> None:
        """판단 연결을 버린다. 바로 자동 모드를 끄고 로봇에 0을 보낸다."""
        self._ws = None
        self._cmd, self._cmd_t = (0.0, 0.0), -math.inf
        self.state = None
        self.auto_off(why)
        self._tell_off = False      # 알릴 판단이 없다. 다시 붙으면 접속 직후 enable로 알린다

    async def _handle(self, request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=HEARTBEAT, max_msg_size=64 * 1024)
        await ws.prepare(request)
        if self._ws is not None:
            log.warning("판단이 이미 접속해 있어 새 접속을 거절함")
            await ws.close(code=1013, message=b"busy")
            return ws
        if not await self._hello(ws):
            await ws.close()
            return ws
        if self._ws is not None:    # hello를 기다리는 사이 다른 판단이 먼저 붙음
            await ws.close(code=1013, message=b"busy")
            return ws
        self._ws = ws
        self.ever_connected = True
        log.info("판단 연결")
        sender = None
        try:
            # 접속 직후 1회. 끊기면 자동 모드가 꺼지므로 항상 off다 (재접속만으로 출발하지 않음)
            if await self._send(ws, {"type": "enable", "on": self.auto}):
                sender = asyncio.create_task(self._sensor_loop(ws), name="relay_sensor")
                await self._receive(ws)
        finally:
            if self._ws is ws:
                self._drop("판단 연결 끊김")
            if sender:
                sender.cancel()
                await asyncio.gather(sender, return_exceptions=True)
            log.warning("판단 연결 종료")
        return ws

    async def _hello(self, ws: web.WebSocketResponse) -> bool:
        if not await self._send_hello(ws):
            return False
        try:
            m = await asyncio.wait_for(ws.receive(), HELLO_TIMEOUT)
        except asyncio.TimeoutError:
            m = None
        msg = decode(m.data) if m is not None and m.type == WSMsgType.TEXT else None
        if msg is None or msg["type"] != "hello" or msg.get("role") != "judge":
            log.warning("판단의 hello를 받지 못함")
            return False
        if msg.get("version") != self.version:
            log.error("규약 버전이 다름: 판단 %s, 서버 %s", msg.get("version"), self.version)
            return False
        return True

    async def _send_hello(self, ws: web.WebSocketResponse) -> bool:
        try:
            await ws.send_str(json.dumps({"type": "hello", "seq": 0, "t": time.time(),
                                          "role": "server", "version": self.version}))
            return True
        except (ConnectionError, RuntimeError):
            return False

    async def _receive(self, ws: web.WebSocketResponse) -> None:
        last_seq = -1
        async for m in ws:
            if self._ws is not ws:
                return
            msg = decode(m.data) if m.type == WSMsgType.TEXT else None
            if msg is None:
                log.warning("형식이 틀린 판단 메시지 무시")
                continue
            if msg["seq"] <= last_seq:
                log.warning("중복·역순 판단 메시지 무시: %s seq=%d", msg["type"], msg["seq"])
                continue
            if last_seq >= 0 and msg["seq"] > last_seq + 1:
                log.info("판단 메시지 손실 %d개", msg["seq"] - last_seq - 1)
            last_seq = msg["seq"]
            if msg["type"] == "cmd":
                self._on_cmd(msg)
            elif msg["type"] == "state":
                self.state, self._state_t = msg, time.monotonic()
            # frame_req는 pi-hub 4.9에서 처리한다

    def _on_cmd(self, msg: dict) -> None:
        v, w = msg.get("v"), msg.get("w")
        # 범위를 벗어나면 무시한다 [제안]. 계속되면 CMD_TIMEOUT으로 멈춘다
        if not (finite(v) and finite(w) and 0.0 <= v <= self.max_v and abs(w) <= MAX_W):
            log.warning("범위를 벗어난 cmd 무시: v=%s w=%s", v, w)
            return
        changed = (v, w) != self._cmd
        self._cmd, self._cmd_t = (float(v), float(w)), time.monotonic()
        if changed:
            self._wake.set()
