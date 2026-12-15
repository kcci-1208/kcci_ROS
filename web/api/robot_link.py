"""로봇 rosbridge 연결 (규약 A, 서버 쪽 클라이언트).

로봇(또는 가짜 로봇 tools/mock_robot)의 rosbridge에 접속해 `/scan_reliable`·`/odom`·`/safety_state`를
구독하고 최신 값과 받은 시각을 보관한다. `/cmd_vel_auto` 발행과 서비스 호출도 한다. 끊기면 다시 접속한다.
web 2.1에서 만들었고, 중계기(pi-hub 4.7)가 같은 모듈을 쓰도록 웹 API와 분리했다.
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from dataclasses import dataclass, field
from typing import Optional

import aiohttp

log = logging.getLogger("robot_link")

# 규약 A 초안 (docs/interfaces.md §2). 이름·타입이 바뀌면 여기만 고친다.
# 라이다는 /scan을 BEST_EFFORT로 내고 Foxy rosbridge는 RELIABLE로 구독해서 /scan을 받지 못한다.
# 로봇의 scan_relay가 같은 내용을 /scan_reliable(RELIABLE)로 다시 내고, 서버는 그것을 받는다 (12/15 실측, PR #51).
SCAN_TOPIC = "/scan_reliable"
TOPICS = {
    SCAN_TOPIC: "sensor_msgs/LaserScan",
    "/odom": "nav_msgs/Odometry",
    "/safety_state": "std_msgs/String",
}
# 규약 A: 10 Hz로 줄여 구독한다. 실측 /odom은 180~200 Hz라 줄이지 않으면 로봇 CPU·Wi-Fi 부하가 크다 (docs/baseline.md §1)
THROTTLE_MS = 100
SCAN_TIMEOUT = 0.5    # 규약 A-5: 스캔(SCAN_TOPIC)이 이만큼 없으면 로봇 끊김
CMD_TOPIC = "/cmd_vel_auto"
CMD_TYPE = "geometry_msgs/Twist"
SEND_TIMEOUT = 0.3   # [제안] 이 시간 안에 보내지 못한 명령은 버린다 (규약 A watchdog 0.5초보다 짧게)


class RobotUnavailable(Exception):
    """로봇이 응답하지 않음 (연결 없음, 시간 초과, 서비스 실패)."""


@dataclass
class Latest:
    msg: Optional[dict] = None
    t: Optional[float] = None  # 받은 시각 (time.monotonic)


@dataclass
class RobotLink:
    url: str = "ws://127.0.0.1:9090"   # [미정] 로봇 rosbridge 주소·포트는 규약 A [결정 필요]
    retry_s: float = 1.0                # pi-hub spec: 1초마다 재접속
    connect_timeout_s: float = 1.0      # [제안] 접속 시도 1번의 제한 시간. 꺼진 로봇 때문에 재접속이 밀리지 않게 한다
    heartbeat_s: float = 1.0            # [제안] 이 시간 동안 조용하면 ping. 절반 시간 안에 답이 없으면 끊고 재접속
    stale_s: float = 1.0                # [제안] 이 시간 동안 값이 안 오면 끊김(lost)으로 본다 (스캔은 SCAN_TIMEOUT)
    latest: dict = field(default_factory=lambda: {t: Latest() for t in TOPICS})
    connected: bool = False
    ever_connected: bool = False
    _task: Optional[asyncio.Task] = None
    _session: Optional[aiohttp.ClientSession] = None
    _ws: Optional[aiohttp.ClientWebSocketResponse] = None
    _pending: dict = field(default_factory=dict)  # call_service id → Future
    _next_id: int = 0
    _ready: bool = False  # /cmd_vel_auto advertise를 마쳤는가

    # ---- 실행 ----
    async def start(self) -> None:
        self._session = aiohttp.ClientSession()
        self._task = asyncio.create_task(self._run(), name="robot_link")

    async def stop(self) -> None:
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
        if self._session:
            await self._session.close()
        self.connected = False

    async def _run(self) -> None:
        while True:
            started = time.monotonic()
            try:
                async with asyncio.timeout(self.connect_timeout_s):
                    conn = await self._session.ws_connect(self.url, heartbeat=self.heartbeat_s)
                async with conn as ws:
                    self._ws = ws
                    self.connected = self.ever_connected = True
                    log.info("로봇 연결: %s", self.url)
                    for topic, typ in TOPICS.items():
                        await ws.send_str(json.dumps({"op": "subscribe", "topic": topic, "type": typ,
                                                      "throttle_rate": THROTTLE_MS}))
                    await ws.send_str(json.dumps({"op": "advertise", "topic": CMD_TOPIC, "type": CMD_TYPE}))
                    self._ready = True      # 여기부터 명령을 보낼 수 있다
                    async for m in ws:
                        if m.type == aiohttp.WSMsgType.TEXT:
                            self._on_text(m.data)
                        elif m.type in (aiohttp.WSMsgType.ERROR, aiohttp.WSMsgType.CLOSED):
                            break
            except asyncio.CancelledError:
                raise
            except (aiohttp.ClientError, OSError) as e:
                log.debug("로봇 접속 실패: %s", e)
            finally:
                self._ws = None
                self._ready = False
                self._fail_pending("로봇 연결 끊김")
            if self.connected:
                log.warning("로봇 연결 끊김, %.1f초마다 재접속", self.retry_s)
            self.connected = False
            # 시도를 시작한 때부터 세어 시도 간격을 retry_s로 맞춘다
            await asyncio.sleep(max(0.0, started + self.retry_s - time.monotonic()))

    def _fail_pending(self, reason: str) -> None:
        for fut in self._pending.values():
            if not fut.done():
                fut.set_exception(RobotUnavailable(reason))
        self._pending.clear()

    def _on_text(self, data: str) -> None:
        try:
            m = json.loads(data)
        except ValueError:
            return
        if m.get("op") == "publish" and m.get("topic") in self.latest:
            self.latest[m["topic"]] = Latest(m.get("msg"), time.monotonic())
        elif m.get("op") == "service_response":
            fut = self._pending.pop(m.get("id"), None)
            if fut and not fut.done():
                fut.set_result(m)
        elif m.get("op") == "status" and m.get("level") == "error":
            log.warning("rosbridge 오류: %s", m.get("msg"))

    # ---- 서비스 호출 ----
    async def call_service(self, service: str, args: dict, timeout_s: float) -> dict:
        """rosbridge `call_service`를 보내고 같은 id의 `service_response`를 기다린다.

        `values`를 돌려준다. 연결 없음·시간 초과·`result:false`는 RobotUnavailable.
        """
        ws = self._ws
        if ws is None or ws.closed:
            raise RobotUnavailable("로봇 연결 없음")
        self._next_id += 1
        op_id = f"srv-{self._next_id}"
        fut = asyncio.get_running_loop().create_future()
        self._pending[op_id] = fut
        try:
            await ws.send_str(json.dumps({"op": "call_service", "id": op_id,
                                          "service": service, "args": args}))
            resp = await asyncio.wait_for(fut, timeout_s)
        except asyncio.TimeoutError:
            raise RobotUnavailable(f"{service} 응답 없음 ({timeout_s}초)") from None
        except (aiohttp.ClientError, ConnectionError) as e:
            raise RobotUnavailable(f"{service} 전송 실패: {e}") from None
        finally:
            self._pending.pop(op_id, None)
        if not resp.get("result"):
            raise RobotUnavailable(f"{service} 실패: {resp.get('values')}")
        return resp.get("values") or {}

    # ---- 주행 명령 ----
    async def send_cmd(self, v: float, w: float) -> bool:
        """`/cmd_vel_auto`에 속도를 1회 발행한다. 연결이 없거나 제때 보내지 못하면 False."""
        ws = self._ws
        if ws is None or ws.closed or not self._ready:
            return False
        msg = {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}
        try:
            await asyncio.wait_for(ws.send_str(json.dumps(
                {"op": "publish", "topic": CMD_TOPIC, "msg": msg})), SEND_TIMEOUT)
            return True
        except (asyncio.TimeoutError, aiohttp.ClientError, ConnectionError) as e:
            log.warning("로봇에 명령을 보내지 못함 (%s)", type(e).__name__)
            return False

    # ---- 상태 읽기 ----
    def fresh(self, topic: str) -> bool:
        t = self.latest[topic].t
        limit = SCAN_TIMEOUT if topic == SCAN_TOPIC else self.stale_s
        return t is not None and time.monotonic() - t <= limit

    def sensor_state(self, topic: str) -> str:
        """규약 C `sensors` 값: ok / lost / none"""
        if self.latest[topic].t is None:
            return "none"
        return "ok" if self.connected and self.fresh(topic) else "lost"

    def link_state(self) -> str:
        """규약 C `links.pi1_robot` 값: ok / lost / none. 연결이 끊기거나 스캔이 0.5초 없으면 lost"""
        if self.connected and self.fresh(SCAN_TOPIC):
            return "ok"
        return "lost" if self.ever_connected else "none"

    def odom(self) -> Optional[dict]:
        """규약 C `odom` 형식 {x, y, yaw, v, w}. 값이 없으면 None"""
        msg = self.latest["/odom"].msg
        if not msg:
            return None
        try:
            p = msg["pose"]["pose"]["position"]
            q = msg["pose"]["pose"]["orientation"]
            tw = msg["twist"]["twist"]
            yaw = math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]),
                             1 - 2 * (q["y"] ** 2 + q["z"] ** 2))
            return {"x": round(p["x"], 3), "y": round(p["y"], 3), "yaw": round(yaw, 3),
                    "v": round(tw["linear"]["x"], 3), "w": round(tw["angular"]["z"], 3)}
        except (KeyError, TypeError):
            return None

    def safety(self) -> Optional[str]:
        """`/safety_state`의 mode. [미정] 메시지 형식은 safety 1.1(규약 A)에서 확정"""
        msg = self.latest["/safety_state"].msg
        if not msg:
            return None
        try:
            return json.loads(msg["data"]).get("mode")
        except (KeyError, TypeError, ValueError):
            return None
