#!/usr/bin/env python3
"""가짜 로봇 (web 1.2): 로봇의 rosbridge를 흉내 내는 WebSocket 서버.

서버(파이1) 코드를 로봇 없이 개발·시험하기 위한 도구다. rosbridge v2 프로토콜 중
규약 A(docs/interfaces.md §2, v0.1 초안)에 필요한 부분만 구현한다.

- 로봇 -> 서버: /odom, /safety_state (구독하면 기본 10 Hz로 발행), /scan_reliable (기본 7.6 Hz, 12/12 실측)
  실제 로봇은 라이다 /scan을 scan_relay가 /scan_reliable로 다시 내고 서버는 그것만 받는다(12/15).
- 서버 -> 로봇: /cmd_vel_auto 토픽, /estop 서비스 (받은 내용을 기록)

[제안] 시뮬레이션 (기본 켜짐, --no-sim 으로 끔)
- /safety_state 의 mode: boot -> ok, 명령이 끊기면 timeout,
  /estop true 를 받으면 estop (false 가 올 때까지 명령 무시)
- 받은 속도로 /odom 위치를 적분하고, 가상 복도 벽까지의 거리로 /scan_reliable 을 만든다.

[미정] 값은 모두 실행 옵션으로 바꿀 수 있다. 자세한 내용은 같은 폴더의 README.md.
"""
from __future__ import annotations

import argparse
import asyncio
import collections
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import websockets

SCAN_TOPIC = "/scan_reliable"  # 규약 A: 서버가 받는 스캔 (로봇 scan_relay가 /scan을 다시 발행)
ODOM_TOPIC = "/odom"
SAFETY_TOPIC = "/safety_state"
CMD_TOPIC = "/cmd_vel_auto"
ESTOP_SERVICE = "/estop"

# 가짜 로봇이 발행하는 토픽과 타입 (규약 A)
PUBLISHED_TOPICS = {
    SCAN_TOPIC: "sensor_msgs/LaserScan",
    ODOM_TOPIC: "nav_msgs/Odometry",
    SAFETY_TOPIC: "std_msgs/String",
}
# 가짜 로봇이 받는 토픽과 서비스 (규약 A)
RECEIVED_TOPICS = {CMD_TOPIC: "geometry_msgs/Twist"}
SERVICES = {ESTOP_SERVICE: "std_srvs/SetBool"}


@dataclass
class Config:
    host: str = "127.0.0.1"
    port: int = 9090             # [제안] rosbridge 기본 포트. 실제 포트는 규약 A [결정 필요]
    rate_hz: float = 10.0        # 규약 A 초안: 10 Hz
    scan_rate_hz: float = 7.6    # 로봇 실측 (docs/baseline.md §1). 라이다가 10 Hz보다 느리다
    scan_gap: Optional[tuple[float, float]] = None  # (주기, 길이) 초. 실측된 스캔 끊김 흉내
    cmd_timeout_s: float = 0.5   # 원본 stella_safety timeout_s
    max_linear: float = 0.2      # [미정] 0.2 m/s 제안
    max_angular: float = 1.5     # 원본 max_angular
    scan_points: int = 719       # 12/23 로봇 녹화 실측. 각도 -π~π, 간격 2π/719
    range_min: float = 0.01      # 12/23 로봇 녹화의 메시지 값
    range_max: float = 16.0      # 12/23 로봇 녹화의 메시지 값
    blind_m: float = 0.12        # 이보다 가까우면 측정 안 됨. 녹화에 0.12 m 미만인 값이 없다
    front_wall_m: float = 2.0    # [제안] 가상 복도: 시작 위치에서 앞 벽까지
    half_width_m: float = 0.8    # [제안] 가상 복도: 가운데에서 양옆 벽까지
    simulate: bool = True        # [제안] mode 변화·odom 적분
    scan_file: Optional[Path] = None  # 녹화한 LaserScan 메시지 (JSON Lines)
    odom_file: Optional[Path] = None  # 녹화한 Odometry 메시지 (JSON Lines)


class Recorder:
    """받은 명령과 상태 변화를 JSON Lines 로 기록한다 (완료 기준: 호출 기록)."""

    def __init__(self, path: Optional[Path] = None, echo: bool = True, keep: int = 1000):
        self._file = open(path, "a", encoding="utf-8") if path else None
        self._echo = echo
        self.events: collections.deque[dict] = collections.deque(maxlen=keep)

    def record(self, event: str, **data: Any) -> None:
        entry = {"t": round(time.time(), 3), "event": event, **data}
        self.events.append(entry)
        line = json.dumps(entry, ensure_ascii=False)
        if self._echo:
            print(line, flush=True)
        if self._file:
            self._file.write(line + "\n")
            self._file.flush()

    def close(self) -> None:
        if self._file:
            self._file.close()
            self._file = None


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _stamp(t: float) -> dict:
    sec = int(t)
    return {"sec": sec, "nanosec": int((t - sec) * 1e9)}


def _load_jsonl(path: Optional[Path]) -> list[dict]:
    if not path:
        return []
    with open(path, encoding="utf-8") as f:
        msgs = [json.loads(line) for line in f if line.strip()]
    if not msgs:
        raise ValueError(f"녹화 파일이 비어 있음: {path}")
    return msgs


class FakeRobot:
    """로봇 한 대의 상태. 여러 접속이 같은 로봇을 공유한다."""

    def __init__(self, cfg: Config, rec: Recorder):
        self.cfg = cfg
        self.rec = rec
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0            # 실제로 내보내는 속도 (제한 적용 후)
        self._cmd_v = self._cmd_w = 0.0  # 마지막으로 받은 명령 (제한 적용 후)
        self._last_cmd: Optional[float] = None  # time.monotonic()
        self.estop = False
        self.mode = "boot" if cfg.simulate else "ok"
        self._last_step = self._started = time.monotonic()
        self._scan_replay = _load_jsonl(cfg.scan_file)
        self._odom_replay = _load_jsonl(cfg.odom_file)
        self._scan_i = self._odom_i = 0

    # ---- 서버에서 온 명령 ----
    def on_cmd(self, msg: dict) -> None:
        lin = float(msg.get("linear", {}).get("x", 0.0))
        ang = float(msg.get("angular", {}).get("z", 0.0))
        v = _clamp(lin, self.cfg.max_linear)
        w = _clamp(ang, self.cfg.max_angular)
        ignored = self.cfg.simulate and self.estop
        self.rec.record("cmd_vel_auto", v=lin, w=ang, v_limited=v, w_limited=w, ignored=ignored)
        if ignored:
            return
        self._cmd_v, self._cmd_w = v, w
        self._last_cmd = time.monotonic()

    def on_estop(self, on: bool) -> tuple[bool, str]:
        self.estop = on
        if on:
            self._cmd_v = self._cmd_w = 0.0
        self.rec.record("estop", data=on)
        return True, "estop on" if on else "estop off"

    # ---- 상태 갱신 ----
    def last_cmd_age(self) -> Optional[float]:
        if self._last_cmd is None:
            return None
        return round(time.monotonic() - self._last_cmd, 3)

    def step(self) -> None:
        now = time.monotonic()
        dt = now - self._last_step
        self._last_step = now
        if not self.cfg.simulate:
            return
        age = self.last_cmd_age()
        if self.estop:
            mode = "estop"
        elif age is None:
            mode = "boot"
        elif age > self.cfg.cmd_timeout_s:
            mode = "timeout"
        else:
            mode = "ok"
        if mode != self.mode:
            self.rec.record("mode", mode=mode, prev=self.mode)
            self.mode = mode
        self.v, self.w = (self._cmd_v, self._cmd_w) if mode == "ok" else (0.0, 0.0)
        # odom 적분. 가상 복도 밖으로 나가지 않게 막는다 (충돌 표현 아님).
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))
        margin = 0.05
        self.x = min(self.x + self.v * math.cos(self.yaw) * dt, self.cfg.front_wall_m - margin)
        limit = self.cfg.half_width_m - margin
        self.y = max(-limit, min(limit, self.y + self.v * math.sin(self.yaw) * dt))

    async def run(self) -> None:
        period = 1.0 / self.cfg.rate_hz
        while True:
            self.step()
            await asyncio.sleep(period)

    # ---- 발행 메시지 ----
    def _ray(self, angle: float) -> float:
        """가상 복도(양옆 벽 y=±half_width, 앞 벽 x=front_wall)까지의 거리. 측정 안 됨은 실제 라이다처럼 0."""
        a = self.yaw + angle
        dx, dy = math.cos(a), math.sin(a)
        hits = []
        if dx > 1e-9:
            hits.append((self.cfg.front_wall_m - self.x) / dx)
        if dy > 1e-9:
            hits.append((self.cfg.half_width_m - self.y) / dy)
        elif dy < -1e-9:
            hits.append((-self.cfg.half_width_m - self.y) / dy)
        d = min((h for h in hits if h > 0), default=None)
        if d is None or not max(self.cfg.blind_m, self.cfg.range_min) <= d <= self.cfg.range_max:
            return 0.0
        return round(d, 3)

    def scan_paused(self) -> bool:
        """라이다 끊김 중인가. 주기의 마지막 구간에서 끊긴다(시작 직후에는 정상)."""
        if not self.cfg.scan_gap:
            return False
        every, length = self.cfg.scan_gap
        return (time.monotonic() - self._started) % every >= every - length

    def scan_msg(self) -> dict:
        if self._scan_replay:
            msg = json.loads(json.dumps(self._scan_replay[self._scan_i]))
            self._scan_i = (self._scan_i + 1) % len(self._scan_replay)
            msg.setdefault("header", {})["stamp"] = _stamp(time.time())
            return msg
        n = self.cfg.scan_points
        inc = 2 * math.pi / n
        angle_min = -math.pi  # 12/23 로봇 녹화와 같음. 각도 0 이 로봇 앞, 반시계가 +
        return {
            "header": {"stamp": _stamp(time.time()), "frame_id": "base_scan"},
            "angle_min": angle_min,
            "angle_max": math.pi,
            "angle_increment": inc,
            "time_increment": 0.0,
            "scan_time": 1.0 / self.cfg.scan_rate_hz,
            "range_min": self.cfg.range_min,
            "range_max": self.cfg.range_max,
            "ranges": [self._ray(angle_min + i * inc) for i in range(n)],
            "intensities": [],
        }

    def odom_msg(self) -> dict:
        if self._odom_replay:
            msg = json.loads(json.dumps(self._odom_replay[self._odom_i]))
            self._odom_i = (self._odom_i + 1) % len(self._odom_replay)
            msg.setdefault("header", {})["stamp"] = _stamp(time.time())
            return msg
        zero36 = [0.0] * 36
        return {
            "header": {"stamp": _stamp(time.time()), "frame_id": "odom"},
            "child_frame_id": "base_footprint",
            "pose": {
                "pose": {
                    "position": {"x": round(self.x, 4), "y": round(self.y, 4), "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0,
                                    "z": math.sin(self.yaw / 2), "w": math.cos(self.yaw / 2)},
                },
                "covariance": zero36,
            },
            "twist": {
                "twist": {"linear": {"x": self.v, "y": 0.0, "z": 0.0},
                          "angular": {"x": 0.0, "y": 0.0, "z": self.w}},
                "covariance": zero36,
            },
        }

    def safety_msg(self) -> dict:
        state = {"mode": self.mode, "v": self.v, "w": self.w, "last_cmd_age": self.last_cmd_age()}
        return {"data": json.dumps(state)}

    def build(self, topic: str) -> dict:
        return {SCAN_TOPIC: self.scan_msg, ODOM_TOPIC: self.odom_msg,
                SAFETY_TOPIC: self.safety_msg}[topic]()


class Session:
    """서버(클라이언트) 접속 하나. rosbridge v2 op 일부를 처리한다."""

    def __init__(self, ws, robot: FakeRobot, rec: Recorder, cfg: Config):
        self.ws = ws
        self.robot = robot
        self.rec = rec
        self.cfg = cfg
        self.subs: dict[str, dict] = {}  # topic -> {"period": s, "next": monotonic}
        self.advertised: set[str] = set()
        self.peer = str(getattr(ws, "remote_address", ""))

    async def run(self) -> None:
        self.rec.record("connect", peer=self.peer)
        publisher = asyncio.create_task(self._publish_loop())
        try:
            async for raw in self.ws:
                await self._handle(raw)
        except websockets.ConnectionClosed:
            pass
        finally:
            publisher.cancel()
            self.rec.record("disconnect", peer=self.peer)

    async def _send(self, obj: dict) -> None:
        await self.ws.send(json.dumps(obj))

    async def _error(self, text: str, op_id: Any = None) -> None:
        # rosbridge 기본 상태 수준(error)처럼 오류만 클라이언트에 보낸다.
        self.rec.record("status", level="error", msg=text)
        msg = {"op": "status", "level": "error", "msg": text}
        if op_id is not None:
            msg["id"] = op_id
        await self._send(msg)

    def _warn(self, text: str) -> None:
        self.rec.record("status", level="warning", msg=text)

    async def _handle(self, raw: Any) -> None:
        try:
            m = json.loads(raw)
            op = m["op"]
        except (ValueError, TypeError, KeyError):
            await self._error("JSON 형식이 아니거나 op 가 없음")
            return
        handler = {
            "subscribe": self._subscribe,
            "unsubscribe": self._unsubscribe,
            "advertise": self._advertise,
            "unadvertise": self._unadvertise,
            "publish": self._publish,
            "call_service": self._call_service,
        }.get(op)
        if handler is None:
            await self._error(f"가짜 로봇이 지원하지 않는 op: {op}", m.get("id"))
            return
        await handler(m)

    async def _subscribe(self, m: dict) -> None:
        topic, typ = m.get("topic"), m.get("type")
        if topic not in PUBLISHED_TOPICS:
            await self._error(f"가짜 로봇이 발행하지 않는 토픽: {topic}", m.get("id"))
            return
        if typ and typ != PUBLISHED_TOPICS[topic]:
            await self._error(f"{topic} 타입 불일치: {typ} (실제 {PUBLISHED_TOPICS[topic]})", m.get("id"))
            return
        if m.get("compression", "none") != "none":
            self._warn(f"compression={m['compression']} 은 지원하지 않아 무시함")
        throttle_ms = float(m.get("throttle_rate", 0) or 0)
        rate = self.cfg.scan_rate_hz if topic == SCAN_TOPIC else self.cfg.rate_hz
        period = max(1.0 / rate, throttle_ms / 1000.0)
        self.subs[topic] = {"period": period, "next": time.monotonic()}
        self.rec.record("subscribe", topic=topic, throttle_rate=throttle_ms, peer=self.peer)

    async def _unsubscribe(self, m: dict) -> None:
        topic = m.get("topic")
        self.subs.pop(topic, None)
        self.rec.record("unsubscribe", topic=topic, peer=self.peer)

    async def _advertise(self, m: dict) -> None:
        topic, typ = m.get("topic"), m.get("type")
        if topic not in RECEIVED_TOPICS:
            self._warn(f"가짜 로봇이 받지 않는 토픽 advertise: {topic}")
        elif typ and typ != RECEIVED_TOPICS[topic]:
            await self._error(f"{topic} 타입 불일치: {typ} (실제 {RECEIVED_TOPICS[topic]})", m.get("id"))
            return
        self.advertised.add(topic)
        self.rec.record("advertise", topic=topic, type=typ, peer=self.peer)

    async def _unadvertise(self, m: dict) -> None:
        self.advertised.discard(m.get("topic"))
        self.rec.record("unadvertise", topic=m.get("topic"), peer=self.peer)

    async def _publish(self, m: dict) -> None:
        topic = m.get("topic")
        if topic != CMD_TOPIC:
            self._warn(f"가짜 로봇이 받지 않는 토픽 publish: {topic}")
            return
        if topic not in self.advertised:
            self._warn(f"{topic} 를 advertise 없이 publish 함 (실제 rosbridge 동작은 실측 필요)")
        self.robot.on_cmd(m.get("msg") or {})

    async def _call_service(self, m: dict) -> None:
        service, op_id = m.get("service"), m.get("id")
        response: dict = {"op": "service_response", "service": service}
        if op_id is not None:
            response["id"] = op_id
        if service != ESTOP_SERVICE:
            self.rec.record("call_service", service=service, result=False)
            response.update(result=False, values=f"가짜 로봇에 없는 서비스: {service}")
        else:
            data = (m.get("args") or {}).get("data")
            if not isinstance(data, bool):
                self.rec.record("call_service", service=service, result=False, args=m.get("args"))
                response.update(result=False, values="args.data 는 true/false 여야 함")
            else:
                success, message = self.robot.on_estop(data)
                response.update(result=True, values={"success": success, "message": message})
        await self._send(response)

    async def _publish_loop(self) -> None:
        tick = 1.0 / self.cfg.rate_hz
        try:
            while True:
                now = time.monotonic()
                for topic, sub in list(self.subs.items()):
                    if now >= sub["next"]:
                        sub["next"] = max(sub["next"] + sub["period"], now)
                        if topic == SCAN_TOPIC and self.robot.scan_paused():
                            continue
                        await self._send({"op": "publish", "topic": topic,
                                          "msg": self.robot.build(topic)})
                await asyncio.sleep(tick / 2)
        except websockets.ConnectionClosed:
            return


async def start(cfg: Config, rec: Recorder):
    """가짜 로봇을 시작한다. (server, robot, 상태 갱신 task) 를 돌려준다."""
    robot = FakeRobot(cfg, rec)
    stepper = asyncio.create_task(robot.run())

    async def handler(ws, *_):
        await Session(ws, robot, rec, cfg).run()

    server = await websockets.serve(handler, cfg.host, cfg.port)
    return server, robot, stepper


def scan_gap(text: str) -> tuple[float, float]:
    """'주기:길이' (초). 예: 60:7"""
    every, length = (float(x) for x in text.split(":"))
    if not 0 < length < every:
        raise ValueError
    return every, length


def parse_args(argv: Optional[list[str]] = None) -> tuple[Config, Optional[Path], bool]:
    d = Config()
    p = argparse.ArgumentParser(description="가짜 로봇: rosbridge v2 흉내 (web 1.2)")
    p.add_argument("--host", default=d.host, help="기다릴 주소 (다른 장치에서 접속하려면 0.0.0.0)")
    p.add_argument("--port", type=int, default=d.port)
    p.add_argument("--rate", type=float, default=d.rate_hz, help="/odom·/safety_state 발행 주기 Hz")
    p.add_argument("--scan-rate", type=float, default=d.scan_rate_hz, help="/scan_reliable 발행 주기 Hz (실측 7.6)")
    p.add_argument("--scan-gap", type=scan_gap, metavar="주기:길이",
                   help="/scan_reliable 끊김 흉내(초). 예: 60:7 은 60초마다 7초 끊김 (실측: 몇 분에 한 번 약 7초)")
    p.add_argument("--cmd-timeout", type=float, default=d.cmd_timeout_s)
    p.add_argument("--max-linear", type=float, default=d.max_linear)
    p.add_argument("--max-angular", type=float, default=d.max_angular)
    p.add_argument("--scan-points", type=int, default=d.scan_points)
    p.add_argument("--range-min", type=float, default=d.range_min)
    p.add_argument("--range-max", type=float, default=d.range_max)
    p.add_argument("--front-wall", type=float, default=d.front_wall_m)
    p.add_argument("--half-width", type=float, default=d.half_width_m)
    p.add_argument("--no-sim", action="store_true", help="mode 변화·odom 적분을 끔 (완료 기준 기능만)")
    p.add_argument("--scan-file", type=Path, help="녹화한 LaserScan 메시지 JSON Lines")
    p.add_argument("--odom-file", type=Path, help="녹화한 Odometry 메시지 JSON Lines")
    p.add_argument("--log", type=Path, help="기록을 덧붙일 JSON Lines 파일 (저장소 밖 경로 권장)")
    p.add_argument("--quiet", action="store_true", help="기록을 화면에 출력하지 않음")
    a = p.parse_args(argv)
    cfg = Config(host=a.host, port=a.port, rate_hz=a.rate,
                 scan_rate_hz=a.scan_rate, scan_gap=a.scan_gap, cmd_timeout_s=a.cmd_timeout,
                 max_linear=a.max_linear, max_angular=a.max_angular, scan_points=a.scan_points,
                 range_min=a.range_min, range_max=a.range_max, front_wall_m=a.front_wall,
                 half_width_m=a.half_width, simulate=not a.no_sim,
                 scan_file=a.scan_file, odom_file=a.odom_file)
    return cfg, a.log, not a.quiet


async def _main(cfg: Config, rec: Recorder) -> None:
    server, _, _ = await start(cfg, rec)
    port = server.sockets[0].getsockname()[1]
    rec.record("start", host=cfg.host, port=port, simulate=cfg.simulate)
    await asyncio.Future()


def main() -> None:
    cfg, log_path, echo = parse_args()
    rec = Recorder(log_path, echo=echo)
    try:
        asyncio.run(_main(cfg, rec))
    except KeyboardInterrupt:
        pass
    finally:
        rec.close()


if __name__ == "__main__":
    main()
