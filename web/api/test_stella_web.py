"""web 2.1 시험: 가짜 로봇(tools/mock_robot)을 띄우고 `GET /api/status`를 확인한다.

실행 (저장소 루트에서): python -m unittest discover -s web/api -v
"""
from __future__ import annotations

import asyncio
import base64
import hashlib
import json
import math
import re
import sys
import time
import unittest
from pathlib import Path

from aiohttp.test_utils import TestClient, TestServer
from yarl import URL

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "tools" / "mock_robot"))
import mock_robot as mr  # noqa: E402
from robot_link import SCAN_TOPIC, RobotLink  # noqa: E402
from stella_web import create_app  # noqa: E402

STALE = 0.3
TOKEN = "test-token"  # 시험용 값
AUTH = {"Authorization": f"Bearer {TOKEN}"}


async def stuck_robot(handshake: bool):
    """갑자기 전원이 꺼진 로봇 흉내. TCP는 받지만 답(ping 포함)이 없다.

    handshake=True면 WebSocket 접속까지는 받아 준다. (서버, 접속 시각 목록)을 돌려준다.
    """
    times = []

    async def on_client(reader, writer):
        times.append(time.monotonic())
        try:
            head = (await reader.readuntil(b"\r\n\r\n")).decode()
            if handshake:
                key = re.search(r"Sec-WebSocket-Key: (\S+)", head, re.I).group(1)
                accept = base64.b64encode(hashlib.sha1(
                    (key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
                writer.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                              f"Connection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\n\r\n").encode())
            while await reader.read(4096):
                pass
        except (ConnectionError, asyncio.IncompleteReadError):
            pass
        finally:
            writer.close()
    return await asyncio.start_server(on_client, "127.0.0.1", 0), times


class StatusTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.mock = None
        self.port = None
        await self.start_mock()

    async def asyncTearDown(self):
        if hasattr(self, "client"):
            await self.client.close()
        await self.stop_mock()

    # ---- 도움 함수 ----
    async def start_mock(self, port: int = 0, rate_hz: float = 10.0):
        cfg = mr.Config(port=port, rate_hz=rate_hz)
        server, robot, stepper = await mr.start(cfg, mr.Recorder(echo=False))
        self.mock = (server, stepper)
        self.robot = robot
        self.port = server.sockets[0].getsockname()[1]

    async def stop_mock(self):
        if self.mock:
            server, stepper = self.mock
            server.close()
            await server.wait_closed()
            stepper.cancel()
            self.mock = None

    async def open_web(self, url: str):
        link = RobotLink(url=url, retry_s=0.1, stale_s=STALE)
        self.client = TestClient(TestServer(create_app(link, TOKEN, estop_timeout_s=0.3)))
        await self.client.start_server()
        self.link = link

    async def estop(self, body, headers=AUTH):
        kw = {"json": body} if not isinstance(body, str) else {"data": body}
        return await self.client.post("/api/estop", headers=headers, **kw)

    async def status(self) -> dict:
        r = await self.client.get("/api/status", headers=AUTH)
        self.assertEqual(r.status, 200)
        return await r.json()

    async def wait_for(self, pred, timeout=3.0) -> dict:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            s = await self.status()
            if pred(s):
                return s
            await asyncio.sleep(0.05)
        self.fail(f"기다린 상태가 오지 않음: {s}")

    # ---- 시험 ----
    async def test_status_has_mock_robot_values(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        s = await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok"
                                and s["sensors"]["scan"] == "ok" and s["sensors"]["odom"] == "ok")
        self.assertEqual(set(s), {"auto", "odom", "safety", "links", "sensors"})
        self.assertEqual(set(s["odom"]), {"x", "y", "yaw", "v", "w"})
        self.assertIn(s["safety"], {"boot", "ok", "timeout", "estop"})
        self.assertEqual(s["links"], {"pc_pi1": "ok", "pi1_robot": "ok", "pi1_pi2": "none"})
        self.assertEqual(s["sensors"]["camera"], "none")
        self.assertFalse(s["auto"]["enabled"])

    async def test_no_robot(self):
        await self.stop_mock()
        await self.open_web("ws://127.0.0.1:1")  # 아무도 듣지 않는 주소
        await asyncio.sleep(0.3)
        s = await self.status()
        self.assertEqual(s["links"]["pi1_robot"], "none")
        self.assertEqual(s["sensors"]["scan"], "none")
        self.assertIsNone(s["odom"])
        self.assertEqual(s["safety"], "unknown")

    async def test_robot_lost_and_reconnect(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok")
        port = self.port
        await self.stop_mock()
        s = await self.wait_for(lambda s: s["links"]["pi1_robot"] == "lost")
        self.assertEqual(s["sensors"]["scan"], "lost")
        self.assertEqual(s["safety"], "unknown")
        await self.start_mock(port)
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok")

    # ---- pi-hub 4.4 끊김 감지·재연결 ----
    async def check_stuck_robot(self, handshake: bool, min_gap: float, max_gap: float):
        await self.stop_mock()
        srv, times = await stuck_robot(handshake)
        try:
            link = RobotLink(url=f"ws://127.0.0.1:{srv.sockets[0].getsockname()[1]}", retry_s=0.4,
                             connect_timeout_s=0.4, heartbeat_s=0.4)
            await link.start()
            await asyncio.sleep(2.5)
            await asyncio.wait_for(link.stop(), 1.0)
            gaps = [b - a for a, b in zip(times, times[1:])]
            self.assertGreaterEqual(len(gaps), 2, times)
            for g in gaps:
                self.assertTrue(min_gap <= g <= max_gap, gaps)
        finally:
            srv.close()
            await srv.wait_closed()

    async def test_reconnects_when_robot_goes_silent(self):
        """접속한 뒤 로봇 전원이 꺼진 경우: ping에 답이 없으면(0.4+0.2초) 끊고 다시 접속한다."""
        await self.check_stuck_robot(handshake=True, min_gap=0.5, max_gap=0.9)

    async def test_connect_attempts_do_not_pile_up(self):
        """접속 요청에 답이 없어도 정한 간격(0.4초)마다 시도한다."""
        await self.check_stuck_robot(handshake=False, min_gap=0.3, max_gap=0.6)

    async def test_lidar_only_loss(self):
        """라이다만 끊기면 로봇 구간은 lost, 안전 상태와 odom은 계속 보인다."""
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok" and s["sensors"]["odom"] == "ok")
        self.robot.on_estop(True)
        on_text = self.link._on_text
        self.link._on_text = lambda d: None if f'"{SCAN_TOPIC}"' in d else on_text(d)
        t = time.monotonic()
        s = await self.wait_for(lambda s: s["links"]["pi1_robot"] == "lost")
        self.assertTrue(0.3 <= time.monotonic() - t <= 0.8)
        self.assertEqual(s["sensors"], {"scan": "lost", "odom": "ok", "camera": "none"})
        self.assertEqual(s["safety"], "estop")
        self.link._on_text = on_text
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok")

    async def test_fast_topics_are_throttled(self):
        """로봇이 100 Hz로 발행해도 규약 A의 10 Hz로 줄여 받는다 (실제 /odom은 180~200 Hz)."""
        await self.stop_mock()
        await self.start_mock(rate_hz=100.0)
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        await self.wait_for(lambda s: s["sensors"]["odom"] == "ok")
        counts = dict.fromkeys(self.link.latest, 0)
        on_text = self.link._on_text

        def counting(data):
            counts[json.loads(data)["topic"]] += 1
            on_text(data)
        self.link._on_text = counting
        await asyncio.sleep(1.0)
        for topic, n in counts.items():
            self.assertTrue(5 <= n <= 12, f"{topic}: 1초에 {n}개")

    async def test_unknown_path_404(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        r = await self.client.get("/api/nothing", headers=AUTH)
        self.assertEqual(r.status, 404)

    # ---- web 2.2 토큰 인증 ----
    async def test_auth_rejects_missing_or_wrong_token(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        for headers in ({}, {"Authorization": "Bearer wrong"}, {"Authorization": TOKEN},
                        {"Authorization": f"Basic {TOKEN}"}, {"Authorization": "Bearer "}):
            r = await self.client.get("/api/status", headers=headers)
            self.assertEqual(r.status, 401, headers)
            self.assertEqual(await r.json(), {"error": "unauthorized"})
        # 없는 경로도 토큰 확인이 먼저 (경로 존재 여부를 알려 주지 않음)
        r = await self.client.get("/api/nothing")
        self.assertEqual(r.status, 401)

    async def test_auth_accepts_right_token(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        r = await self.client.get("/api/status", headers=AUTH)
        self.assertEqual(r.status, 200)

    # ---- web 2.5 비상정지 ----
    async def test_estop_engage_and_release(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok")
        r = await self.estop({"engage": True})
        self.assertEqual(r.status, 200)
        self.assertEqual(await r.json(), {"engaged": True})
        self.assertTrue(self.robot.estop)
        await self.wait_for(lambda s: s["safety"] == "estop")
        r = await self.estop({"engage": False})
        self.assertEqual(r.status, 200)
        self.assertEqual(await r.json(), {"engaged": False})
        self.assertFalse(self.robot.estop)
        await self.wait_for(lambda s: s["safety"] != "estop")

    # ---- web 5.1 이벤트 로그 ----
    async def log(self) -> list:
        r = await self.client.get("/api/log", headers=AUTH)
        self.assertEqual(r.status, 200)
        return await r.json()

    async def test_event_log_keeps_loss_and_estop(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok")
        port = self.port
        await self.stop_mock()
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "lost")
        await self.start_mock(port)
        await self.wait_for(lambda s: s["links"]["pi1_robot"] == "ok")
        await self.estop({"engage": True})
        events = await self.log()
        msgs = [e["msg"] for e in events]
        self.assertTrue(all(set(e) == {"t", "msg"} for e in events), events)     # 규약 C 모양 그대로
        self.assertEqual([e["t"] for e in events], sorted(e["t"] for e in events))
        self.assertTrue(any("로봇 연결 끊김" in m for m in msgs), msgs)
        self.assertGreaterEqual(sum("로봇 연결" in m and "끊김" not in m for m in msgs), 2, msgs)
        self.assertTrue(any("비상정지 발동" in m for m in msgs), msgs)
        self.assertFalse(any("127.0.0.1" in m for m in msgs), msgs)              # 주소는 숨김
        self.assertLess(abs(events[-1]["t"] - time.time()), 5)

    async def test_event_log_needs_token(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        r = await self.client.get("/api/log")
        self.assertEqual(r.status, 401)

    async def test_estop_without_robot_is_503(self):
        await self.stop_mock()
        await self.open_web("ws://127.0.0.1:1")
        r = await self.estop({"engage": True})
        self.assertEqual(r.status, 503)
        self.assertEqual(await r.json(), {"error": "estop_not_confirmed"})

    async def test_estop_robot_silent_is_503(self):
        import websockets

        async def silent(ws):  # 연결은 받지만 아무 답도 하지 않는 로봇
            async for _ in ws:
                pass
        srv = await websockets.serve(silent, "127.0.0.1", 0)
        try:
            await self.open_web(f"ws://127.0.0.1:{srv.sockets[0].getsockname()[1]}")
            for _ in range(40):
                if self.link.connected:
                    break
                await asyncio.sleep(0.05)
            t = time.monotonic()
            r = await self.estop({"engage": True})
            self.assertEqual(r.status, 503)
            self.assertLess(time.monotonic() - t, 1.0)  # 시간 초과 0.3초 뒤 바로 응답
            self.assertEqual(self.link._pending, {})
        finally:
            srv.close()
            await srv.wait_closed()

    async def test_estop_bad_request_is_400(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        for body in ("not json", {}, {"engage": "yes"}, {"engage": 1}, [True]):
            r = await self.estop(body)
            self.assertEqual(r.status, 400, body)
        self.assertFalse(self.robot.estop)

    async def test_estop_needs_token(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        r = await self.estop({"engage": True}, headers={})
        self.assertEqual(r.status, 401)
        self.assertFalse(self.robot.estop)

    # ---- web 1.3 관제 화면 ----
    async def test_ui_opens_without_token(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        for path, kind in (("/", "text/html"), ("/ui/style.css", "text/css"),
                           ("/ui/app.js", "text/javascript")):
            r = await self.client.get(path)
            self.assertEqual(r.status, 200, path)
            # js 형식 이름은 aiohttp 버전에 따라 application/ 또는 text/javascript
            self.assertEqual(r.content_type.replace("application/java", "text/java"), kind)
            self.assertIn("default-src 'self'", r.headers["Content-Security-Policy"])
            self.assertNotIn(TOKEN, await r.text())
        self.assertEqual((await self.client.get("/api/status")).status, 401)  # 값은 여전히 토큰 필요

    async def test_ui_serves_only_ui_files(self):
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        for path in ("/ui/", "/ui/../api/stella_web.py", "/ui/%2e%2e/api/stella_web.py",
                     "/ui/..%5Capi%5Cstella_web.py", "/ui/none.js"):
            r = await self.client.get(URL(path, encoded=True))
            self.assertIn(r.status, (401, 403, 404), path)  # /api/로 정리된 경로는 401

    async def test_ui_fields_match_status(self):
        """화면 칸 이름이 실제 `/api/status` 응답에 있는지 확인한다."""
        await self.open_web(f"ws://127.0.0.1:{self.port}")
        s = await self.wait_for(lambda s: s["odom"])
        page = await (await self.client.get("/")).text()
        names = re.findall(r'data-field="([^"]+)"', page)
        self.assertEqual(len(names), 17)
        for name in names:
            value = s
            for key in name.split("."):
                self.assertIn(key, value, name)
                value = value[key]

    async def test_no_auth_mode(self):
        link = RobotLink(url=f"ws://127.0.0.1:{self.port}", retry_s=0.1, stale_s=STALE)
        self.client = TestClient(TestServer(create_app(link, None)))
        await self.client.start_server()
        r = await self.client.get("/api/status")
        self.assertEqual(r.status, 200)


class OdomConvertTest(unittest.TestCase):
    def test_yaw_from_quaternion(self):
        link = RobotLink()
        yaw = 0.7
        link.latest["/odom"].msg = {
            "pose": {"pose": {"position": {"x": 1.2, "y": -0.5, "z": 0.0},
                              "orientation": {"x": 0.0, "y": 0.0,
                                              "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}}},
            "twist": {"twist": {"linear": {"x": 0.1}, "angular": {"z": -0.2}}},
        }
        self.assertEqual(link.odom(), {"x": 1.2, "y": -0.5, "yaw": 0.7, "v": 0.1, "w": -0.2})

    def test_bad_messages_are_ignored(self):
        link = RobotLink()
        link.latest["/odom"].msg = {"pose": {}}
        link.latest["/safety_state"].msg = {"data": "not json"}
        self.assertIsNone(link.odom())
        self.assertIsNone(link.safety())


if __name__ == "__main__":
    unittest.main()
