"""web 2.1 시험: 가짜 로봇(tools/mock_robot)을 띄우고 `GET /api/status`를 확인한다.

실행 (저장소 루트에서): python -m unittest discover -s web/api -v
"""
from __future__ import annotations

import asyncio
import json
import math
import sys
import time
import unittest
from pathlib import Path

from aiohttp.test_utils import TestClient, TestServer

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "tools" / "mock_robot"))
import mock_robot as mr  # noqa: E402
from robot_link import RobotLink  # noqa: E402
from stella_web import create_app  # noqa: E402

STALE = 0.3
TOKEN = "test-token"  # 시험용 값
AUTH = {"Authorization": f"Bearer {TOKEN}"}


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
