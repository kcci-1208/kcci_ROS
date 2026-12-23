"""pi-hub 4.7 시험: 가짜 로봇(tools/mock_robot)과 가짜 판단(이 파일)을 중계기에 붙여 확인한다.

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

import aiohttp
from aiohttp.test_utils import TestClient, TestServer

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "tools" / "mock_robot"))
import mock_robot as mr  # noqa: E402
from relay import Relay, scan_to_b  # noqa: E402
from robot_link import SCAN_TOPIC, RobotLink, RobotUnavailable  # noqa: E402
from stella_web import create_app  # noqa: E402


class FakeJudge:
    """규약 B로 접속하는 시험용 판단. 0.1초마다 cmd를 보내고 받은 메시지를 모은다."""

    def __init__(self, url: str, version: str = "B-0.2"):
        self.url, self.version = url, version
        self.v, self.w = 0.1, 0.0
        self.sending = True
        self.got = []       # (받은 시각, 메시지)
        self.seq = 0
        self.close_code = None

    async def __aenter__(self):
        self.session = aiohttp.ClientSession()
        self.ws = await self.session.ws_connect(self.url)
        await self.ws.send_str(json.dumps({"type": "hello", "seq": 0, "t": time.time(),
                                           "role": "judge", "version": self.version}))
        self.tasks = [asyncio.create_task(self._rx()), asyncio.create_task(self._tx())]
        return self

    async def __aexit__(self, *_):
        for t in self.tasks:
            t.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)
        await self.ws.close()       # 닫지 않으면 aiohttp가 Unclosed connection 경고를 낸다
        await self.session.close()

    async def send(self, body: dict):
        self.seq += 1
        await self.ws.send_str(json.dumps({"seq": self.seq, "t": time.time(), **body}))

    async def _rx(self):
        async for m in self.ws:
            self.got.append((time.monotonic(), json.loads(m.data)))
        self.close_code = self.ws.close_code

    async def _tx(self):
        while not self.ws.closed:
            if self.sending:
                await self.send({"type": "cmd", "v": self.v, "w": self.w})
            await asyncio.sleep(0.1)

    def of(self, kind):
        return [m for _, m in self.got if m["type"] == kind]


class RelayTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        # unittest가 켜는 디버그 모드는 루프를 수십 ms씩 늦춰 주기를 잴 수 없다
        asyncio.get_running_loop().set_debug(False)
        self.server, self.robot, self.stepper = await mr.start(mr.Config(port=0), mr.Recorder(echo=False))
        self.cmds = []      # 로봇이 받은 (시각, v, w)
        on_cmd = self.robot.on_cmd

        def record(msg):
            self.cmds.append((time.monotonic(), msg["linear"]["x"], msg["angular"]["z"]))
            on_cmd(msg)
        self.robot.on_cmd = record
        port = self.server.sockets[0].getsockname()[1]
        self.link = RobotLink(url=f"ws://127.0.0.1:{port}", retry_s=0.1)
        self.relay = Relay(self.link, port=0)
        self.client = TestClient(TestServer(create_app(self.link, None, relay=self.relay)))
        await self.client.start_server()
        self.url = f"ws://127.0.0.1:{self.relay.port}/"
        await self.until(lambda: self.link.fresh(SCAN_TOPIC) and self.cmds)

    async def asyncTearDown(self):
        await self.client.close()
        self.server.close()
        await self.server.wait_closed()
        self.stepper.cancel()

    async def until(self, pred, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return
            await asyncio.sleep(0.01)
        self.fail("기다린 상태가 오지 않음")

    async def drive(self, judge):
        """자동 모드를 켜고 로봇이 판단의 속도를 받을 때까지 기다린다."""
        await self.until(lambda: self.relay.link_state() == "ok")
        self.assertTrue(await self.relay.set_auto(True))
        await self.until(lambda: self.cmds[-1][1] == judge.v)

    def moving(self):
        return self.cmds[-1][1:] != (0.0, 0.0)

    # ---- 완료 기준 ----
    async def test_sensor_every_100ms(self):
        async with FakeJudge(self.url) as j:
            await self.until(lambda: j.of("sensor"))
            n = len(j.of("sensor"))
            await asyncio.sleep(2.0)
            count = len(j.of("sensor")) - n
            self.assertTrue(17 <= count <= 21, f"2초에 {count}개")
            s = j.of("sensor")[-1]
            self.assertEqual(set(s), {"type", "seq", "t", "scan", "odom", "safety", "robot_ok"})
            self.assertEqual(set(s["scan"]), {"angle_min", "angle_step", "ranges"})
            self.assertEqual(len(s["scan"]["ranges"]), self.robot.cfg.scan_points)
            self.assertEqual(set(s["odom"]), {"x", "y", "yaw", "v", "w"})
            self.assertTrue(s["robot_ok"])
            self.assertLess(abs(time.time() - s["t"]), 0.3)
            seqs = [m["seq"] for _, m in j.got]
            self.assertEqual(seqs, list(range(len(seqs))))   # hello 0부터 빠짐·역순 없음

    async def test_cmd_reaches_robot_every_100ms(self):
        async with FakeJudge(self.url) as j:
            j.w = -0.5
            await self.drive(j)
            self.relay.browser_timeout_s = 10.0     # 2초를 재는 동안 브라우저 끊김(2초) 판정이 끼지 않게 한다
            n = len(self.cmds)
            await asyncio.sleep(2.0)
            got = self.cmds[n:]
            self.assertTrue(17 <= len(got) <= 22, f"2초에 {len(got)}개")
            self.assertEqual({c[1:] for c in got}, {(0.1, -0.5)})
            self.assertGreater(self.robot.x, 0.0)

    async def test_cmd_silence_stops_robot(self):
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            j.sending = False
            t = time.monotonic()
            await self.until(lambda: not self.moving())
            self.assertTrue(0.35 <= self.cmds[-1][0] - t <= 0.7, self.cmds[-1][0] - t)
            self.assertFalse(self.relay.auto)
            await self.until(lambda: j.of("enable")[-1]["on"] is False)
            self.assertEqual(self.relay.link_state(), "lost")
            # 명령이 다시 와도 자동 모드를 다시 켜기 전에는 움직이지 않는다
            j.sending = True
            await asyncio.sleep(0.4)
            self.assertFalse(self.moving())
            self.assertEqual(self.relay.link_state(), "ok")

    # ---- 멈춰야 하는 경우 ----
    async def test_zero_without_judge_and_while_auto_off(self):
        n = len(self.cmds)
        await asyncio.sleep(0.5)
        self.assertGreaterEqual(len(self.cmds) - n, 3)   # 정지 중에도 0을 계속 보냄
        async with FakeJudge(self.url):
            await self.until(lambda: self.relay.link_state() == "ok")
            await asyncio.sleep(0.4)
        self.assertEqual({c[1:] for c in self.cmds}, {(0.0, 0.0)})

    async def test_judge_disconnect_stops_at_once(self):
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            t = time.monotonic()
        await self.until(lambda: not self.moving())
        self.assertLess(self.cmds[-1][0] - t, 0.3)
        self.assertFalse(self.relay.auto)
        self.assertEqual(self.relay.link_state(), "lost")
        # 다시 붙어도 enable은 off로 시작하고 로봇은 서 있다
        async with FakeJudge(self.url) as j:
            await self.until(lambda: len(j.of("sensor")) >= 4)
            self.assertEqual([m["on"] for m in j.of("enable")], [False])
            self.assertFalse(self.moving())

    async def test_user_stop(self):
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            t = time.monotonic()
            self.assertTrue(await self.relay.set_auto(False))
            await self.until(lambda: not self.moving())
            self.assertLess(self.cmds[-1][0] - t, 0.15)
            await self.until(lambda: [m["on"] for m in j.of("enable")] == [False, True, False])

    async def test_server_stop_sends_zero(self):
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            await self.relay.stop()
            await self.until(lambda: not self.moving())

    async def test_bad_cmds_are_ignored_and_time_out(self):
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            for v, w in ((0.5, 0.0), (-0.1, 0.0), (0.1, 2.0), (True, 0.0), ("0.1", 0.0), (math.nan, 0.0)):
                await j.send({"type": "cmd", "v": v, "w": w})
            await j.ws.send_str("not json")
            await j.ws.send_str(json.dumps({"type": "cmd", "v": 0.05, "w": 0.0}))          # seq·t 없음
            await j.send({"type": "cmd", "v": 0.05, "w": 0.0, "seq": 1})                     # 역순
            await asyncio.sleep(0.3)
            self.assertEqual({c[1] for c in self.cmds}, {0.0, 0.1})
            j.v = 0.5       # 계속 범위 밖이면 명령이 없는 것과 같이 멈춘다
            await self.until(lambda: not self.moving())

    async def test_stop_works_while_judge_does_not_read(self):
        """판단 쪽 송신이 막혀도 로봇 명령 루프는 멈추지 않는다."""
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            blocked = asyncio.Event()

            async def stuck(_):
                await blocked.wait()
            self.relay._ws.send_str = stuck
            t = time.monotonic()
            await self.until(lambda: not self.moving())
            self.assertLess(self.cmds[-1][0] - t, 0.9)
            gaps = [b[0] - a[0] for a, b in zip(self.cmds, self.cmds[1:])]
            self.assertLess(max(gaps), 0.3)
            self.assertFalse(self.relay.auto)

    async def test_set_auto_needs_judge(self):
        self.assertFalse(await self.relay.set_auto(True))
        self.assertFalse(self.relay.auto)

    # ---- 로봇 상태 ----
    async def test_robot_ok_false_when_scan_stops(self):
        """라이다만 끊긴 경우 (docs/baseline.md: 약 7초 끊김)."""
        async with FakeJudge(self.url) as j:
            await self.until(lambda: j.of("sensor") and j.of("sensor")[-1]["robot_ok"])
            on_text = self.link._on_text
            self.link._on_text = lambda d: None if f'"{SCAN_TOPIC}"' in d else on_text(d)
            t = time.monotonic()
            await self.until(lambda: not j.of("sensor")[-1]["robot_ok"])
            self.assertTrue(0.3 <= time.monotonic() - t <= 0.8)
            self.link._on_text = on_text
            await self.until(lambda: j.of("sensor")[-1]["robot_ok"])

    async def test_robot_ok_false_when_robot_disconnects(self):
        async with FakeJudge(self.url) as j:
            await self.until(lambda: j.of("sensor") and j.of("sensor")[-1]["robot_ok"])
            self.server.close()
            await self.server.wait_closed()
            await self.until(lambda: not j.of("sensor")[-1]["robot_ok"])

    # ---- 접속 ----
    async def test_links_recover_after_restart(self):
        """pi-hub 4.4: 판단과 로봇을 각각 껐다 켜면 상태가 lost가 됐다가 ok로 돌아온다."""
        for _ in range(2):
            async with FakeJudge(self.url):
                await self.until(lambda: self.relay.link_state() == "ok")
            await self.until(lambda: self.relay.link_state() == "lost")
        port = self.server.sockets[0].getsockname()[1]
        self.server.close()
        await self.server.wait_closed()
        self.stepper.cancel()
        await self.until(lambda: self.link.link_state() == "lost")
        self.server, self.robot, self.stepper = await mr.start(mr.Config(port=port), mr.Recorder(echo=False))
        await self.until(lambda: self.link.link_state() == "ok")

    async def test_version_mismatch_is_closed(self):
        async with FakeJudge(self.url, version="B-0.1") as j:
            await self.until(lambda: j.ws.closed)
            self.assertEqual([m["type"] for _, m in j.got], ["hello"])
        self.assertEqual(self.relay.link_state(), "none")

    async def test_second_judge_is_refused(self):
        async with FakeJudge(self.url) as first:
            await self.drive(first)
            async with FakeJudge(self.url) as second:
                await self.until(lambda: second.ws.closed)
                self.assertEqual(second.ws.close_code, 1013)
            self.assertTrue(self.relay.auto)
            self.assertTrue(self.moving())

    async def test_status_shows_judge_link(self):
        async def pi1_pi2():
            return (await (await self.client.get("/api/status")).json())["links"]["pi1_pi2"]
        self.assertEqual(await pi1_pi2(), "none")
        async with FakeJudge(self.url):
            await self.until(lambda: self.relay.link_state() == "ok")
            self.assertEqual(await pi1_pi2(), "ok")
        await self.until(lambda: self.relay._ws is None)
        self.assertEqual(await pi1_pi2(), "lost")

    # ---- 자동 모드 값 (web 2.4) ----
    EMPTY = {"enabled": False, "state": None, "reason": None, "front_m": None, "person": None}
    STOP = {"type": "state", "state": "STOP", "reason": "obstacle_front",
            "front_m": 0.42, "left_m": 1.8, "right_m": 0.6, "person": None}

    async def status(self):
        return await (await self.client.get("/api/status")).json()

    async def test_status_matches_contract_c(self):
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            await self.until(lambda: self.link.safety() == "ok")     # 첫 명령 전에는 boot
            await j.send(self.STOP)
            await self.until(lambda: self.relay.state)
            s = await self.status()
            self.assertEqual(s["auto"], {"enabled": True, "state": "STOP", "reason": "obstacle_front",
                                         "front_m": 0.42, "person": None})
            self.assertEqual(set(s), {"auto", "odom", "safety", "links", "sensors"})
            self.assertEqual(set(s["odom"]), {"x", "y", "yaw", "v", "w"})
            self.assertEqual(s["safety"], "ok")
            self.assertEqual(s["links"], {"pc_pi1": "ok", "pi1_robot": "ok", "pi1_pi2": "ok"})
            self.assertEqual(s["sensors"], {"scan": "ok", "odom": "ok", "camera": "none"})
            await self.relay.set_auto(False)
            self.assertFalse((await self.status())["auto"]["enabled"])
            for person in (True, False):
                await j.send({**self.STOP, "person": person})
                await self.until(lambda: self.relay.state["person"] is person)
                self.assertIs((await self.status())["auto"]["person"], person)

    async def test_auto_is_empty_without_judge(self):
        self.assertEqual((await self.status())["auto"], self.EMPTY)
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            await j.send(self.STOP)
            await self.until(lambda: self.relay.state)
        await self.until(lambda: self.relay._ws is None)
        self.assertEqual((await self.status())["auto"], self.EMPTY)

    async def test_old_state_is_not_shown(self):
        """cmd는 계속 오는데 state만 멈춘 경우: 자동 모드는 그대로, 값은 비운다."""
        async with FakeJudge(self.url) as j:
            await self.drive(j)
            await j.send(self.STOP)
            await self.until(lambda: self.relay.auto_status()["state"] == "STOP")
            t = time.monotonic()
            await self.until(lambda: self.relay.auto_status()["state"] is None)
            self.assertTrue(0.3 <= time.monotonic() - t <= 0.8)
            self.assertEqual((await self.status())["auto"], {**self.EMPTY, "enabled": True})

    async def test_bad_state_values_become_null(self):
        bad = [("state", v) for v in ("RUN", 1, [], {}, None)]
        bad += [("reason", v) for v in ("?", True, ["none"])]
        bad += [("front_m", v) for v in ("0.4", True, -1, math.nan, math.inf, 10 ** 400, [1])]
        bad += [("person", v) for v in (0, 1, "true", [])]
        async with FakeJudge(self.url) as j:
            await self.until(lambda: self.relay.link_state() == "ok")
            for key, value in bad:
                with self.subTest(key=key, value=str(value)[:10]):
                    before = self.relay.state
                    await j.send({**self.STOP, key: value})
                    await self.until(lambda: self.relay.state is not before)
                    auto = (await self.status())["auto"]
                    self.assertIsNone(auto[key])
                    self.assertEqual(auto["reason" if key != "reason" else "state"],
                                     "obstacle_front" if key != "reason" else "STOP")
            self.assertEqual(self.relay.link_state(), "ok")     # 값이 틀려도 연결은 유지

    # ---- 자동 시작·정지 API (web 2.3) ----
    async def auto(self, enable):
        r = await self.client.post("/api/auto", json={"enable": enable})
        return r.status, await r.json()

    async def ready(self):
        """시작할 수 있을 때까지 기다린다."""
        await self.until(lambda: self.relay.start_block() is None)

    def enables(self, judge):
        return [m["on"] for m in judge.of("enable")]

    async def test_api_start_and_stop(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            self.assertFalse(self.moving())     # 시작 요청 전에는 0만 나간다
            self.assertEqual(await self.auto(True), (200, {"enabled": True}))
            await self.until(self.moving)
            t = time.monotonic()
            self.assertEqual(await self.auto(False), (200, {"enabled": False}))
            await self.until(lambda: not self.moving())
            self.assertLess(time.monotonic() - t, 0.2)
            await self.until(lambda: self.enables(j) == [False, True, False])

    async def test_api_bad_request_is_400(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            for body in ({}, {"enable": 1}, {"enable": "true"}, {"enable": None}, [True]):
                r = await self.client.post("/api/auto", json=body)
                self.assertEqual(r.status, 400, body)
            r = await self.client.post("/api/auto", data="not json")
            self.assertEqual(r.status, 400)
            self.assertFalse(self.relay.auto)

    async def test_start_refused_without_judge(self):
        self.assertEqual(await self.auto(True), (409, {"error": "judge_lost"}))
        self.assertEqual(await self.auto(False), (200, {"enabled": False}))     # 끄기는 항상 된다
        async with FakeJudge(self.url) as j:
            await self.ready()
            j.sending = False       # 연결은 있지만 cmd가 없는 판단
            await self.until(lambda: self.relay.link_state() == "lost")
            self.assertEqual(await self.auto(True), (409, {"error": "judge_lost"}))
            self.assertNotIn(True, self.enables(j))

    async def test_start_refused_without_robot_or_safety(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            on_text = self.link._on_text
            self.link._on_text = lambda d: None if '"/safety_state"' in d else on_text(d)
            await self.until(lambda: not self.link.fresh("/safety_state"))
            self.assertEqual(await self.auto(True), (409, {"error": "safety_unknown"}))
            self.link._on_text = on_text
            await self.ready()
            self.server.close()
            await self.server.wait_closed()
            await self.until(lambda: self.link.link_state() != "ok")
            self.assertEqual(await self.auto(True), (409, {"error": "robot_lost"}))
            self.assertFalse(self.relay.auto)

    async def test_estop_turns_auto_off(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            await self.auto(True)
            await self.until(self.moving)
            r = await self.client.post("/api/estop", json={"engage": True})
            self.assertEqual(r.status, 200)
            self.assertFalse(self.relay.auto)
            await self.until(lambda: self.link.safety() == "estop")
            self.assertEqual(await self.auto(True), (409, {"error": "estop"}))
            await self.client.post("/api/estop", json={"engage": False})
            await self.ready()
            await asyncio.sleep(0.3)
            self.assertFalse(self.relay.auto)       # 해제만으로 다시 출발하지 않는다
            self.assertFalse(self.moving())
            self.assertEqual(self.enables(j), [False, True, False])
            self.assertEqual((await self.auto(True))[0], 200)

    async def test_estop_turns_auto_off_even_if_robot_does_not_answer(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            await self.auto(True)
            await self.until(self.moving)

            async def no_answer(*_):
                self.assertFalse(self.relay.auto)   # 로봇의 답을 기다리기 전에 이미 꺼져 있다
                raise RobotUnavailable("시험")
            self.link.call_service = no_answer
            r = await self.client.post("/api/estop", json={"engage": True})
            self.assertEqual(r.status, 503)
            await self.until(lambda: not self.moving())

    async def test_start_right_after_estop_is_refused(self):
        """로봇이 확인했지만 새 `/safety_state`가 아직 오지 않은 사이의 시작."""
        async with FakeJudge(self.url):
            await self.ready()
            self.robot.build = lambda topic, build=self.robot.build: (
                {"data": '{"mode":"ok"}'} if topic == "/safety_state" else build(topic))
            await self.until(lambda: self.link.safety() == "ok")
            await self.client.post("/api/estop", json={"engage": True})
            self.assertEqual(self.link.safety(), "ok")
            self.assertEqual(await self.auto(True), (409, {"error": "estop"}))
            await self.client.post("/api/estop", json={"engage": False})
            self.assertEqual((await self.auto(True))[0], 200)

    async def test_safety_state_loss_turns_auto_off(self):
        """안전 노드만 죽은 경우. 다시 살아나도 저절로 출발하지 않는다."""
        async with FakeJudge(self.url) as j:
            await self.ready()
            await self.auto(True)
            await self.until(self.moving)
            on_text, t0 = self.link._on_text, time.monotonic()
            self.link._on_text = lambda data: None if "/safety_state" in data[:60] else on_text(data)
            await self.until(lambda: not self.relay.auto, 1.5)
            self.assertGreater(time.monotonic() - t0, 0.8)
            await self.until(lambda: not self.moving() and self.enables(j)[-1] is False)
            self.assertEqual(await self.auto(True), (409, {"error": "safety_unknown"}))
            self.link._on_text = on_text
            await self.ready()
            await asyncio.sleep(0.3)
            self.assertFalse(self.relay.auto or self.moving())

    async def test_estop_from_elsewhere_turns_auto_off(self):
        """화면을 거치지 않고 로봇에서 비상정지가 걸린 경우."""
        async with FakeJudge(self.url) as j:
            await self.ready()
            await self.auto(True)
            await self.until(self.moving)
            self.robot.on_estop(True)
            await self.until(lambda: not self.relay.auto, 0.5)
            await self.until(lambda: self.enables(j)[-1] is False)

    async def test_lidar_loss_turns_auto_off(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            await self.auto(True)
            await self.until(self.moving)
            on_text = self.link._on_text
            self.link._on_text = lambda d: None if f'"{SCAN_TOPIC}"' in d else on_text(d)
            t = time.monotonic()
            await self.until(lambda: not self.moving())
            self.assertLess(time.monotonic() - t, 0.8)
            self.link._on_text = on_text
            await self.ready()
            await asyncio.sleep(0.3)
            self.assertFalse(self.moving())         # 라이다가 돌아와도 저절로 출발하지 않는다

    async def test_browser_silence_turns_auto_off(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            await self.auto(True)
            for _ in range(6):                      # 0.5초마다 요청하면 2초가 넘어도 계속 켜져 있다
                await asyncio.sleep(0.5)
                self.assertTrue((await self.status())["auto"]["enabled"])
            t = time.monotonic()
            await self.until(lambda: not self.relay.auto)
            self.assertTrue(1.9 <= time.monotonic() - t <= 2.3, time.monotonic() - t)
            await self.until(lambda: not self.moving() and self.enables(j)[-1] is False)
            self.assertFalse((await self.status())["auto"]["enabled"])  # 돌아와도 꺼진 채
            await asyncio.sleep(0.3)
            self.assertFalse(self.moving())

    async def test_unauthorized_requests_do_not_count_as_browser(self):
        relay = Relay(RobotLink(url="ws://127.0.0.1:1"), port=0)
        async with TestClient(TestServer(create_app(relay.link, "t", relay=relay))) as c:
            self.assertEqual((await c.get("/api/status")).status, 401)
            self.assertEqual((await c.post("/api/auto", json={"enable": True})).status, 401)
            self.assertEqual(relay._browser_t, -math.inf)
            await c.get("/api/status", headers={"Authorization": "Bearer t"})
            self.assertGreater(relay._browser_t, 0)

    async def test_stop_wins_over_start(self):
        async with FakeJudge(self.url) as j:
            await self.ready()
            for _ in range(10):
                await asyncio.gather(self.auto(True), self.auto(False))
                if self.relay.auto:     # 정지가 먼저 처리된 경우
                    await self.auto(False)
                await self.until(lambda: not self.moving())
                self.assertFalse(self.relay.auto)
            await self.until(lambda: self.enables(j)[-1] is False)

    async def test_restart_tells_judge_off_first(self):
        """서버가 끈 직후 시작해도 판단은 off → on 순서로 받는다 (판단의 정지 잠금을 풀기 위해)."""
        async with FakeJudge(self.url) as j:
            await self.ready()
            await self.auto(True)
            self.relay.auto_off("시험")
            self.assertTrue(await self.relay.set_auto(True))
            await self.until(lambda: len(self.enables(j)) >= 4)
            self.assertEqual(self.enables(j), [False, True, False, True])
            self.assertTrue(self.relay.auto)


class ScanConvertTest(unittest.TestCase):
    def test_out_of_range_becomes_null(self):
        msg = {"angle_min": -3.14, "angle_increment": 0.01, "range_min": 0.1, "range_max": 10.0,
               "ranges": [1.5, 0.0, 0.05, 11.0, math.inf, math.nan, None, 10.0]}
        self.assertEqual(scan_to_b(msg), {"angle_min": -3.14, "angle_step": 0.01,
                                          "ranges": [1.5, None, None, None, None, None, None, 10.0]})

    def test_missing_or_bad_scan_is_empty(self):
        for msg in (None, {}, {"angle_min": 0.0, "angle_increment": None, "ranges": [1.0]}):
            self.assertEqual(scan_to_b(msg)["ranges"], [])


if __name__ == "__main__":
    unittest.main()
