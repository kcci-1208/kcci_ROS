"""가짜 로봇 시험 (web 1.2). 서버 역할의 클라이언트로 접속해 동작을 확인한다.

실행 (저장소 루트에서): python -m unittest discover -s tools/mock_robot -v
"""
from __future__ import annotations

import asyncio
import contextlib
import io
import json
import math
import sys
import tempfile
import time
import unittest
from pathlib import Path

import websockets

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mock_robot as mr  # noqa: E402


class MockRobotTest(unittest.IsolatedAsyncioTestCase):
    simulate = True

    async def asyncSetUp(self):
        self.cfg = mr.Config(port=0, cmd_timeout_s=0.3, simulate=self.simulate)
        self.rec = mr.Recorder(echo=False)
        self.server, self.robot, self.stepper = await mr.start(self.cfg, self.rec)
        port = self.server.sockets[0].getsockname()[1]
        self.ws = await websockets.connect(f"ws://127.0.0.1:{port}")

    async def asyncTearDown(self):
        await self.ws.close()
        self.server.close()
        await self.server.wait_closed()
        self.stepper.cancel()

    # ---- 도움 함수 ----
    async def send(self, **msg):
        await self.ws.send(json.dumps(msg))

    async def recv_until(self, pred, timeout=2.0):
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                self.fail("기다린 메시지가 오지 않음")
            m = json.loads(await asyncio.wait_for(self.ws.recv(), left))
            if pred(m):
                return m

    async def safety(self):
        await self.send(op="subscribe", topic=mr.SAFETY_TOPIC, type="std_msgs/String")
        m = await self.recv_until(lambda m: m.get("topic") == mr.SAFETY_TOPIC)
        await self.send(op="unsubscribe", topic=mr.SAFETY_TOPIC)
        return json.loads(m["msg"]["data"])

    async def drain(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                await asyncio.wait_for(self.ws.recv(), end - time.monotonic())
            except asyncio.TimeoutError:
                break

    async def cmd(self, v, w=0.0):
        await self.send(op="publish", topic=mr.CMD_TOPIC,
                        msg={"linear": {"x": v, "y": 0.0, "z": 0.0},
                             "angular": {"x": 0.0, "y": 0.0, "z": w}})

    async def estop(self, on, op_id="e1"):
        await self.send(op="call_service", id=op_id, service=mr.ESTOP_SERVICE, args={"data": on})
        return await self.recv_until(lambda m: m.get("op") == "service_response")

    def events(self, name):
        return [e for e in self.rec.events if e["event"] == name]

    # ---- 시험 ----
    async def test_subscribe_three_topics_at_measured_rates(self):
        for topic, typ in mr.PUBLISHED_TOPICS.items():
            await self.send(op="subscribe", topic=topic, type=typ, throttle_rate=100)
        counts = dict.fromkeys(mr.PUBLISHED_TOPICS, 0)
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            try:
                m = json.loads(await asyncio.wait_for(self.ws.recv(), end - time.monotonic()))
            except asyncio.TimeoutError:
                break
            if m.get("op") == "publish":
                counts[m["topic"]] += 1
        for topic, n in counts.items():
            lo, hi = (13, 17) if topic == mr.SCAN_TOPIC else (16, 24)      # 스캔은 실측 7.6 Hz
            self.assertTrue(lo <= n <= hi, f"{topic}: 2초에 {n}개 (기대 {lo}~{hi}개)")

    async def test_scan_gap_stops_only_scan(self):
        self.cfg.scan_gap = (3600.0, 3599.9)    # 시작 0.1초 뒤부터 계속 끊김
        self.robot._started = time.monotonic() - 1.0
        for topic in (mr.SCAN_TOPIC, mr.ODOM_TOPIC):
            await self.send(op="subscribe", topic=topic)
        for _ in range(5):
            self.assertEqual(json.loads(await asyncio.wait_for(self.ws.recv(), 1))["topic"], mr.ODOM_TOPIC)
        self.cfg.scan_gap = None
        await self.recv_until(lambda m: m.get("topic") == mr.SCAN_TOPIC)

    def test_scan_gap_option(self):
        self.assertEqual(mr.parse_args(["--scan-gap", "60:7"])[0].scan_gap, (60.0, 7.0))
        for bad in ("7", "7:60", "0:0", "a:b"):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                mr.parse_args(["--scan-gap", bad])

    async def test_scan_shape_and_virtual_corridor(self):
        await self.send(op="subscribe", topic=mr.SCAN_TOPIC)
        scan = (await self.recv_until(lambda m: m.get("topic") == mr.SCAN_TOPIC))["msg"]
        self.assertEqual(scan["header"]["frame_id"], "base_scan")
        self.assertEqual(len(scan["ranges"]), self.cfg.scan_points)

        def at(angle):
            i = round((angle - scan["angle_min"]) / scan["angle_increment"])
            return scan["ranges"][i]

        self.assertAlmostEqual(at(0.0), self.cfg.front_wall_m, places=2)
        self.assertAlmostEqual(at(math.pi / 2), self.cfg.half_width_m, places=2)
        self.assertAlmostEqual(at(-math.pi / 2), self.cfg.half_width_m, places=2)

    async def test_unmeasured_is_zero_like_real_lidar(self):
        self.robot.x = self.cfg.front_wall_m - 0.10     # 0.12 m보다 가까움
        self.assertEqual(self.robot._ray(0.0), 0.0)
        self.robot.x = self.cfg.front_wall_m - 0.20
        self.assertEqual(self.robot._ray(0.0), 0.2)
        self.robot.x = self.cfg.front_wall_m - self.cfg.range_max - 1     # 너무 멂
        self.assertEqual(self.robot._ray(0.0), 0.0)
        self.assertEqual(self.robot._ray(math.pi), 0.0)     # 뒤쪽은 벽이 없음

    async def test_replay_sends_recorded_values_in_order_and_repeats(self):
        with tempfile.TemporaryDirectory() as d:
            files = {}
            for name, msgs in (("scan", [{"header": {"stamp": {"sec": 1, "nanosec": 0}}, "ranges": [0.0, 1.5, i]}
                                         for i in (1, 2)]),
                               ("odom", [{"twist": {"twist": {"linear": {"x": i}}}} for i in (0.1, 0.2)])):
                files[name] = Path(d) / f"{name}.jsonl"
                files[name].write_text("".join(json.dumps(m) + "\n" for m in msgs), encoding="utf-8")
            robot = mr.FakeRobot(mr.Config(scan_file=files["scan"], odom_file=files["odom"]), self.rec)
        scans = [robot.build(mr.SCAN_TOPIC) for _ in range(3)]
        self.assertEqual([s["ranges"] for s in scans], [[0.0, 1.5, 1], [0.0, 1.5, 2], [0.0, 1.5, 1]])
        self.assertAlmostEqual(scans[0]["header"]["stamp"]["sec"], time.time(), delta=5)
        odoms = [robot.build(mr.ODOM_TOPIC)["twist"]["twist"]["linear"]["x"] for _ in range(3)]
        self.assertEqual(odoms, [0.1, 0.2, 0.1])

    async def test_cmd_vel_auto_is_recorded_and_limited(self):
        await self.send(op="advertise", topic=mr.CMD_TOPIC, type="geometry_msgs/Twist")
        await self.cmd(0.1, 0.2)
        await self.cmd(1.0)
        await self.drain(0.2)
        cmds = self.events("cmd_vel_auto")
        self.assertEqual(len(cmds), 2)
        self.assertEqual((cmds[0]["v"], cmds[0]["w"]), (0.1, 0.2))
        self.assertEqual(cmds[1]["v_limited"], self.cfg.max_linear)

    async def test_estop_service_is_recorded_and_answered(self):
        resp = await self.estop(True)
        self.assertTrue(resp["result"])
        self.assertEqual(resp["id"], "e1")
        self.assertTrue(resp["values"]["success"])
        resp = await self.estop(False, "e2")
        self.assertTrue(resp["result"])
        self.assertEqual([e["data"] for e in self.events("estop")], [True, False])

    async def test_unknown_topic_and_service_are_errors(self):
        await self.send(op="subscribe", topic="/nope", id="s1")
        m = await self.recv_until(lambda m: m.get("op") == "status")
        self.assertEqual((m["level"], m["id"]), ("error", "s1"))
        await self.send(op="call_service", service="/nope", id="c1")
        m = await self.recv_until(lambda m: m.get("op") == "service_response")
        self.assertFalse(m["result"])

    # ---- [제안] 시뮬레이션 ----
    async def test_mode_boot_ok_timeout(self):
        self.assertEqual((await self.safety())["mode"], "boot")
        await self.cmd(0.1)
        await self.drain(0.15)
        state = await self.safety()
        self.assertEqual(state["mode"], "ok")
        self.assertAlmostEqual(state["v"], 0.1)
        await self.drain(0.5)  # cmd_timeout_s=0.3 보다 오래 명령 없음
        state = await self.safety()
        self.assertEqual(state["mode"], "timeout")
        self.assertEqual(state["v"], 0.0)

    async def test_estop_blocks_commands_until_released(self):
        await self.estop(True)
        await self.cmd(0.1)
        await self.drain(0.15)
        self.assertEqual((await self.safety())["mode"], "estop")
        self.assertTrue(self.events("cmd_vel_auto")[-1]["ignored"])
        await self.estop(False, "e2")
        await self.cmd(0.1)
        await self.drain(0.15)
        self.assertEqual((await self.safety())["mode"], "ok")

    async def test_odom_moves_and_scan_front_shrinks(self):
        for _ in range(10):  # 0.1 m/s 로 1초
            await self.cmd(0.1)
            await self.drain(0.1)
        self.assertGreater(self.robot.x, 0.05)
        await self.send(op="subscribe", topic=mr.ODOM_TOPIC)
        odom = (await self.recv_until(lambda m: m.get("topic") == mr.ODOM_TOPIC))["msg"]
        self.assertGreater(odom["pose"]["pose"]["position"]["x"], 0.05)
        front = self.robot._ray(0.0)
        self.assertLess(front, self.cfg.front_wall_m - 0.05)


class MockRobotNoSimTest(MockRobotTest):
    """--no-sim: 완료 기준 기능만. mode 는 항상 ok, 로봇은 움직이지 않는다."""
    simulate = False

    async def test_mode_boot_ok_timeout(self):
        self.assertEqual((await self.safety())["mode"], "ok")

    async def test_estop_blocks_commands_until_released(self):
        await self.estop(True)
        await self.cmd(0.1)
        await self.drain(0.1)
        self.assertFalse(self.events("cmd_vel_auto")[-1]["ignored"])

    async def test_odom_moves_and_scan_front_shrinks(self):
        await self.cmd(0.1)
        await self.drain(0.3)
        self.assertEqual(self.robot.x, 0.0)


if __name__ == "__main__":
    unittest.main()
