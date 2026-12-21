"""가짜 서버 + 최소 판단 클라이언트 통합 시험 (corridor 1.4).

같은 프로세스에서 실제 WebSocket으로 접속한다. websockets가 없으면 건너뛴다.
실행: hub 폴더에서 `python3 -m unittest tests.test_fake_server -v` (약 20초)
"""
import argparse
import asyncio
import json
import time
import unittest

try:
    import websockets
    import fake_server as fs
    import judge_client as jc
    from judge import Judge, JudgeConfig
except ImportError:              # pragma: no cover
    websockets = None


def args(**kw):
    base = dict(host="127.0.0.1", port=0, version=fs.VERSION, duration=2.0, enable_at=None,
                disable_at=None, gap=None, robot_lost=None, stale=None, bad=None, close_at=None,
                restart_at=[], clock_offset=0.0)
    base.update(kw)
    return argparse.Namespace(**base)


def blocked_after(sec):
    """sec초부터 정면 0.4 m 상자, 양옆 0.5 m (돌 곳 없음)."""
    return lambda t: fs.synth_scan(front=0.4, left=0.5, right=0.5) if t >= sec else fs.synth_scan()


async def run_pair(source, a, client=None, *, replay=None):
    srv = fs.FakeServer(source, a, replay=replay)
    task = asyncio.create_task(srv.run())
    while not hasattr(srv, "ready"):
        await asyncio.sleep(0.01)
    await srv.ready.wait()
    url = f"ws://127.0.0.1:{srv.port}"
    c = asyncio.create_task(client(url) if client else jc.run(url, JudgeConfig(), retry=0.2))
    summary = await task
    c.cancel()
    try:
        await c
    except (asyncio.CancelledError, Exception):
        pass
    return summary, srv.records


def states(records, since=0.0):
    return [(r["msg"]["state"], r["msg"]["reason"]) for r in records
            if "msg" in r and r["msg"].get("type") == "state" and r["rx"] >= since]


def cmds(records, since=0.0, until=1e9):
    return [r["msg"] for r in records
            if "msg" in r and r["msg"].get("type") == "cmd" and since <= r["rx"] < until]


@unittest.skipIf(websockets is None, "websockets 패키지 없음")
class FakeServerTest(unittest.TestCase):
    def run_pair(self, source, a, client=None):
        return asyncio.run(run_pair(source, a, client))

    def test_start_order_and_obstacle_stop(self):
        # 접속 직후 enable false → IDLE, 0.5초에 시작 → 전진, 1.2초 상자 → 정지
        summary, rec = self.run_pair(blocked_after(1.2), args(enable_at=0.5, duration=2.2))
        self.assertEqual(states(rec, 0.2)[0], ("IDLE", "disabled"))
        self.assertTrue(all(c["v"] == 0 and c["w"] == 0 for c in cmds(rec, until=0.5)))
        self.assertIn(("FORWARD", "none"), states(rec, 0.5))
        self.assertEqual(states(rec)[-1][0], "STOP")
        self.assertTrue(all(c["v"] == 0 for c in cmds(rec, since=1.45)))
        self.assertEqual(summary["cmd_gaps_over_0_5s"], 0)
        self.assertEqual(summary["seq_gaps"], 0)
        self.assertEqual(summary["cmd_out_of_range"], 0)
        self.assertLess(summary["cmd_interval_max"], 0.25)

    def test_sensor_gap_link_lost_and_no_restart(self):
        summary, rec = self.run_pair(fs.scenario_source("open"), args(enable_at=0.3, gap="1.0:0.6", duration=2.6))
        self.assertIn(("STOP", "link_lost"), states(rec))
        zero = next(z for z in summary["first_zero_cmd"] if z["event"] == "gap_start")
        self.assertLessEqual(zero["first_zero_after"], 0.7)
        self.assertTrue(all(c["v"] == 0 for c in cmds(rec, since=1.7)))   # sensor가 돌아와도 정지

    def test_gap_then_operator_restart_moves_again(self):
        _, rec = self.run_pair(fs.scenario_source("open"),
                               args(enable_at=0.3, gap="1.0:0.6", restart_at=[2.2], duration=2.8))
        # 재시작은 sensor 복구 뒤 전방 0.3초 확인이 끝난 다음에 누른다 (Windows 타이머 지연 여유 포함)
        self.assertIn(("STOP", "link_lost"), states(rec))
        self.assertTrue(all(c["v"] == 0 for c in cmds(rec, since=1.7, until=2.2)))
        self.assertEqual(states(rec)[-1], ("FORWARD", "none"))

    def test_sender_clock_ahead_still_works(self):
        summary, rec = self.run_pair(fs.scenario_source("open"), args(enable_at=0.3, clock_offset=0.05, duration=1.2))
        self.assertEqual(states(rec)[-1], ("FORWARD", "none"))

    def test_robot_lost_needs_restart(self):
        _, rec = self.run_pair(fs.scenario_source("open"), args(enable_at=0.3, robot_lost="1.0:0.3", duration=2.2))
        self.assertIn(("IDLE", "robot_lost"), states(rec))
        self.assertTrue(all(c["v"] == 0 for c in cmds(rec, since=1.2)))

    def test_stale_and_bad_sensor_ignored(self):
        summary, rec = self.run_pair(fs.scenario_source("open"), args(enable_at=0.3, stale=0.8, bad=1.0, duration=1.8))
        self.assertEqual(states(rec)[-1], ("FORWARD", "none"))
        self.assertEqual(summary["cmd_gaps_over_0_5s"], 0)

    def test_disable_stops(self):
        summary, rec = self.run_pair(fs.scenario_source("open"), args(enable_at=0.3, disable_at=1.0, duration=1.6))
        self.assertEqual(states(rec)[-1], ("IDLE", "disabled"))
        zero = next(z for z in summary["first_zero_cmd"] if z["event"] == "disable")
        self.assertLessEqual(zero["first_zero_after"], 0.2)

    def test_version_mismatch_disconnects(self):
        async def client(url):
            return await jc.run_once(url, Judge())
        summary, rec = self.run_pair(fs.scenario_source("open"), args(version="B-9.9", duration=0.5), client)
        self.assertIn("version_mismatch", [e["event"] for e in summary["events"]])
        self.assertEqual(summary["cmd_count"], 0)

    def test_client_retries_after_non_object_hello(self):
        async def scenario():
            connections = 0
            reconnected = asyncio.Event()

            async def reply(ws, *_):
                nonlocal connections
                connections += 1
                await ws.recv()
                if connections == 1:
                    await ws.send("[]")
                else:
                    reconnected.set()

            async with websockets.serve(reply, "127.0.0.1", 0) as server:
                url = f"ws://127.0.0.1:{server.sockets[0].getsockname()[1]}"
                task = asyncio.create_task(jc.run(url, JudgeConfig(), retry=0.01))
                try:
                    await asyncio.wait_for(reconnected.wait(), 2.0)
                finally:
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)

        asyncio.run(scenario())

    def test_fake_server_rejects_non_object_hello_without_starting_timer(self):
        class Socket:
            async def recv(self):
                return "null"

        server = fs.FakeServer(None, args())
        asyncio.run(server._session(Socket()))
        self.assertIsNone(server.t0)
        self.assertEqual(server.records[0]["event"], "no_hello")

    def test_duplicate_or_reversed_enable_cannot_start(self):
        judge = Judge()
        session = jc.Session(None, judge)

        def receive(seq, kind, **body):
            session.on_message(json.dumps(dict(type=kind, seq=seq, t=time.time(), **body)))

        receive(1, "enable", on=False)
        receive(2, "sensor", scan=fs.synth_scan(), robot_ok=True, safety="ok")
        receive(1, "enable", on=True)
        receive(2, "enable", on=True)
        self.assertFalse(judge.enabled)
        self.assertEqual(session.rx_seq, 2)
        receive(3, "enable", on=True)
        self.assertTrue(judge.enabled)

    def test_judge_silent_server_turns_auto_off(self):
        async def silent(url):                        # hello만 하고 cmd를 안 보내는 판단
            async with websockets.connect(url) as ws:
                await ws.send(json.dumps({"type": "hello", "seq": 0, "t": time.time(),
                                          "role": "judge", "version": fs.VERSION}))
                async for _ in ws:
                    pass
        summary, _ = self.run_pair(fs.scenario_source("open"), args(enable_at=0.2, duration=1.2), silent)
        self.assertIn("judge_lost", [e["event"] for e in summary["events"]])

    def test_invalid_cmd_does_not_keep_watchdog_alive_or_break_summary(self):
        async def send_bad_cmds(url):
            async with websockets.connect(url) as ws:
                await ws.send(json.dumps(dict(type="hello", seq=0, t=time.time(),
                                              role="judge", version=fs.VERSION)))
                for seq, invalid in enumerate(({}, {"v": True, "w": 0}, {"v": 0, "w": "zero"},
                                                {"v": float("nan"), "w": 0}, {"v": 1, "w": 0}), 1):
                    await ws.send("[]")
                    await ws.send(json.dumps(dict(type="cmd", seq=seq, t=time.time(), **invalid)))
                    await asyncio.sleep(0.06)
                seq = 6
                while True:
                    await ws.send(json.dumps(dict(type="cmd", seq=seq, t=time.time())))
                    seq += 1
                    await asyncio.sleep(0.06)

        summary, _ = self.run_pair(fs.scenario_source("open"), args(enable_at=0.2, duration=1.1),
                                   send_bad_cmds)
        self.assertIn("judge_lost", [e["event"] for e in summary["events"]])
        self.assertEqual(summary["cmd_count"], 0)
        self.assertGreaterEqual(summary["cmd_out_of_range"], 5)
        self.assertGreater(summary["bad_messages"], summary["cmd_out_of_range"])

    def test_recorded_gap_stops_judge_without_injected_gap(self):
        scan = fs.synth_scan()
        replay = fs.replay_source([(0, scan), (0.2, scan), (1.2, scan)], loop=False)
        _, records = asyncio.run(run_pair(None, args(enable_at=0.1, duration=1.55), replay=replay))
        self.assertIn(("FORWARD", "none"), states(records))
        self.assertIn(("STOP", "link_lost"), states(records))
        after = cmds(records, since=0.95)
        self.assertTrue(after and all(c["v"] == 0 and c["w"] == 0 for c in after))

    def test_server_close_reconnect_stays_stopped(self):
        _, rec = self.run_pair(fs.scenario_source("open"), args(enable_at=0.3, close_at=1.0, duration=2.5))
        events = [r["event"] for r in rec if "event" in r]
        self.assertEqual(events.count("connected"), 2)          # 다시 접속함
        self.assertIn("auto_off", events)
        back = [r["rx"] for r in rec if r.get("event") == "connected"][1]
        after = cmds(rec, since=back)
        self.assertTrue(after and all(c["v"] == 0 for c in after))   # 재접속만으로는 안 감

    def test_log_jsonl_records_latency_and_drop_reasons(self):
        import os, tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False) as f:
            log_path = f.name
        try:
            async def client(url):
                return await jc.run(url, JudgeConfig(), retry=0.2, log_jsonl=log_path)
            self.run_pair(fs.scenario_source("open"),
                          args(enable_at=0.3, stale=0.7, duration=1.4), client)
            with open(log_path, encoding="utf-8") as f:
                rows = [json.loads(line) for line in f if line.strip()]
        finally:
            if os.path.exists(log_path):
                os.unlink(log_path)
        sensor_rows = [r for r in rows if r.get("event") == "sensor_rx"]
        tick_rows = [r for r in rows if r.get("event") == "tick_tx"]
        self.assertTrue(any(r["accepted"] is True and r["drop_reason"] is None for r in sensor_rows))
        self.assertTrue(any(r["accepted"] is False and r["drop_reason"] == "too_old" for r in sensor_rows))
        self.assertTrue(any(r["last_sensor_seq"] is not None and r["last_sensor_t"] is not None
                            and r["state"] == "FORWARD" for r in tick_rows))


@unittest.skipIf(websockets is None, "websockets 패키지 없음")
class ReplayTest(unittest.TestCase):
    def test_replay_normalizes_and_paces(self):
        import math, os, tempfile
        lines = [{"stamp": 100.0, "angle_min": -math.pi, "angle_increment": 0.5, "range_min": 0.1,
                  "range_max": 8.0, "ranges": [1.0, float("nan"), float("inf"), 0.0, 9.0]},
                 {"stamp": 100.2, "angle_min": -math.pi, "angle_increment": 0.5, "ranges": [2.0] * 5}]
        with tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False) as f:
            for l in lines:
                f.write(json.dumps(l) + "\n")
        try:
            frames = fs.load_replay(f.name)
        finally:
            os.unlink(f.name)
        self.assertEqual(frames[0][1]["ranges"], [1.0, None, None, None, None])
        self.assertEqual(frames[0][1]["angle_step"], 0.5)
        schedule = fs.replay_source(frames, loop=False)
        due = list(schedule(0.0))
        self.assertEqual([scan["ranges"][0] for _, scan in due], [1.0, 2.0])
        self.assertAlmostEqual(due[1][0] - due[0][0], 0.2)
        self.assertEqual(list(schedule(0.1)), due[1:])
        self.assertEqual(list(schedule(0.5)), [])

    def test_replay_loops_and_resumes_at_next_frame(self):
        first, second = fs.synth_scan(), fs.synth_scan(front=0.4)
        due = fs.replay_source([(0, first), (2, second)])(0.5)
        self.assertEqual(next(due), (2, second))
        self.assertEqual(next(due), (2.1, first))


if __name__ == "__main__":
    unittest.main()
