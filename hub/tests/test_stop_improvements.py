"""잦은 정지 개선·안전 보강·B v0.2 비동기 프레임 워커 단위 테스트."""
import asyncio
import math
import time
import unittest

from judge import Judge, JudgeConfig, front_corridor, scan_diag
from judge_client import Session
from tests.test_state_machine import Sim, make_scan
from vision import pack_frame, unpack_frame


def mask_angles(scan: dict, lo_deg: float, hi_deg: float, value=None) -> dict:
    """[lo_deg, hi_deg] 범위 빔을 value로 덮어쓴 새 스캔을 돌려준다."""
    ranges = list(scan["ranges"])
    a0, step = scan["angle_min"], scan["angle_step"]
    for i in range(len(ranges)):
        ang = math.degrees(math.atan2(math.sin(a0 + i * step), math.cos(a0 + i * step)))
        if lo_deg <= ang <= hi_deg:
            ranges[i] = value
    return {**scan, "ranges": ranges}


class StopImprovementTest(unittest.TestCase):
    def test_stop_vs_clear_separation_keeps_forward_but_requires_clear_to_resume(self):
        # stop look ≈ 21.8° (우:-21.8~-7.3, 중:-7.3~7.3, 좌:7.3~21.8)
        # clear look ≈ 14.0° (좌:4.7~14.0)
        # 5°~13.5°를 None으로 만들면 clear_left는 거의 0%이지만 stop_left(7.3~21.8°)는 13.5~21.8°가 살아 >= 0.30
        base = make_scan()
        scan_clear_left_gap = mask_angles(base, 5.0, 13.5, None)
        cfg = JudgeConfig()
        r = front_corridor(scan_clear_left_gap, cfg)
        self.assertTrue(r.stop_observed)
        self.assertFalse(r.clear_observed)

        s = Sim(cfg)
        s.enable()
        self.assertEqual(s.run(base).state, "FORWARD")
        # 전진 중에는 stop_observed만 만족해도 계속 전진
        self.assertEqual(s.run(scan_clear_left_gap).state, "FORWARD")

    def test_outer_relaxation_caps_speed_but_center_unobserved_still_stops(self):
        base = make_scan()
        outer_left_none = mask_angles(base, 7.5, 22.0, None)
        center_none = mask_angles(base, -7.0, 7.0, None)

        # 기본(0.30)에서는 바깥 왼쪽 None이 정지
        s_strict = Sim(JudgeConfig())
        s_strict.enable()
        self.assertEqual(s_strict.run(base).state, "FORWARD")
        self.assertEqual(s_strict.run(outer_left_none).state, "STOP")

        # 바깥 완화(0.0) 시 전진 유지 + 감속 상한(0.08 m/s) 적용
        cfg_rel = JudgeConfig(outer_min_valid_ratio=0.0, outer_low_valid_v_max=0.08)
        s_rel = Sim(cfg_rel)
        s_rel.enable()
        self.assertEqual(s_rel.run(base).state, "FORWARD")
        out = s_rel.run(outer_left_none)
        self.assertEqual(out.state, "FORWARD")
        self.assertAlmostEqual(out.v, 0.08)

        # 하지만 중앙 묶음이 비면 바깥 완화 설정이어도 반드시 영구 정지
        out_c = s_rel.run(center_none)
        self.assertEqual((out_c.state, out_c.reason, out_c.v), ("STOP", "obstacle_front", 0.0))

    def test_scan_alive_failure_stops_even_if_front_center_present(self):
        # 360° 전체 중 98%를 None으로 만들고 정면 아주 일부만 남기면 scan_alive=False
        scan = make_scan()
        sparse_all = mask_angles(scan, -180.0, 180.0, None)
        sparse_all = mask_angles(sparse_all, -3.0, 3.0, 2.0)
        d = scan_diag(sparse_all, JudgeConfig())
        self.assertFalse(d["scan_alive"])
        s = Sim(JudgeConfig())
        s.enable()
        out = s.run(sparse_all)
        self.assertEqual((out.state, out.reason, out.v), ("STOP", "obstacle_front", 0.0))

    def test_near_hold_per_subsector_blocks_background_bypass_and_off_on(self):
        cfg = JudgeConfig(outer_min_valid_ratio=0.0, allow_outer_auto_resume=True)
        s = Sim(cfg)
        s.enable()
        self.assertEqual(s.run(make_scan()).state, "FORWARD")

        # 왼쪽 하위 구역(8°~20°)에 0.30 m 근접 물체 등장 -> 정지
        near_left = mask_angles(make_scan(), 8.0, 20.0, 0.30)
        self.assertEqual(s.run(near_left).state, "STOP")

        # 직후 왼쪽이 0.12 m 이내 사각(None)으로 빠짐 (오른쪽·중앙 배경은 3.0 m)
        blind_left = mask_angles(make_scan(), 8.0, 22.0, None)
        self.assertEqual(s.run(blind_left, seconds=0.5).state, "STOP")

        # 운영자가 OFF -> ON을 눌러도 왼쪽이 재관측되기 전엔 출발 거절
        s.enable(False)
        s.enable(True)
        self.assertEqual(s.j.last_refusal, "front_not_clear")
        self.assertEqual(s.run(blind_left).v, 0.0)

        # 왼쪽이 3.0 m로 정상 재관측되면 clear_confirm 뒤 재출발 가능
        s.run(make_scan(), seconds=0.5)
        s.enable(True)
        self.assertEqual(s.run(make_scan()).state, "FORWARD")

    def test_outer_auto_resume_and_chattering_latch(self):
        cfg = JudgeConfig(allow_outer_auto_resume=True, auto_resume_max_per_min=2)
        s = Sim(cfg)
        s.enable()
        base = make_scan()
        outer_left_none = mask_angles(base, 7.5, 22.0, None)
        self.assertEqual(s.run(base).state, "FORWARD")

        # 1회차·2회차 바깥 단발 미관측 -> 일시 정지 후 clear_confirm 통과 시 자동 재개
        for _ in range(2):
            self.assertEqual(s.run(outer_left_none).state, "STOP")
            self.assertEqual(s.run(base, seconds=0.5).state, "FORWARD")

        # 3회차(60초 내 2회 초과) -> 채터링 방지로 영구 잠금
        self.assertEqual(s.run(outer_left_none).state, "STOP")
        self.assertEqual(s.run(base, seconds=0.5).state, "STOP")
        self.assertTrue(s.j._restart_required)

    def test_turn_requires_fresh_person_false_and_stops_on_expiry(self):
        cfg = JudgeConfig(allow_test_turn=True, require_person_clear_for_turn=True)
        s = Sim(cfg)
        s.enable()
        self.assertEqual(s.run(make_scan()).state, "FORWARD")

        # 장애물 감지 이전에 들어온 person=False는 새 장애물의 회전 허가로 쓰면 안 됨
        s.j.on_person(False, s.now, s.now)
        s.now += 0.1
        obs = make_scan(front=0.4)
        out = s.run(obs)
        self.assertEqual((out.state, out.w), ("STOP", 0.0))
        out2 = s.run(obs)
        self.assertEqual((out2.state, out2.w), ("STOP", 0.0))

        # 장애물 감지 이후 촬영된 person=False가 들어오면 TURN 진입
        s.j.on_person(False, s.now, s.now)
        out3 = s.run(obs)
        self.assertEqual(out3.state, "TURN")
        self.assertNotEqual(out3.w, 0.0)

        # 회전 중 person 판정이 0.5초 만료되면 즉시 STOP, w=0.0
        out4 = s.run(obs, seconds=0.6)
        self.assertEqual((out4.state, out4.w), ("STOP", 0.0))

    def test_codex_review_fixes_wide_angle_between_tick_and_no_relaxed_turn(self):
        # 1) +30° 0.30 m(차체 폭 통로 안) 근접 후 None 전환 시 near_hold 작동
        cfg = JudgeConfig(outer_min_valid_ratio=0.0)
        s = Sim(cfg)
        s.enable()
        self.assertEqual(s.run(make_scan()).state, "FORWARD")
        wide_near = mask_angles(make_scan(), 29.0, 31.0, 0.30)
        self.assertEqual(s.run(wide_near).state, "STOP")
        blind_left = mask_angles(make_scan(), 8.0, 32.0, None)
        self.assertEqual(s.run(blind_left, seconds=0.5).state, "STOP")
        self.assertTrue(any(s.j._near_hold))

        # 2) 두 tick 사이에 잠깐 들어온 정지 거리 안 장애물도 건너뛰지 않고 영구 정지
        s2 = Sim(JudgeConfig(allow_outer_auto_resume=True))
        s2.enable()
        self.assertEqual(s2.run(make_scan()).state, "FORWARD")
        s2.now += 0.04
        s2.j.on_sensor({"t": s2.now, "scan": make_scan(front=0.30), "robot_ok": True, "safety": "ok"}, s2.now)
        s2.now += 0.04
        s2.j.on_sensor({"t": s2.now, "scan": make_scan(), "robot_ok": True, "safety": "ok"}, s2.now)
        out2 = s2.j.tick(s2.now)
        self.assertEqual((out2.state, out2.v), ("STOP", 0.0))
        self.assertTrue(s2.j._restart_required)

        # 3) 바깥 완화 상태에서는 TURN에 단 1틱도 진입하지 못함
        cfg3 = JudgeConfig(allow_test_turn=True, outer_min_valid_ratio=0.0)
        s3 = Sim(cfg3)
        s3.enable()
        self.assertEqual(s3.run(make_scan()).state, "FORWARD")
        obs_relaxed = mask_angles(make_scan(front=0.40), 8.0, 22.0, None)
        out_a = s3.run(obs_relaxed)
        out_b = s3.run(obs_relaxed)
        self.assertEqual((out_a.state, out_a.w), ("STOP", 0.0))
        self.assertEqual((out_b.state, out_b.w), ("STOP", 0.0))


class VisionAndWorkerTest(unittest.TestCase):
    def test_pack_and_unpack_frame(self):
        raw = pack_frame(42, 1700000000.25, b"\xff\xd8\xff\xd9")
        dec = unpack_frame(raw)
        self.assertIsNotNone(dec)
        self.assertEqual(dec.frame_id, 42)
        self.assertAlmostEqual(dec.capture_t, 1700000000.25)
        self.assertEqual(dec.jpeg, b"\xff\xd8\xff\xd9")
        self.assertIsNone(unpack_frame(b"short"))

    def test_async_worker_queue1_and_stale_discard(self):
        class FakeWS:
            def __init__(self):
                self.sent = []

            async def send(self, payload):
                self.sent.append(payload)

        class SlowDetector:
            def __init__(self):
                self.seen = []

            def detect_jpeg(self, jpeg: bytes):
                self.seen.append(jpeg)
                time.sleep(0.05)
                return True, 0.91

        async def scenario():
            j = Judge(JudgeConfig())
            ws = FakeWS()
            det = SlowDetector()
            sess = Session(ws, j, detector=det)
            sess.frame_req = True
            now_w = time.time()
            # f1이 추론을 시작한 뒤 f2·f3이 연속 도착하면 큐 크기 1이라 f2는 버리고 최신 f3만 처리
            sess.on_message(pack_frame(1, now_w, b"f1"))
            await asyncio.sleep(0.01)
            sess.on_message(pack_frame(2, now_w, b"f2"))
            sess.on_message(pack_frame(3, now_w, b"f3"))
            await asyncio.sleep(0.2)
            self.assertIn(b"f1", det.seen)
            self.assertIn(b"f3", det.seen)
            self.assertNotIn(b"f2", det.seen)
            self.assertEqual(j._current_person(time.monotonic()), True)
            self.assertTrue(any('"frame_req"' in m for m in ws.sent))
            sess.close()

            # 만료된 프레임은 on_person에 반영되지 않음
            j2 = Judge(JudgeConfig())
            sess2 = Session(FakeWS(), j2, detector=SlowDetector())
            sess2.on_message(pack_frame(9, time.time() - 2.0, b"old"))
            await asyncio.sleep(0.12)
            self.assertIsNone(j2._current_person(time.monotonic()))
            sess2.close()

        asyncio.run(scenario())


if __name__ == "__main__":
    unittest.main()
