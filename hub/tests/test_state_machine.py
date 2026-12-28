"""상태 머신 시나리오 테스트 (corridor 1.3).

로봇 없이 합성 라이다 값으로 돌린다. 실행: hub 폴더에서 `python3 -m unittest -v`
"""
import math
import unittest

from judge import Judge, JudgeConfig
from judge.scan import read_sectors

STEP = math.radians(1)          # 1도 간격, 360개 빔 (-180도부터)
COS30 = math.cos(math.radians(30))   # 정면 ±30도를 r로 채우면 차체 폭 통로(±0.2 m) 안 앞쪽 거리는 r·cos30


def make_scan(default=3.0, **zones):
    """zones: front/left/right/back=거리 또는 None(측정 불가). 각 구역은 ±30도로 채운다."""
    centers = {"front": 0, "left": 90, "right": -90, "back": 180}
    ranges = []
    for i in range(360):
        deg = -180 + i
        r = default
        for name, value in zones.items():
            diff = (deg - centers[name] + 180) % 360 - 180
            if abs(diff) <= 30:
                r = value
        ranges.append(r)
    return {"angle_min": -math.pi, "angle_step": STEP, "ranges": ranges}


class Sim:
    """0.1초 간격으로 sensor를 넣고 tick을 부르는 작은 도우미."""

    def __init__(self, cfg=None):
        self.j = Judge(cfg)
        self.now = 1000.0
        self.seq = 0

    def sensor(self, scan, robot_ok=True, age=0.0):
        self.seq += 1
        return self.j.on_sensor({"type": "sensor", "seq": self.seq, "t": self.now - age,
                                 "scan": scan, "odom": {}, "safety": "ok",
                                 "robot_ok": robot_ok}, self.now)

    def run(self, scan, seconds=0.1, **kw):
        out = None
        for _ in range(max(1, round(seconds / 0.1))):
            self.now += 0.1
            self.sensor(scan, **kw)
            out = self.j.tick(self.now)
        return out

    def enable(self, on=True):
        self.j.on_enable(on, self.now)

    def restart(self):
        self.enable(False)
        self.enable()


class ScanTest(unittest.TestCase):
    def test_sectors(self):
        cfg = JudgeConfig()
        f, l, r = read_sectors(make_scan(front=0.4, left=1.5, right=0.6), cfg)
        self.assertAlmostEqual(f.min_m, 0.4 * COS30)
        self.assertAlmostEqual(l.min_m, 1.5)
        self.assertAlmostEqual(r.min_m, 0.6)

    def test_invalid_values_are_unknown(self):
        cfg = JudgeConfig()
        for bad in (None, float("nan"), float("inf"), 0.0, 99.0):
            f, _, _ = read_sectors(make_scan(front=bad), cfg)
            self.assertFalse(f.observed, bad)
            self.assertFalse(f.clear_beyond(cfg.stop_dist), bad)

    def test_angle_range_0_to_2pi(self):
        # 0~2π로 오는 라이다도 같은 구역을 본다
        scan = make_scan(front=0.4)
        shifted = {"angle_min": 0.0, "angle_step": STEP,
                   "ranges": scan["ranges"][180:] + scan["ranges"][:180]}
        f, _, _ = read_sectors(shifted, JudgeConfig())
        self.assertAlmostEqual(f.min_m, 0.4 * COS30)


class StateMachineTest(unittest.TestCase):
    def test_starts_idle_with_zero_cmd(self):
        s = Sim()
        out = s.run(make_scan())
        self.assertEqual((out.state, out.v, out.w), ("IDLE", 0.0, 0.0))

    def test_enable_forward(self):
        s = Sim()
        s.enable()
        out = s.run(make_scan())
        self.assertEqual(out.state, "FORWARD")
        self.assertGreater(out.v, 0)
        self.assertLessEqual(out.v, s.j.cfg.v_max)

    def test_speed_clipped_to_limit(self):
        s = Sim(JudgeConfig(v_forward=0.5, v_max=0.15))
        s.enable()
        self.assertEqual(s.run(make_scan()).v, 0.15)

    def test_obstacle_stop(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        out = s.run(make_scan(front=0.4))
        self.assertEqual((out.state, out.reason, out.v, out.w), ("STOP", "obstacle_front", 0.0, 0.0))
        self.assertAlmostEqual(out.front_m, 0.4 * COS30, places=3)

    def test_turn_to_wider_side(self):
        for zones, sign in (({"left": 2.0, "right": 1.0}, 1), ({"left": 1.0, "right": 2.0}, -1)):
            s = Sim(JudgeConfig(allow_test_turn=True))
            s.enable()
            s.run(make_scan())
            out = s.run(make_scan(front=0.4, **zones), seconds=0.2)
            self.assertEqual(out.state, "TURN", zones)
            self.assertEqual(out.v, 0.0)
            self.assertEqual(math.copysign(1, out.w), sign, zones)

    def test_turn_then_forward_when_clear(self):
        s = Sim(JudgeConfig(allow_test_turn=True))
        s.enable()
        s.run(make_scan())
        s.run(make_scan(front=0.4, left=2.0, right=1.0), seconds=0.2)
        out = s.run(make_scan(), seconds=0.1)
        self.assertEqual(out.state, "TURN")          # 한 번 비었다고 바로 가지 않음
        out = s.run(make_scan(), seconds=0.5)
        self.assertEqual(out.state, "FORWARD")

    def test_no_free_space(self):
        s = Sim(JudgeConfig(allow_test_turn=True))
        s.enable()
        s.run(make_scan())
        out = s.run(make_scan(front=0.4, left=0.5, right=0.5), seconds=1.5)
        self.assertEqual((out.state, out.reason, out.v, out.w), ("STOP", "no_free_space", 0.0, 0.0))

    def test_turn_timeout_latches(self):
        s = Sim(JudgeConfig(allow_test_turn=True))
        s.enable()
        s.run(make_scan())
        self.assertEqual(s.run(make_scan(front=0.4, left=2.0), seconds=1.5).state, "TURN")
        out = s.run(make_scan(front=0.4, left=2.0), seconds=s.j.cfg.turn_timeout + 0.5)
        self.assertEqual((out.state, out.reason, out.w), ("STOP", "turn_timeout", 0.0))
        out = s.run(make_scan(front=0.4, left=2.0), seconds=2.0)
        self.assertEqual((out.state, out.reason, out.w), ("STOP", "turn_timeout", 0.0))
        self.assertEqual(s.run(make_scan(), seconds=0.5).state, "STOP")

    def test_disable(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.enable(False)
        out = s.run(make_scan())
        self.assertEqual((out.state, out.reason, out.v), ("IDLE", "disabled", 0.0))

    def test_link_lost_requires_new_start(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        for _ in range(6):                           # 0.6초 동안 sensor 없음
            s.now += 0.1
            out = s.j.tick(s.now)
        self.assertEqual((out.state, out.reason, out.v), ("STOP", "link_lost", 0.0))
        out = s.run(make_scan(), seconds=0.5)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))
        s.enable()
        self.assertEqual(s.run(make_scan()).state, "STOP")
        s.restart()
        out = s.run(make_scan())
        self.assertEqual(out.state, "FORWARD")

    def test_stale_sensor_dropped(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.now += 0.1
        self.assertFalse(s.sensor(make_scan(front=0.4), age=0.5))
        self.assertEqual(s.j.dropped_stale, 1)

    def test_malformed_sensor_does_not_refresh_timeout(self):
        for fields in ({"ranges": None}, {"angle_min": math.inf}, {"angle_step": 0.0}):
            with self.subTest(fields=fields):
                j = Judge()
                j.on_enable(True, 0.0)
                msg = {"t": 0.0, "scan": make_scan(), "robot_ok": True}
                self.assertTrue(j.on_sensor(msg, 0.0))
                self.assertEqual(j.tick(0.0).state, "FORWARD")
                bad_scan = {**msg["scan"], **fields}
                self.assertFalse(j.on_sensor({**msg, "t": 0.25, "scan": bad_scan}, 0.25))
                self.assertFalse(j.on_sensor({**msg, "t": math.nan}, 0.375))
                out = j.tick(0.5)
                self.assertEqual((out.state, out.reason, out.v, out.w),
                                 ("STOP", "link_lost", 0.0, 0.0))

    def test_clear_confirmation_requires_new_messages(self):
        s = Sim(JudgeConfig(allow_test_turn=True))
        s.enable()
        s.run(make_scan(front=0.4))
        clear = make_scan()
        s.run(clear)
        self.assertFalse(s.j.on_sensor(
            {"t": s.now, "scan": clear, "robot_ok": True}, s.now + 0.2))
        out = s.j.tick(s.now + 0.35)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))
        # 0.35초 공백 뒤 단 1프레임(총 2프레임)만으로는 재개하지 않고, 연속 확인(3프레임·0.3초) 후 재개한다.
        s.now += 0.35
        self.assertEqual(s.run(clear).state, "STOP")
        self.assertEqual(s.run(clear, seconds=0.4).state, "FORWARD")

    def test_default_does_not_auto_resume_on_republished_clear_scan(self):
        s = Sim()
        s.enable()
        s.run(make_scan(front=0.4))
        # A server can send its cached scan in multiple messages with new t/seq.
        out = s.run(make_scan(), seconds=0.5)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))

    def test_turn_checks_people_and_surroundings(self):
        for blocked in ("left", "right", "back", "person"):
            with self.subTest(blocked=blocked):
                s = Sim(JudgeConfig(allow_test_turn=True))
                s.enable()
                self.assertEqual(s.run(make_scan(front=0.4), seconds=0.2).state, "TURN")
                if blocked == "person":
                    s.j.on_person(True, s.now, s.now)
                    scan = make_scan(front=0.4)
                else:
                    scan = make_scan(front=0.4, **{blocked: 0.25})
                out = s.run(scan)
                self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))

    def test_turn_timeout_takes_priority_over_cleared_front(self):
        s = Sim(JudgeConfig(allow_test_turn=True, turn_timeout=0.5, clear_confirm=0.25))
        s.enable()
        self.assertEqual(s.run(make_scan(front=0.4), seconds=0.2).state, "TURN")
        s.now += 0.25
        s.sensor(make_scan())
        self.assertEqual(s.j.tick(s.now).state, "TURN")
        s.now += 0.25
        s.sensor(make_scan())
        out = s.j.tick(s.now)
        self.assertEqual((out.state, out.reason, out.v, out.w), ("STOP", "turn_timeout", 0.0, 0.0))

    def test_robot_lost_needs_restart(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        out = s.run(make_scan(), robot_ok=False)
        self.assertEqual((out.state, out.reason, out.v), ("IDLE", "robot_lost", 0.0))
        out = s.run(make_scan(), seconds=0.5)
        self.assertEqual(out.state, "IDLE")
        s.enable()  # 같은 on:true를 다시 받는 것으로는 해제되지 않는다.
        self.assertEqual(s.run(make_scan()).state, "IDLE")
        s.restart()
        self.assertEqual(s.run(make_scan()).state, "FORWARD")

    def test_front_unknown_stops(self):
        s = Sim(JudgeConfig(allow_test_turn=True))
        s.enable()
        s.run(make_scan())
        out = s.run(make_scan(front=None), seconds=0.4)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))
        self.assertIsNone(out.front_m)

    def test_frame_req_within_distance(self):
        s = Sim()
        s.enable()
        self.assertFalse(s.run(make_scan(front=2.0)).frame_req)
        self.assertTrue(s.run(make_scan(front=0.9)).frame_req)


class PersonTest(unittest.TestCase):
    def setUp(self):
        self.s = Sim()
        self.s.enable()
        self.s.run(make_scan())

    def person(self, value):
        self.s.j.on_person(value, self.s.now, self.s.now)

    def test_person_stops_early_and_holds(self):
        self.person(True)
        out = self.s.run(make_scan(front=0.9, left=2.0))
        self.assertEqual((out.state, out.reason), ("STOP", "person"))
        for _ in range(30):                           # 3초 동안 사람이 그대로
            self.person(True)
            out = self.s.run(make_scan(front=0.9, left=2.0))
        self.assertEqual((out.state, out.reason, out.w), ("STOP", "person", 0.0))

    def test_person_leaves_then_requires_new_start(self):
        self.person(True)
        self.s.run(make_scan(front=0.4, left=2.0))
        self.person(False)
        out = self.s.run(make_scan(), seconds=0.5)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))
        self.s.restart()
        out = self.s.run(make_scan())
        self.assertEqual(out.state, "FORWARD")

    def test_unknown_keeps_stop(self):
        out = self.s.run(make_scan(front=0.4, left=2.0), seconds=1.5)
        self.assertIsNone(out.person)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))

    def test_no_person_detection_does_not_allow_turn(self):
        self.person(False)
        out = self.s.run(make_scan(front=0.4, left=2.0), seconds=0.3)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))

    def test_old_person_result_is_unknown(self):
        self.s.j.on_person(True, self.s.now - 1.0, self.s.now)
        out = self.s.run(make_scan())
        self.assertIsNone(out.person)

    def test_late_negative_does_not_replace_newer_person_detection(self):
        self.person(True)
        self.s.j.on_person(False, self.s.now - 0.05, self.s.now)
        out = self.s.run(make_scan(front=0.4))
        self.assertIs(out.person, True)
        self.assertEqual((out.state, out.reason), ("STOP", "person"))

    def test_expired_detection_and_link_loss_do_not_release_stop(self):
        s = Sim(JudgeConfig(allow_test_turn=True))
        s.enable()
        s.run(make_scan())
        s.j.on_person(True, s.now, s.now)
        self.assertEqual(s.run(make_scan(front=0.4)).state, "STOP")
        out = s.run(make_scan(front=0.4), seconds=1.5)
        self.assertIsNone(out.person)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))

        s.now += 0.6
        self.assertEqual(s.j.tick(s.now).reason, "link_lost")
        s.enable()  # 관측 복구 전에 보낸 시작 요청은 유효하지 않다.
        out = s.run(make_scan(), seconds=0.5)
        self.assertEqual((out.state, out.v, out.w), ("STOP", 0.0, 0.0))


class ReviewFixTest(unittest.TestCase):
    """12/11 Claude·Codex 교차 검토에서 합의한 수정 (A~E, 회전 대각선 사각)."""

    def msg(self, t, scan=None, robot_ok=True, safety="ok"):
        return {"type": "sensor", "t": t, "scan": scan or make_scan(), "robot_ok": robot_ok, "safety": safety}

    def test_a_sender_clock_slightly_ahead_is_accepted(self):
        j = Judge()
        self.assertTrue(j.on_sensor(self.msg(1000.05), 1000.0))      # 보낸 쪽이 0.05초 앞섬
        self.assertFalse(j.on_sensor(self.msg(1000.5), 1000.1))      # 0.4초 앞섬: 버림
        j2 = Judge()
        self.assertFalse(j2.on_sensor(self.msg(999.6), 1000.0))      # 0.4초 지남: 버림

    def test_a_timeouts_use_local_clock(self):
        # 이쪽 단조 시계(now)와 벽시계(wall_now)가 달라도 타임아웃은 now로 잰다
        j = Judge()
        j.on_enable(True, 5.0)
        self.assertTrue(j.on_sensor(self.msg(2000.0), 5.1, wall_now=2000.02))
        self.assertEqual(j.tick(5.1).state, "FORWARD")
        self.assertEqual(j.tick(5.55).state, "FORWARD")
        out = j.tick(5.6)
        self.assertEqual((out.state, out.reason), ("STOP", "link_lost"))

    def test_a_person_with_sender_clock_ahead_stops(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.j.on_person(True, s.now + 0.02, s.now)
        out = s.run(make_scan())
        self.assertEqual((out.state, out.reason, out.person), ("STOP", "person", True))

    def test_b_box_at_corner_of_robot_width_stops(self):
        scan = make_scan()
        for deg in (20, 21, 22):                          # 0.4 m, 옆으로 0.14~0.15 m
            scan["ranges"][180 + deg] = 0.4
        s = Sim()
        s.enable()
        s.run(make_scan())
        out = s.run(scan)
        self.assertEqual((out.state, out.reason, out.v), ("STOP", "obstacle_front", 0.0))

    def test_b_side_wall_outside_width_does_not_stop(self):
        scan = make_scan()
        for deg in range(35, 60):                         # 0.6 m, 옆으로 0.34 m 이상: 통로 밖
            scan["ranges"][180 + deg] = 0.6
        s = Sim()
        s.enable()
        self.assertEqual(s.run(scan, seconds=0.3).state, "FORWARD")

    def test_b_corridor_edge_unobserved_stops(self):
        scan = make_scan()
        for deg in range(-21, 22):
            if abs(deg) > 5:
                scan["ranges"][180 + deg] = None          # 가운데만 보이고 통로 가장자리가 안 보임
        s = Sim()
        s.enable()
        s.run(make_scan())
        out = s.run(scan)
        self.assertEqual((out.state, out.v), ("STOP", 0.0))

    def test_c_boot_robot_lost_then_first_start_works(self):
        for kw in ({"robot_ok": False}, {"safety": "estop"}):
            with self.subTest(kw=kw):
                j = Judge()
                n = 0.0
                for _ in range(3):
                    n += 0.1
                    j.on_sensor(self.msg(n, **kw), n)
                    j.tick(n)
                for _ in range(3):
                    n += 0.1
                    j.on_sensor(self.msg(n), n)
                    j.tick(n)
                j.on_enable(True, n)                      # 끄기 없이 첫 시작
                n += 0.1
                j.on_sensor(self.msg(n), n)
                self.assertEqual(j.tick(n).state, "FORWARD")

    def test_c_start_refused_while_robot_lost_then_accepted(self):
        j = Judge()
        j.on_sensor(self.msg(0.1, robot_ok=False), 0.1)
        j.on_enable(True, 0.1)
        self.assertFalse(j.enabled)
        self.assertEqual(j.last_refusal, "robot_lost")
        j.on_sensor(self.msg(0.2), 0.2)
        j.on_enable(True, 0.2)                            # 정상화 뒤 다시 시작
        j.on_sensor(self.msg(0.3), 0.3)
        self.assertEqual(j.tick(0.3).state, "FORWARD")

    def test_c_running_fault_still_needs_off_on(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.run(make_scan(), robot_ok=False)
        s.run(make_scan(), seconds=0.5)
        s.enable()
        self.assertEqual(s.j.last_refusal, "restart_needs_off_first")
        self.assertEqual(s.run(make_scan()).state, "IDLE")
        s.restart()
        self.assertEqual(s.run(make_scan()).state, "FORWARD")

    def test_d_enable_before_first_sensor_waits(self):
        j = Judge()
        j.on_enable(True, 0.0)
        out = j.tick(0.05)
        self.assertEqual((out.state, out.v, out.w), ("IDLE", 0.0, 0.0))
        self.assertNotEqual(out.reason, "link_lost")
        j.on_sensor(self.msg(0.1), 0.1)
        self.assertEqual(j.tick(0.1).state, "FORWARD")

    def test_d_enable_without_any_sensor_becomes_link_lost(self):
        j = Judge()
        j.on_enable(True, 0.0)
        out = j.tick(0.5)
        self.assertEqual((out.state, out.reason, out.v), ("STOP", "link_lost", 0.0))

    def test_e_refusal_is_recorded_and_pressing_on_again_works(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.run(make_scan(front=0.4))                       # 정지 (잠금)
        s.enable(False)
        s.enable()                                        # 아직 앞이 막힘: 거절
        self.assertEqual(s.j.last_refusal, "front_not_clear")
        self.assertEqual(s.j.refused_starts, 1)
        s.run(make_scan(), seconds=0.5)                   # 치움
        s.enable()                                        # 끄기 없이 on만 다시
        self.assertEqual(s.run(make_scan()).state, "FORWARD")
        self.assertIsNone(s.j.last_refusal)

    def test_duplicate_on_while_running_is_ignored(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.run(make_scan(front=0.4))
        s.enable()                                        # 재접속 동기화로 온 on
        self.assertEqual(s.run(make_scan(), seconds=0.5).state, "STOP")

    def test_turn_diagonal_blind_spot(self):
        scan = make_scan(front=0.4)
        scan["ranges"][180 + 45] = 0.10                   # 정면·옆 구역 사이 45°에 가까운 물체
        s = Sim(JudgeConfig(allow_test_turn=True))
        s.enable()
        s.run(make_scan())
        out = s.run(scan, seconds=0.3)
        self.assertEqual((out.state, out.w), ("STOP", 0.0))


class ReviewFix2Test(unittest.TestCase):
    """12/11 Codex 3차 검토: 끊김 잠금, 첫 sensor 대기 기한, 정면 좌·중·우 관측."""

    def msg(self, t, scan=None):
        return {"type": "sensor", "t": t, "scan": scan or make_scan(), "robot_ok": True, "safety": "ok"}

    def test_disconnect_then_reconnect_on_needs_confirmed_clear(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.j.on_disconnect(s.now)
        s.now += 2.0
        s.j.on_enable(False, s.now, sync=True)         # 재접속 직후 서버의 동기화 off
        s.run(make_scan(), seconds=0.5)
        s.enable()                                     # 운영자 off 없이 on: 재시작 준비 아님
        self.assertEqual(s.j.last_refusal, "restart_needs_off_first")
        out = s.run(make_scan())
        self.assertEqual((out.v, out.w), (0.0, 0.0))
        s.restart()
        self.assertEqual(s.run(make_scan()).state, "FORWARD")

    def test_refused_restart_then_disconnect_then_sync_on_stays(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.run(make_scan(front=0.4))
        s.enable(False)
        s.enable()
        self.assertEqual(s.j.last_refusal, "front_not_clear")
        s.j.on_disconnect(s.now)                       # armed가 남아 있으면 안 됨
        s.run(make_scan(), 0.5)
        s.j.on_enable(True, s.now, sync=True)
        out = s.run(make_scan(), 0.5)
        self.assertEqual((out.v, out.w), (0.0, 0.0))
        s.enable()
        self.assertEqual(s.run(make_scan()).v, 0.0)

    def test_sync_on_never_starts(self):
        s = Sim()
        s.run(make_scan(), 0.5)
        s.j.on_enable(True, s.now, sync=True)
        self.assertEqual(s.j.last_refusal, "sync_on_ignored")
        self.assertEqual(s.run(make_scan(), 0.5).v, 0.0)
        s.enable()
        self.assertEqual(s.run(make_scan()).state, "FORWARD")

    def test_cut_scan_is_not_observed(self):
        cfg = JudgeConfig()
        cut = {"angle_min": math.radians(-15), "angle_step": STEP, "ranges": [3.0] * 31}
        self.assertFalse(read_sectors(cut, cfg)[0].observed)
        sparse = make_scan()
        for deg in range(-30, 31):
            sparse["ranges"][180 + deg] = None
        for deg in (-15, 0, 15):
            sparse["ranges"][180 + deg] = 3.0
        self.assertFalse(read_sectors(sparse, cfg)[0].observed)
        s = Sim()
        s.enable()
        self.assertEqual(s.run(sparse).v, 0.0)
        self.assertTrue(read_sectors(make_scan(), cfg)[0].observed)

    def test_coarse_scan_is_not_observed(self):
        coarse = {"angle_min": -0.2, "angle_step": 0.2, "ranges": [2.0, 2.0, 2.0]}
        self.assertFalse(read_sectors(coarse, JudgeConfig())[0].observed)
        s = Sim()
        s.enable()
        self.assertEqual(s.run(coarse, seconds=0.5).v, 0.0)
        s2 = Sim()
        s2.enable()
        s2.run(make_scan())
        s2.run(make_scan(front=0.4))
        s2.run(coarse, seconds=0.5)
        s2.restart()
        self.assertEqual(s2.run(coarse, seconds=0.5).v, 0.0)

    def test_disconnect_while_running_then_duplicate_on_stays_stopped(self):
        s = Sim()
        s.enable()
        s.run(make_scan())
        s.j.on_disconnect(s.now)
        s.enable()
        out = s.run(make_scan(), 1.0)
        self.assertEqual((out.state, out.reason, out.v), ("STOP", "link_lost", 0.0))

    def test_first_sensor_after_deadline_does_not_move(self):
        j = Judge()
        j.on_enable(True, 0.0)
        self.assertTrue(j.on_sensor(self.msg(0.7), 0.7))
        out = j.tick(0.7)
        self.assertEqual((out.state, out.reason, out.v), ("STOP", "link_lost", 0.0))

    def test_old_sensor_then_fresh_within_deadline_starts(self):
        j = Judge()
        j.on_sensor(self.msg(0.0), 0.0)
        j.on_enable(True, 5.0)
        self.assertTrue(j.on_sensor(self.msg(5.2), 5.2))
        self.assertEqual(j.tick(5.2).state, "FORWARD")

    def test_front_needs_left_center_right_coverage(self):
        cfg = JudgeConfig()
        scan = make_scan()
        for deg in range(-30, 31):
            scan["ranges"][180 + deg] = None
        scan["ranges"][180] = 3.0
        self.assertFalse(read_sectors(scan, cfg)[0].observed)
        scan2 = make_scan()
        for deg in range(-21, -7):
            scan2["ranges"][180 + deg] = None
        self.assertFalse(read_sectors(scan2, cfg)[0].observed)
        s = Sim()
        s.enable()
        out = s.run(scan)
        self.assertEqual((out.state, out.v), ("STOP", 0.0))


if __name__ == "__main__":
    unittest.main()
