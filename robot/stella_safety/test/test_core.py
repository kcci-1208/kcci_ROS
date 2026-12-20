"""stella_safety.core 단위 테스트. ROS 없이 `python -m unittest` 로 돈다."""

import math
import unittest

from stella_safety.core import (
    MODE_BOOT,
    MODE_ESTOP,
    MODE_OK,
    MODE_TIMEOUT,
    Params,
    SafetyCore,
    clamp,
    front_min_distance,
)


def make_core(**overrides):
    """스캔이 정상으로 들어오는 상태의 코어. 근접 정지 시험이 아니면 앞이 멀리 비어 있다."""
    core = SafetyCore(Params(**overrides))
    core.on_scan(5.0, now=0.0)
    return core


class BootTest(unittest.TestCase):
    def test_boot_outputs_zero_until_first_command(self):
        core = make_core()
        out = core.step(now=0.1)
        self.assertEqual((out.v, out.w, out.mode), (0.0, 0.0, MODE_BOOT))
        self.assertIsNone(out.last_cmd_age)

    def test_first_command_starts_motion(self):
        core = make_core()
        core.on_cmd(0.1, 0.0, now=1.0)
        out = core.step(now=1.05)
        self.assertEqual(out.mode, MODE_OK)
        self.assertAlmostEqual(out.v, 0.1)


class TimeoutTest(unittest.TestCase):
    def test_zero_after_timeout(self):
        core = make_core()
        core.on_scan(5.0, now=1.0)
        core.on_cmd(0.1, 0.5, now=1.0)
        # 0.5초 이내: 계속 움직임
        out = core.step(now=1.4)
        self.assertEqual(out.mode, MODE_OK)
        self.assertAlmostEqual(out.v, 0.1)
        # 0.5초를 넘기면 0 + timeout
        core.on_scan(5.0, now=1.55)
        out = core.step(now=1.6)
        self.assertEqual((out.v, out.w, out.mode), (0.0, 0.0, MODE_TIMEOUT))
        self.assertAlmostEqual(out.last_cmd_age, 0.6)

    def test_zero_keeps_being_published_while_timed_out(self):
        core = make_core()
        core.on_cmd(0.1, 0.0, now=0.0)
        for t in (0.6, 1.0, 5.0, 60.0):
            core.on_scan(5.0, now=t)
            out = core.step(now=t)
            self.assertEqual((out.v, out.w, out.mode), (0.0, 0.0, MODE_TIMEOUT))

    def test_new_command_resumes_after_timeout(self):
        core = make_core()
        core.on_cmd(0.1, 0.0, now=0.0)
        core.on_scan(5.0, now=1.0)
        self.assertEqual(core.step(now=1.0).mode, MODE_TIMEOUT)
        core.on_cmd(0.1, 0.0, now=1.1)
        self.assertEqual(core.step(now=1.15).mode, MODE_OK)

    def test_nan_command_is_ignored_and_times_out(self):
        core = make_core()
        self.assertTrue(core.on_cmd(0.1, 0.0, now=0.0))
        self.assertFalse(core.on_cmd(float('nan'), 0.0, now=0.4))
        self.assertFalse(core.on_cmd(0.1, float('inf'), now=0.45))
        core.on_scan(5.0, now=0.6)
        out = core.step(now=0.6)       # 마지막 유효 명령은 now=0.0
        self.assertEqual((out.v, out.mode), (0.0, MODE_TIMEOUT))


class LimitTest(unittest.TestCase):
    def test_linear_is_clamped_both_directions(self):
        core = make_core(max_linear=0.2)
        core.on_cmd(1.0, 0.0, now=0.0)
        self.assertAlmostEqual(core.step(now=0.1).v, 0.2)
        core.on_cmd(-1.0, 0.0, now=0.2)
        self.assertAlmostEqual(core.step(now=0.3).v, -0.2)

    def test_angular_is_clamped(self):
        core = make_core(max_angular=1.5)
        core.on_cmd(0.0, 9.0, now=0.0)
        self.assertAlmostEqual(core.step(now=0.1).w, 1.5)
        core.on_cmd(0.0, -9.0, now=0.2)
        self.assertAlmostEqual(core.step(now=0.3).w, -1.5)

    def test_values_below_limit_pass_through(self):
        core = make_core()
        core.on_cmd(0.1, -0.7, now=0.0)
        out = core.step(now=0.1)
        self.assertAlmostEqual(out.v, 0.1)
        self.assertAlmostEqual(out.w, -0.7)

    def test_clamp_helper(self):
        self.assertEqual(clamp(5, 2), 2)
        self.assertEqual(clamp(-5, 2), -2)
        self.assertEqual(clamp(1, 2), 1)


class EstopTest(unittest.TestCase):
    def test_estop_overrides_auto_even_if_commands_keep_coming(self):
        core = make_core()
        core.on_cmd(0.15, 0.3, now=0.0)
        core.set_estop(True)
        for t in (0.1, 0.2, 0.3):
            core.on_cmd(0.15, 0.3, now=t)       # 입력이 계속 들어와도
            out = core.step(now=t)
            self.assertEqual((out.v, out.w, out.mode), (0.0, 0.0, MODE_ESTOP))

    def test_estop_blocks_even_at_boot(self):
        core = make_core()
        core.set_estop(True)
        self.assertEqual(core.step(now=0.1).mode, MODE_ESTOP)

    def test_estop_stays_until_explicit_release(self):
        core = make_core()
        core.on_cmd(0.1, 0.0, now=0.0)
        core.set_estop(True)
        core.on_scan(5.0, now=100.0)
        core.on_cmd(0.1, 0.0, now=100.0)
        self.assertEqual(core.step(now=100.0).mode, MODE_ESTOP)   # 시간이 지나도 풀리지 않음
        core.set_estop(False)
        out = core.step(now=100.05)
        self.assertEqual(out.mode, MODE_OK)
        self.assertAlmostEqual(out.v, 0.1)

    def test_release_without_fresh_command_is_timeout(self):
        core = make_core()
        core.on_cmd(0.1, 0.0, now=0.0)
        core.set_estop(True)
        core.on_scan(5.0, now=10.0)
        core.set_estop(False)
        self.assertEqual(core.step(now=10.0).mode, MODE_TIMEOUT)


class ProximityTest(unittest.TestCase):
    def test_forward_blocked_when_front_is_close(self):
        core = make_core(front_stop_m=0.25)
        core.on_scan(0.20, now=0.0)
        core.on_cmd(0.1, 0.4, now=0.0)
        out = core.step(now=0.05)
        self.assertEqual(out.mode, MODE_OK)
        self.assertEqual(out.v, 0.0)
        self.assertAlmostEqual(out.w, 0.4)       # 회전은 허용
        self.assertTrue(out.blocked_forward)

    def test_reverse_is_allowed_when_front_is_close(self):
        core = make_core()
        core.on_scan(0.10, now=0.0)
        core.on_cmd(-0.1, 0.0, now=0.0)
        out = core.step(now=0.05)
        self.assertAlmostEqual(out.v, -0.1)
        self.assertFalse(out.blocked_forward)

    def test_forward_allowed_when_front_is_clear(self):
        core = make_core(front_stop_m=0.25)
        core.on_scan(0.30, now=0.0)
        core.on_cmd(0.1, 0.0, now=0.0)
        self.assertAlmostEqual(core.step(now=0.05).v, 0.1)

    def test_exactly_at_threshold_is_not_blocked(self):
        core = make_core(front_stop_m=0.25)
        core.on_scan(0.25, now=0.0)
        core.on_cmd(0.1, 0.0, now=0.0)
        self.assertAlmostEqual(core.step(now=0.05).v, 0.1)

    def test_no_valid_front_reading_is_treated_as_clear(self):
        core = make_core()
        core.on_scan(None, now=0.0)
        core.on_cmd(0.1, 0.0, now=0.0)
        self.assertAlmostEqual(core.step(now=0.05).v, 0.1)

    # ---- 가까웠다가 갑자기 측정 불가(None)가 되는 경우 (12/15 거치대 시험의 틈) ----

    def test_front_becoming_none_right_after_near_keeps_forward_blocked(self):
        core = make_core(front_stop_m=0.25, near_hold=True)
        core.on_scan(0.20, now=0.0)                  # 가까움
        core.on_scan(None, now=0.1)                  # 0.12 m보다 가까워져 라이다가 값을 못 냄
        core.on_cmd(0.1, 0.3, now=0.1)
        out = core.step(now=0.15)
        self.assertEqual(out.v, 0.0)
        self.assertTrue(out.blocked_forward)
        self.assertAlmostEqual(out.w, 0.3)           # 회전은 허용

    def test_reverse_is_allowed_while_near_hold(self):
        core = make_core(near_hold=True)
        core.on_scan(0.20, now=0.0)
        core.on_scan(None, now=0.1)
        core.on_cmd(-0.1, 0.0, now=0.1)
        out = core.step(now=0.15)
        self.assertAlmostEqual(out.v, -0.1)
        self.assertFalse(out.blocked_forward)

    def test_near_hold_does_not_expire_while_none_continues(self):
        core = make_core(near_hold=True)
        core.on_scan(0.20, now=0.0)
        for t in (0.1, 0.5, 1.0, 2.0, 5.0, 20.0):    # 코앞 물체가 계속 있어 None이 이어짐
            core.on_scan(None, now=t)
            core.on_cmd(0.1, 0.0, now=t)
            self.assertEqual(core.step(now=t).v, 0.0, t)

    def test_near_hold_ends_when_far_value_is_measured(self):
        core = make_core(near_hold=True)
        core.on_scan(0.20, now=0.0)
        core.on_scan(None, now=0.1)
        core.on_scan(1.4, now=3.0)                   # 물체가 치워져 먼 값이 보임
        core.on_cmd(0.1, 0.0, now=3.0)
        self.assertAlmostEqual(core.step(now=3.05).v, 0.1)
        core.on_scan(None, now=3.2)                  # 이후 None은 앞이 빈 것
        core.on_cmd(0.1, 0.0, now=3.2)
        self.assertAlmostEqual(core.step(now=3.25).v, 0.1)

    def test_rotation_is_allowed_during_near_hold(self):
        core = make_core(near_hold=True)
        core.on_scan(0.20, now=0.0)
        core.on_scan(None, now=0.1)
        core.on_cmd(0.0, 0.8, now=0.1)               # 제자리 회전으로 빠져나올 수 있어야 한다
        self.assertAlmostEqual(core.step(now=0.15).w, 0.8)

    def test_clear_reading_ends_near_hold(self):
        core = make_core(front_stop_m=0.25, near_hold=True)
        core.on_scan(0.20, now=0.0)
        core.on_scan(0.60, now=0.2)                  # 물러남: 먼 값이 측정됨
        core.on_scan(None, now=0.3)                  # 이후 None은 앞이 빈 것
        core.on_cmd(0.1, 0.0, now=0.3)
        self.assertAlmostEqual(core.step(now=0.35).v, 0.1)

    def test_none_without_prior_near_is_still_clear(self):
        core = make_core(near_hold=True)            # 처음부터 앞이 빔(예: 8 m 밖 복도)
        core.on_scan(None, now=0.0)
        core.on_cmd(0.1, 0.0, now=0.0)
        self.assertAlmostEqual(core.step(now=0.05).v, 0.1)

    def test_near_hold_can_be_disabled(self):
        core = make_core(near_hold=False)
        core.on_scan(0.20, now=0.0)
        core.on_scan(None, now=0.1)
        core.on_cmd(0.1, 0.0, now=0.1)
        self.assertAlmostEqual(core.step(now=0.15).v, 0.1)

    def test_flicker_near_none_near_stays_blocked(self):
        # 12/15 기록: 0.12 m 근처에서 값이 있다 없다 하는 동안 전진이 다시 나가면 안 된다
        core = make_core(front_stop_m=0.25, near_hold=True)
        t = 0.0
        for front in (0.14, None, 0.12, None, None, 0.14, None):
            core.on_scan(front, now=t)
            core.on_cmd(0.1, 0.0, now=t)
            self.assertEqual(core.step(now=t + 0.01).v, 0.0, (t, front))
            t += 0.13

    def test_proximity_can_be_disabled(self):
        core = make_core(proximity_enabled=False)
        core.on_scan(0.05, now=0.0)
        core.on_cmd(0.1, 0.0, now=0.0)
        self.assertAlmostEqual(core.step(now=0.05).v, 0.1)

    def test_no_scan_yet_blocks_forward(self):
        core = SafetyCore(Params())              # 스캔을 한 번도 못 받음
        core.on_cmd(0.1, 0.0, now=0.0)
        out = core.step(now=0.05)
        self.assertEqual(out.v, 0.0)
        self.assertTrue(out.blocked_forward)

    def test_scan_gap_blocks_forward_then_recovers(self):
        core = SafetyCore(Params(scan_timeout_s=2.0))
        core.on_scan(5.0, now=0.0)
        # 스캔이 2초 안: 전진 가능
        core.on_cmd(0.1, 0.0, now=1.9)
        self.assertAlmostEqual(core.step(now=1.95).v, 0.1)
        # 2초를 넘기면(라이다 끊김) 전진만 막힘, 명령은 살아 있어도
        core.on_cmd(0.1, 0.3, now=2.4)
        out = core.step(now=2.45)
        self.assertEqual(out.v, 0.0)
        self.assertAlmostEqual(out.w, 0.3)
        self.assertTrue(out.blocked_forward)
        # 스캔이 돌아오면 다시 전진 가능
        core.on_scan(5.0, now=7.0)
        core.on_cmd(0.1, 0.0, now=7.0)
        self.assertAlmostEqual(core.step(now=7.05).v, 0.1)

    def test_scan_age_and_stale(self):
        core = SafetyCore(Params(scan_timeout_s=2.0))
        self.assertIsNone(core.scan_age(now=0.0))        # 한 번도 못 받음
        self.assertTrue(core.scan_stale(now=0.0))        # 부팅 직후도 끊긴 것으로 본다
        core.on_scan(5.0, now=1.0)
        self.assertAlmostEqual(core.scan_age(now=2.5), 1.5)
        self.assertFalse(core.scan_stale(now=2.5))
        self.assertFalse(core.scan_stale(now=3.0))       # 정확히 2초는 아직 끊긴 것이 아님
        self.assertTrue(core.scan_stale(now=3.01))

    def test_repeated_short_gaps_like_lidar_dropouts(self):
        """실측 패턴: 라이다가 약 7초 멈췄다 스스로 돌아오는 일이 반복돼도, 멈춘 동안만 전진을 막고
        돌아오면 바로 전진을 허용한다. 끊기는 동안 후진·회전은 막지 않는다."""
        core = SafetyCore(Params(scan_timeout_s=2.0))
        t = 0.0
        for gap_start in (10.0, 100.0, 190.0):           # 세 번 끊김
            # 끊기기 직전까지 0.13초 간격으로 스캔
            while t < gap_start:
                core.on_scan(5.0, now=t)
                t += 0.13
            core.on_cmd(0.1, 0.0, now=gap_start + 3.0)    # 끊긴 지 3초: 전진 막힘
            self.assertEqual(core.step(now=gap_start + 3.05).v, 0.0)
            core.on_cmd(-0.1, 0.4, now=gap_start + 3.1)   # 후진과 회전은 허용
            out = core.step(now=gap_start + 3.15)
            self.assertAlmostEqual(out.v, -0.1)
            self.assertAlmostEqual(out.w, 0.4)
            self.assertEqual(out.mode, 'ok')
            t = gap_start + 7.0                           # 약 7초 뒤 복구
            core.on_scan(5.0, now=t)
            core.on_cmd(0.1, 0.0, now=t)
            self.assertAlmostEqual(core.step(now=t + 0.05).v, 0.1)

    def test_no_recovery_keeps_blocking_forward_only(self):
        """복구하지 못하는 끊김(실측에서 2회)이 길게 이어져도 정지(estop)로 바뀌지 않고, 전진만 막힌다."""
        core = SafetyCore(Params(scan_timeout_s=2.0))
        core.on_scan(5.0, now=0.0)
        for t in (5.0, 60.0, 600.0):
            core.on_cmd(0.1, 0.2, now=t)
            out = core.step(now=t + 0.05)
            self.assertEqual(out.v, 0.0)
            self.assertAlmostEqual(out.w, 0.2)
            self.assertEqual(out.mode, 'ok')
            self.assertTrue(out.blocked_forward)


class FrontMinDistanceTest(unittest.TestCase):
    INC = math.radians(10)       # 10도 간격, -180 ~ 170 도 (36개)

    def _ranges(self, default=5.0, **at_deg):
        ranges = [default] * 36
        for deg, r in at_deg.items():
            ranges[(int(deg[1:]) + 180) // 10] = r
        return ranges

    def test_closest_reading_in_front_window(self):
        r = self._ranges(d0=0.8, d20=0.4)     # 정면 0도 0.8 m, 20도 0.4 m
        got = front_min_distance(r, -math.pi, self.INC, 30.0, 0.12, 10.0)
        self.assertAlmostEqual(got, 0.4)

    def test_obstacle_beside_robot_is_ignored(self):
        r = self._ranges(d90=0.2, d170=0.2)  # 옆·뒤의 가까운 물체
        got = front_min_distance(r, -math.pi, self.INC, 30.0, 0.12, 10.0)
        self.assertAlmostEqual(got, 5.0)

    def test_invalid_values_are_ignored(self):
        r = self._ranges(d0=0.0, d10=float('nan'), d20=float('inf'))
        got = front_min_distance(r, -math.pi, self.INC, 30.0, 0.12, 10.0)
        self.assertAlmostEqual(got, 5.0)       # 남은 유효값(±30도 안의 5.0)

    def test_none_when_nothing_valid_in_window(self):
        r = [0.0] * 36
        self.assertIsNone(front_min_distance(r, -math.pi, self.INC, 30.0, 0.12, 10.0))

    def test_scan_in_zero_to_two_pi_is_handled(self):
        # 0 ~ 2pi 로 내보내는 라이다: 정면 근처 값은 index 0 과 마지막 쪽에 있다
        r = [5.0] * 36
        r[0] = 0.35               # 0도
        r[35] = 0.30              # 350도 = -10도
        got = front_min_distance(r, 0.0, self.INC, 30.0, 0.12, 10.0)
        self.assertAlmostEqual(got, 0.30)


if __name__ == '__main__':
    unittest.main()
