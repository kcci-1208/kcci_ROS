import unittest

from stella_safety.watchdog_core import (
    ACTION_NONE, ACTION_POWER_CYCLE, ACTION_RESTART, LidarWatchdog, WatchdogParams,
)


def make(now=0.0, **kw):
    return LidarWatchdog(WatchdogParams(**kw), now)


class WatchdogTest(unittest.TestCase):
    def test_nothing_while_scans_keep_coming(self):
        w = make()
        for t in range(0, 100):
            w.on_scan(float(t))
            self.assertEqual(w.step(float(t) + 0.1), ACTION_NONE)

    def test_self_recovering_seven_second_gap_is_left_alone(self):
        w = make()
        w.on_scan(10.0)
        for t in (12.0, 14.0, 16.0, 17.1):         # 약 7초 끊김
            self.assertEqual(w.step(t), ACTION_NONE)
        self.assertFalse(w.on_scan(17.2))           # 조치 없이 돌아옴

    def test_restart_after_no_scan_s(self):
        w = make(no_scan_s=15.0)
        w.on_scan(10.0)
        self.assertEqual(w.step(24.9), ACTION_NONE)
        self.assertEqual(w.step(25.0), ACTION_RESTART)
        self.assertEqual(w.failed, 1)

    def test_waits_before_trying_again_and_backs_off(self):
        w = make(no_scan_s=15.0, retry_wait_s=20.0, backoff_max_s=300.0, power_cycle_allowed=False)
        w.on_scan(0.0)
        self.assertEqual(w.step(15.0), ACTION_RESTART)      # 1번째
        self.assertEqual(w.step(34.9), ACTION_NONE)         # 20초 대기
        self.assertEqual(w.step(35.0), ACTION_RESTART)      # 2번째
        self.assertEqual(w.step(74.9), ACTION_NONE)         # 40초 대기
        self.assertEqual(w.step(75.0), ACTION_RESTART)      # 3번째
        self.assertEqual(w.step(154.9), ACTION_NONE)        # 80초 대기
        self.assertEqual(w.step(155.0), ACTION_RESTART)

    def test_backoff_has_a_ceiling(self):
        w = make(no_scan_s=1.0, retry_wait_s=100.0, backoff_max_s=300.0, power_cycle_allowed=False)
        w.on_scan(0.0)
        times = []
        t = 1.0
        while len(times) < 6:
            if w.step(t) == ACTION_RESTART:
                times.append(t)
            t += 1.0
        gaps = [b - a for a, b in zip(times, times[1:])]
        self.assertEqual(gaps, [100.0, 200.0, 300.0, 300.0, 300.0])   # 100, 200, 400 -> 상한 300

    def test_very_long_outage_does_not_overflow(self):
        w = make(no_scan_s=1.0, retry_wait_s=1.0, backoff_max_s=300.0)
        w.on_scan(0.0)
        t = 1.0
        for _ in range(5000):                                # 오래 끊겨 실패가 아주 많이 쌓여도 계속 동작
            w.step(t)
            t += 400.0
        self.assertGreater(w.failed, 1000)

    def test_recovery_resets_the_counter(self):
        w = make(no_scan_s=15.0)
        w.on_scan(0.0)
        w.step(15.0)
        self.assertEqual(w.failed, 1)
        self.assertTrue(w.on_scan(20.0))                    # 조치 뒤 처음 돌아옴
        self.assertEqual(w.failed, 0)
        self.assertFalse(w.on_scan(20.1))                   # 이후는 그냥 정상
        self.assertEqual(w.step(34.9), ACTION_NONE)
        self.assertEqual(w.step(35.1), ACTION_RESTART)      # 다시 끊기면 처음부터

    def test_no_scan_ever_waits_for_grace_period(self):
        w = make(now=100.0, grace_s=30.0, no_scan_s=15.0)    # 부팅 직후 라이다가 아직 안 올라옴
        self.assertEqual(w.step(129.0), ACTION_NONE)
        self.assertEqual(w.step(130.0), ACTION_RESTART)

    def test_power_cycle_after_restart_fails(self):
        w = make(no_scan_s=1.0, retry_wait_s=1.0, power_cycle_after=1, power_cycle_allowed=True)
        w.on_scan(0.0)
        acts = []
        t = 1.0
        for _ in range(60):
            a = w.step(t)
            if a != ACTION_NONE:
                acts.append(a)
            t += 1.0
        self.assertEqual(acts[0], ACTION_RESTART)            # 먼저 값싼 노드 재시작
        self.assertEqual(acts[1], ACTION_POWER_CYCLE)        # 안 되면 포트 전원 껐다 켜기
        self.assertTrue(all(a == ACTION_POWER_CYCLE for a in acts[1:]))

    def test_power_cycle_never_used_when_not_allowed(self):
        w = make(no_scan_s=1.0, retry_wait_s=1.0, power_cycle_after=0, power_cycle_allowed=False)
        w.on_scan(0.0)
        t = 1.0
        for _ in range(60):
            self.assertNotEqual(w.step(t), ACTION_POWER_CYCLE)
            t += 1.0

    def test_power_cycle_waits_for_backoff_like_restart(self):
        w = make(no_scan_s=15.0, retry_wait_s=20.0, power_cycle_after=1)
        w.on_scan(0.0)
        self.assertEqual(w.step(15.0), ACTION_RESTART)
        self.assertEqual(w.step(34.9), ACTION_NONE)
        self.assertEqual(w.step(35.0), ACTION_POWER_CYCLE)
        self.assertEqual(w.step(74.9), ACTION_NONE)


if __name__ == '__main__':
    unittest.main()
