"""web 5.1 이벤트 로그 단위 시험."""
import logging
import unittest

from events import EventLog


class EventLogTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.ev = EventLog(maxlen=3, clock=lambda: self.now).attach()
        self.log = logging.getLogger("relay")

    def tearDown(self):
        self.ev.detach()

    def test_repeats_fold_into_one_line(self):
        for n in (1, 2, 3):
            self.now += 1
            self.log.info("판단 메시지 손실 %d개", n)
        self.assertEqual(self.ev.items(), [{"t": 103.0, "msg": "판단 메시지 손실 3개 (3번)"}])

    def test_different_words_stay_separate(self):
        """틀이 같아도 뜻이 다르면 합치지 않는다. 비상정지 발동이 해제에 덮여 사라지면 안 된다"""
        log = logging.getLogger("stella_web")
        cases = (("비상정지 %s (로봇 확인: %s)", (("발동", "estop on"), ("해제", "estop off"))),
                 ("자동 시작 거절: %s", (("judge_lost",), ("estop",))))
        for fmt, values in cases:
            with self.subTest(fmt):
                for v in values:
                    log.warning(fmt, *v)
                self.assertEqual([e["msg"] for e in self.ev.items()][-2:], [fmt % v for v in values])

    def test_same_words_fold_again(self):
        for _ in range(2):
            self.log.warning("자동 시작 거절: %s", "estop")
        self.assertEqual([e["msg"] for e in self.ev.items()], ["자동 시작 거절: estop (2번)"])

    def test_keeps_only_latest(self):
        for n in range(5):
            self.log.warning("자동 모드 끔: %s", n)
            self.log.info("자동 모드 켬")
        self.assertEqual(len(self.ev.items()), 3)
        self.assertEqual(self.ev.items()[-1]["msg"], "자동 모드 켬")

    def test_hides_addresses_and_debug(self):
        logging.getLogger("robot_link").info("로봇 연결: %s", "ws://robot.example:9090")
        logging.getLogger("robot_link").debug("로봇 접속 실패")
        logging.getLogger("other").warning("다른 프로그램")
        self.assertEqual([e["msg"] for e in self.ev.items()], ["로봇 연결: (주소)"])


if __name__ == "__main__":
    unittest.main()
