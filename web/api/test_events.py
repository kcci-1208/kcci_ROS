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
