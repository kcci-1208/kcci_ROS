"""이벤트 로그 (web 5.1, 선택): 서버가 남기는 로그를 최근 것만 모아 `GET /api/log`로 보여 준다.

- 규약 C의 `GET /api/log` 응답 `[{"t": <벽시계 초>, "msg": "..."}]` 모양을 그대로 쓴다. 오래된 것부터.
- 서버 로그(`stella_web`, `relay`, `robot_link`)의 INFO 이상을 받는다. 연결 끊김·복구, 자동 모드 켬·끔과
  이유, 비상정지 발동·해제·실패가 이미 로그로 남으므로 따로 부르지 않아도 된다.
- 같은 문구가 연달아 나오면 한 줄로 합치고 "(n번)"을 붙인다. 10 Hz로 반복되는 경고가 목록을 밀어내지 않게 한다.
  숫자만 다른 문구도 합친다 [제안]. 글자가 다르면(비상정지 발동/해제, 거절 이유 등) 따로 남긴다.
- 메모리에만 둔다. 서버를 다시 켜면 지워진다 [제안]. 최대 200줄 [제안].
- 공개 화면 캡처에 주소가 남지 않게 `ws://`·`http://` 주소는 "(주소)"로 바꾼다 [제안].
"""
from __future__ import annotations

import logging
import re
import time
from collections import deque
from typing import Callable

LOGGERS = ("stella_web", "relay", "robot_link")
MAX_EVENTS = 200        # [제안]
_ADDR = re.compile(r"\b(?:wss?|https?)://\S+")
_NUMBER = re.compile(r"-?\d+(?:\.\d+)?(?:e[-+]?\d+)?")


class EventLog(logging.Handler):
    """INFO 이상의 서버 로그를 최근 MAX_EVENTS개만 모은다."""

    def __init__(self, maxlen: int = MAX_EVENTS, clock: Callable[[], float] = time.time):
        super().__init__(level=logging.INFO)
        self._events: deque = deque(maxlen=maxlen)
        self._clock = clock
        self._last_key = None   # 직전 줄의 (로거, 숫자를 뺀 문구)
        self._repeat = 1

    def emit(self, record: logging.LogRecord) -> None:
        try:
            msg = _ADDR.sub("(주소)", record.getMessage())
            key = (record.name, _NUMBER.sub("#", msg))
            if self._events and key == self._last_key:
                self._repeat += 1
                self._events[-1] = {"t": self._clock(), "msg": f"{msg} ({self._repeat}번)"}
            else:
                self._last_key, self._repeat = key, 1
                self._events.append({"t": self._clock(), "msg": msg})
        except Exception:   # 로그 때문에 서버가 멈추면 안 된다
            self.handleError(record)

    def items(self) -> list:
        return list(self._events)

    def attach(self) -> "EventLog":
        for name in LOGGERS:
            logger = logging.getLogger(name)
            logger.addHandler(self)
            if logger.getEffectiveLevel() > logging.INFO:
                logger.setLevel(logging.INFO)
        return self

    def detach(self) -> None:
        for name in LOGGERS:
            logging.getLogger(name).removeHandler(self)
