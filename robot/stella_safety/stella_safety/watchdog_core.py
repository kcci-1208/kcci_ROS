"""라이다 감시의 판단 로직 (ROS 없이 동작하는 순수 파이썬).

`/scan`이 오래 끊기면 라이다 노드를 다시 켜야 하는지, 그 사이를 얼마나 둘지를 정한다. 시간은 밖에서 넣어 주므로
(`now`, 초) 시험에서 시계를 마음대로 돌릴 수 있다. 실제로 노드를 끄고 켜는 일은 `lidar_watchdog.py`가 한다.

12/12~12/20 기록: 라이다가 약 7초 끊겼다가 스스로 복구하는 경우가 많아(복구 시간은 거의 항상 6.9~7.0초),
이 시간 안에는 아무것도 하지 않는다. 15초 넘게 끊기면 복구하지 못한 것으로 본다.
이 감시는 노드를 다시 켜는 것까지만 한다. 라이다 본체가 응답하지 않는 경우(`health code ffffffff`)는
노드를 다시 켜도 풀리지 않고, 전원을 껐다 켜야 하는 것으로 보인다(12/20 실측).
"""

from dataclasses import dataclass
from typing import Optional

ACTION_NONE = 'none'
ACTION_RESTART = 'restart'          # 라이다 노드만 끄고 다시 켠다
ACTION_USB_RESET = 'usb_reset'      # USB 장치를 리셋한 뒤 노드를 다시 켠다 (권한이 있을 때만)


@dataclass
class WatchdogParams:
    no_scan_s: float = 15.0         # /scan이 이 시간 넘게 없으면 복구하지 못한 것으로 본다 (스스로 복구는 약 7초)
    grace_s: float = 30.0           # 시작 후 /scan을 한 번도 못 받았을 때 기다리는 시간 (부팅 중 라이다 시작 대기)
    retry_wait_s: float = 20.0      # 조치 뒤 다음 조치까지 기본 대기. 실패가 이어지면 두 배씩 늘린다
    backoff_max_s: float = 300.0    # 대기 시간의 상한
    usb_reset_after: int = 2        # 노드 재시작이 이만큼 실패하면 USB 리셋도 함께 시도
    usb_reset_allowed: bool = False  # USB 리셋 권한이 있는지 (기본은 없음)


class LidarWatchdog:
    def __init__(self, params: WatchdogParams, now: float):
        self.params = params
        self._start = now
        self._last_scan: Optional[float] = None
        self._failed = 0                     # 조치했는데도 /scan이 돌아오지 않은 횟수
        self._next_allowed = 0.0

    @property
    def failed(self) -> int:
        return self._failed

    def on_scan(self, now: float) -> bool:
        """/scan 한 개를 받았다. 조치 뒤 처음 돌아온 것이면 True."""
        recovered = self._failed > 0
        self._last_scan = now
        self._failed = 0
        self._next_allowed = 0.0
        return recovered

    def silent_s(self, now: float) -> float:
        ref = self._last_scan if self._last_scan is not None else self._start
        return now - ref

    def step(self, now: float) -> str:
        p = self.params
        wait = p.grace_s if self._last_scan is None else p.no_scan_s
        if self.silent_s(now) < wait:
            return ACTION_NONE
        if now < self._next_allowed:
            return ACTION_NONE
        if p.usb_reset_allowed and self._failed >= p.usb_reset_after:
            action = ACTION_USB_RESET
        else:
            action = ACTION_RESTART
        self._failed += 1
        self._next_allowed = now + min(p.retry_wait_s * (2 ** (self._failed - 1)), p.backoff_max_s)
        return action
