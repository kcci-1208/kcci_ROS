"""라이다 감시의 판단 로직 (ROS 없이 동작하는 순수 파이썬).

`/scan`이 오래 끊기면 라이다 노드를 다시 켜야 하는지, 그 사이를 얼마나 둘지를 정한다. 시간은 밖에서 넣어 주므로
(`now`, 초) 시험에서 시계를 마음대로 돌릴 수 있다. 실제로 노드를 끄고 켜는 일은 `lidar_watchdog.py`가 한다.

12/12~12/20 기록: 라이다가 약 7초 끊겼다가 스스로 복구하는 경우가 많아(복구 시간은 거의 항상 6.9~7.0초),
이 시간 안에는 아무것도 하지 않는다. 15초 넘게 끊기면 복구하지 못한 것으로 본다.
라이다 본체가 응답하지 않는 경우(`health code ffffffff`)는 노드를 다시 켜도 풀리지 않았다. 12/20에 라이다가 꽂힌
USB 포트의 전원을 `uhubctl`로 5초 껐다 켜자 복구 불가 상태가 풀렸다(1회). 그래서 노드 재시작이 한 번 실패하면
포트 전원 껐다 켜기를 함께 시도한다.
"""

from dataclasses import dataclass
from typing import Optional

ACTION_NONE = 'none'
ACTION_RESTART = 'restart'          # 라이다 노드만 끄고 다시 켠다
ACTION_POWER_CYCLE = 'power_cycle'  # 라이다 USB 포트의 전원을 껐다 켠 뒤 노드를 다시 켠다 (sudo 규칙이 있을 때만)


@dataclass
class WatchdogParams:
    no_scan_s: float = 15.0         # /scan이 이 시간 넘게 없으면 복구하지 못한 것으로 본다 (스스로 복구는 약 7초)
    grace_s: float = 30.0           # 시작 후 /scan을 한 번도 못 받았을 때 기다리는 시간 (부팅 중 라이다 시작 대기)
    retry_wait_s: float = 20.0      # 조치 뒤 다음 조치까지 기본 대기. 실패가 이어지면 두 배씩 늘린다
    backoff_max_s: float = 300.0    # 대기 시간의 상한
    power_cycle_after: int = 1      # 노드 재시작이 이만큼 실패하면 USB 포트 전원 껐다 켜기도 함께 시도
    power_cycle_allowed: bool = True  # 전원 껐다 켜기를 쓸지 (sudo 규칙이 없으면 실패하고 노드 재시작만 한다)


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
        if p.power_cycle_allowed and self._failed >= p.power_cycle_after:
            action = ACTION_POWER_CYCLE
        else:
            action = ACTION_RESTART
        self._failed += 1
        self._next_allowed = now + min(p.retry_wait_s * (2 ** min(self._failed - 1, 30)), p.backoff_max_s)   # 지수가 너무 커져 오버플로가 나지 않게 막는다
        return action
