"""stella_safety의 판단 로직 (ROS 없이 동작하는 순수 파이썬).

`/cmd_vel`을 내보낼지, 얼마의 속도로 내보낼지를 정한다. 시간은 밖에서 넣어 주므로
(`now`, 초) 시험에서 시계를 마음대로 돌릴 수 있다. ROS 노드(`safety_node.py`)는 이 모듈에
메시지를 넘기고 결과를 발행하기만 한다.

규약은 docs/interfaces.md 규약 A가 기준이다. 우선순위는 비상정지 > `/cmd_vel_auto`.
"""

import math
from dataclasses import dataclass
from typing import Optional, Sequence

# /safety_state 의 mode 값 (규약 A)
MODE_OK = 'ok'
MODE_TIMEOUT = 'timeout'
MODE_ESTOP = 'estop'
MODE_BOOT = 'boot'


@dataclass
class Params:
    """안전 파라미터. 값은 docs/interfaces.md 규약 A 기준이며 시험으로 바꿀 수 있다."""

    timeout_s: float = 0.5          # 명령이 이 시간 끊기면 정지 (원본 값)
    max_linear: float = 0.2         # m/s, 앞·뒤 모두의 상한
    max_angular: float = 1.5        # rad/s (원본 값)
    proximity_enabled: bool = True  # 전방 근접 정지를 쓰는지
    front_stop_m: float = 0.25      # 전방이 이 거리 안이면 전진을 막는다 (시험으로 확정)
    front_half_angle_deg: float = 30.0  # 정면 좌우 몇 도까지 전방으로 볼지
    scan_timeout_s: float = 2.0     # /scan 이 이 시간 안 오면 전방을 모르는 것으로 보고 전진을 막는다
    near_hold_s: float = 2.0        # [제안] 가깝던 전방이 측정 불가(None)가 되면 마지막 근접 측정 뒤 이 시간 동안 전진을 막는다. 0이면 쓰지 않음


@dataclass
class Output:
    """한 번 계산한 결과."""

    v: float
    w: float
    mode: str
    last_cmd_age: Optional[float]   # 마지막 유효 명령 이후 초. 명령을 받은 적이 없으면 None
    blocked_forward: bool = False   # 근접·/scan 끊김 때문에 전진을 0으로 막았는지


def _is_finite(*values: float) -> bool:
    return all(isinstance(x, (int, float)) and math.isfinite(x) for x in values)


def clamp(x: float, limit: float) -> float:
    """x 를 -limit ~ +limit 로 자른다."""
    return max(-limit, min(limit, x))


def front_min_distance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    half_angle_deg: float,
    range_min: float,
    range_max: float,
) -> Optional[float]:
    """정면 ±half_angle_deg 안에서 가장 가까운 유효 거리(m)를 구한다.

    유효하지 않은 값(0, nan, range_min 미만, range_max 초과, inf)은 무시한다.
    창 안에 유효한 값이 하나도 없으면 None (= 앞이 비었거나 측정 못 함).
    각도는 ROS 규약대로 정면이 0 rad, 왼쪽이 +.
    """
    half = math.radians(half_angle_deg)
    best: Optional[float] = None
    for i, r in enumerate(ranges):
        angle = angle_min + i * angle_increment
        # -pi ~ +pi 로 정규화 (라이다가 0 ~ 2pi 로 내보내는 경우도 처리)
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if abs(angle) > half:
            continue
        if not math.isfinite(r) or r < range_min or r > range_max or r <= 0.0:
            continue
        if best is None or r < best:
            best = r
    return best


class SafetyCore:
    """입력(명령·비상정지·스캔)을 받아 안전한 출력 속도를 계산한다."""

    def __init__(self, params: Optional[Params] = None):
        self.params = params or Params()
        self._estop = False
        self._cmd_v = 0.0
        self._cmd_w = 0.0
        self._last_cmd_t: Optional[float] = None
        self._front_m: Optional[float] = None
        self._last_scan_t: Optional[float] = None
        self._last_near_t: Optional[float] = None   # 전방이 front_stop_m 안으로 측정된 마지막 시각 (먼 값이 측정되면 None)

    # ---- 입력 ----------------------------------------------------------

    def on_cmd(self, v: float, w: float, now: float) -> bool:
        """`/cmd_vel_auto` 를 받았을 때. 숫자가 아니면 받지 않은 것으로 친다(그대로 타임아웃)."""
        if not _is_finite(v, w):
            return False
        self._cmd_v = float(v)
        self._cmd_w = float(w)
        self._last_cmd_t = now
        return True

    def on_scan(self, front_m: Optional[float], now: float) -> None:
        """`/scan` 을 받았을 때. front_m 은 front_min_distance() 의 결과."""
        self._front_m = front_m
        self._last_scan_t = now
        if front_m is not None:
            # 라이다는 약 0.12 m보다 가까운 물체를 유효값으로 내지 않아 전방이 None이 된다.
            # 가까웠다가 갑자기 None이 된 것과 처음부터 빈 것을 구분하려고 마지막 근접 시각을 기억한다.
            self._last_near_t = now if front_m < self.params.front_stop_m else None

    def set_estop(self, on: bool) -> None:
        """비상정지 발동(True) / 해제(False)."""
        self._estop = bool(on)

    @property
    def estop(self) -> bool:
        return self._estop

    # ---- 출력 ----------------------------------------------------------

    def step(self, now: float) -> Output:
        p = self.params
        age = None if self._last_cmd_t is None else max(0.0, now - self._last_cmd_t)

        if self._estop:
            return Output(0.0, 0.0, MODE_ESTOP, age)
        if self._last_cmd_t is None:
            return Output(0.0, 0.0, MODE_BOOT, None)
        if age is not None and age > p.timeout_s:
            return Output(0.0, 0.0, MODE_TIMEOUT, age)

        v = clamp(self._cmd_v, p.max_linear)
        w = clamp(self._cmd_w, p.max_angular)

        blocked = False
        if p.proximity_enabled and v > 0.0 and self._forward_unsafe(now):
            v = 0.0           # 전진만 막는다. 후진과 제자리 회전은 허용
            blocked = True
        return Output(v, w, MODE_OK, age, blocked)

    def scan_age(self, now: float) -> Optional[float]:
        """마지막 `/scan` 이후 초. 한 번도 받지 못했으면 None."""
        if self._last_scan_t is None:
            return None
        return max(0.0, now - self._last_scan_t)

    def scan_stale(self, now: float) -> bool:
        """`/scan` 이 끊겼는가 (한 번도 받지 못한 부팅 직후 포함). 끊기면 전진을 막는다."""
        age = self.scan_age(now)
        return age is None or age > self.params.scan_timeout_s

    def _forward_unsafe(self, now: float) -> bool:
        """전진하면 안 되는 상태인가: 스캔이 끊겼거나, 전방이 가깝다."""
        p = self.params
        if self.scan_stale(now):
            return True       # 앞을 모르므로 막는다 (부팅 직후 스캔이 오기 전도 포함)
        if self._front_m is not None and self._front_m < p.front_stop_m:
            return True
        if (self._front_m is None and self._last_near_t is not None
                and p.near_hold_s > 0.0 and now - self._last_near_t <= p.near_hold_s):
            return True       # 가깝던 전방이 측정 불가로 바뀜: 너무 가까워 안 보이는 것일 수 있어 잠시 막는다
        return False
