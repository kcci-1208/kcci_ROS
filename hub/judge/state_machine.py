"""규약 B 입력에서 복도 주행 상태와 속도 명령을 계산한다."""
from dataclasses import dataclass
import math

from .config import JudgeConfig
from .scan import SectorReading, nearest, read_sectors, sector

IDLE, FORWARD, STOP, TURN = "IDLE", "FORWARD", "STOP", "TURN"


@dataclass(frozen=True)
class Output:
    v: float
    w: float
    state: str
    reason: str
    front_m: float | None
    left_m: float | None
    right_m: float | None
    person: bool | None
    frame_req: bool

    def cmd_msg(self) -> dict:
        """규약 B `cmd`의 본문 (type·seq·t는 클라이언트가 붙인다)."""
        return {"type": "cmd", "v": self.v, "w": self.w}

    def state_msg(self) -> dict:
        """규약 B `state`의 본문."""
        return {"type": "state", "state": self.state, "reason": self.reason,
                "front_m": self.front_m, "left_m": self.left_m,
                "right_m": self.right_m, "person": self.person}


class Judge:
    def __init__(self, cfg: JudgeConfig | None = None):
        self.cfg = cfg or JudgeConfig()
        self.state = IDLE
        self.reason = "none"
        self.enabled = False
        self._scan: dict | None = None
        self._sectors: tuple[SectorReading, SectorReading, SectorReading] | None = None
        self._robot_ok = False
        self._estop = False
        self._sensor_rx: float | None = None
        self._message_t: float | None = None
        self._person: bool | None = None
        self._person_t: float | None = None      # 마지막 판정 프레임의 촬영 시각 (보낸 쪽 시계, 순서 비교용)
        self._person_seen: float | None = None   # 그 촬영 시각을 이쪽 시계로 옮긴 값 (만료 계산용)
        self._start_wait_until: float | None = None   # 첫 시작 직후 첫 sensor를 기다리는 기한
        self.refused_starts = 0
        self.last_refusal: str | None = None     # 마지막으로 시작을 거절한 이유 (로그용, 규약 밖)
        self._since = 0.0
        self._clear_since: float | None = None
        self._restart_required = False
        self._restart_armed = False
        self._turn_dir = 0.0
        self.dropped_stale = 0
        self.last_sensor_drop_reason: str | None = None

    def on_enable(self, on: bool, now: float, sync: bool = False) -> None:
        """enable 처리. sync=True는 접속 직후 서버가 상태를 맞추려고 보내는 enable(규약 B-2)이다.

        동기화 enable은 운영자 조작이 아니므로 시작하거나 재시작 준비(armed)를 만들지 않는다.
        off면 멈추기만 하고, on이면 무시한다(운영자가 다시 눌러야 시작).
        """
        if sync:
            if not on:
                self.enabled = False
                self._start_wait_until = None
                self._enter(IDLE, "disabled", now)
            elif not self.enabled:
                self._refuse("sync_on_ignored")
            return
        if not on:
            self.enabled = False
            self._start_wait_until = None
            if self._restart_required:
                self._restart_armed = True
            else:
                self._clear_since = None
            self._enter(IDLE, "disabled", now)
            return

        if self.enabled:
            return                                   # 이미 켜짐: 재접속 등으로 다시 온 on은 무시
        if self._restart_required and not self._restart_armed:
            self._refuse("restart_needs_off_first")  # 가동 중 정지 뒤에는 끄고 다시 켜야 함
            return
        problem = self._start_problem(now)
        if problem:
            self._refuse(problem)                    # armed는 유지: 정상화 뒤 on만 다시 눌러도 됨
            return

        first = not self._restart_required
        self._restart_required = False
        self._restart_armed = False
        self.enabled = True
        self.last_refusal = None
        if first and not self._sensor_fresh(now):
            self._start_wait_until = now + self.cfg.sensor_timeout   # 첫 sensor를 잠깐 기다림
        self._enter(IDLE, "none", now)

    def _start_problem(self, now: float) -> str | None:
        """시작을 거절할 이유. 없으면 None."""
        fresh = self._sensor_fresh(now)
        if fresh and not self._robot_ok:
            return "robot_lost"
        if fresh and self._estop:
            return "estop"
        if self._current_person(now) is True:
            return "person"
        if self._restart_required:
            if not fresh:
                return "sensor_not_fresh"
            if not self._clear_confirmed():
                return "front_not_clear"
        return None

    def _refuse(self, why: str) -> None:
        self.refused_starts += 1
        self.last_refusal = why

    def on_sensor(self, msg: dict, now: float, wall_now: float | None = None) -> bool:
        """유효한 새 메시지만 관측 및 수신 시간에 반영한다.

        now: 타임아웃용 이쪽 시계(실제 클라이언트는 단조 시계). wall_now: 메시지 `t`(보낸 쪽 벽시계)와
        비교할 이쪽 벽시계. 생략하면 now와 같은 시계로 본다. 보낸 쪽 시계가 clock_skew까지 앞서도 받는다.
        """
        t = msg.get("t")
        wall = now if wall_now is None else wall_now
        if not _finite(t):
            self.dropped_stale += 1
            self.last_sensor_drop_reason = "non_finite_t"
            return False
        age = wall - t
        if age < -self.cfg.clock_skew:
            self.dropped_stale += 1
            self.last_sensor_drop_reason = "clock_ahead"
            return False
        if age > self.cfg.sensor_max_age:
            self.dropped_stale += 1
            self.last_sensor_drop_reason = "too_old"
            return False
        if self._message_t is not None and t <= self._message_t:
            self.dropped_stale += 1
            self.last_sensor_drop_reason = "non_monotonic_t"
            return False
        scan = msg.get("scan")
        robot_ok = msg.get("robot_ok")
        if not isinstance(robot_ok, bool):
            self.last_sensor_drop_reason = "invalid_robot_ok"
            return False
        if not _valid_scan(scan):
            self.last_sensor_drop_reason = "invalid_scan"
            return False
        self.last_sensor_drop_reason = None

        if not self._sensor_fresh(now):
            self._clear_since = None
            waiting = self._start_wait_until is not None
            if waiting and now >= self._start_wait_until:
                self._start_wait_until = None            # 첫 sensor 대기 기한이 지난 뒤 도착: 잠금
                self._hold(STOP, "link_lost", now)
            elif self.enabled and not waiting and self._sensor_rx is not None:
                self._hold(STOP, "link_lost", now)

        self._scan = scan
        self._sectors = read_sectors(scan, self.cfg)
        self._robot_ok = robot_ok
        self._estop = msg.get("safety") == "estop"
        self._sensor_rx = now
        self._message_t = t
        if robot_ok and not self._estop:
            self._start_wait_until = None
        if not robot_ok or self._estop:
            was_running = self.enabled
            self.enabled = False
            self._hold(IDLE, "disabled" if self._estop else "robot_lost", now, latch=was_running)
        elif self._sectors[0].clear_beyond(self.cfg.clear_dist):
            if self._clear_since is None:
                self._clear_since = now
        else:
            self._clear_since = None
        return True

    def on_disconnect(self, now: float) -> None:
        """서버와의 연결이 끊긴 순간. 가동 중이면 바로 정지 잠금을 건다.

        재접속 뒤 서버가 보내는 enable은 운영자의 시작과 구별할 수 없으므로, 끊김 자체를
        가동 중 장애로 잠가 둔다(운영자가 끄고 다시 켜야 하며, 그때 전방 연속 확인을 요구한다).
        """
        self._start_wait_until = None
        self._clear_since = None
        self._restart_armed = False                  # 이전 연결에서 받은 재시작 준비는 무효
        if self.enabled:
            self._hold(STOP, "link_lost", now)

    def on_person(self, person: bool | None, capture_t: float, now: float,
                  wall_now: float | None = None) -> None:
        """사람 검출 결과. capture_t는 그 프레임의 촬영 시각(파이1 시계). now·wall_now는 on_sensor와 같다."""
        wall = now if wall_now is None else wall_now
        age = wall - capture_t if _finite(capture_t) else math.nan
        if ((person is not None and not isinstance(person, bool)) or not _finite(age)
                or not -self.cfg.clock_skew <= age <= self.cfg.person_max_age
                or (self._person_t is not None and capture_t <= self._person_t)):
            return
        self._person = person
        self._person_t = capture_t
        self._person_seen = now - max(age, 0.0)
        if self.enabled and person is True:
            self._hold(STOP, "person", now)

    def tick(self, now: float) -> Output:
        cfg = self.cfg
        person = self._current_person(now)
        front = left = right = None

        if self._sensor_fresh(now):
            front, left, right = self._sectors
        else:
            self._clear_since = None

        if self.enabled:
            if front is None:
                if self._start_wait_until is not None and now < self._start_wait_until:
                    pass                             # 첫 시작 직후: 첫 sensor를 기다리는 중 (속도 0)
                else:
                    self._start_wait_until = None
                    self._hold(STOP, "link_lost", now)
            elif person is True:
                self._hold(STOP, "person", now)
            elif not self._restart_required:
                self._step(front, left, right, now)

        v = max(0.0, min(cfg.v_forward, cfg.v_max, 0.15)) if self.state == FORWARD else 0.0
        w = self._turn_dir * max(0.0, min(cfg.w_turn, cfg.w_max, 1.0)) if self.state == TURN else 0.0
        frame_req = (self.enabled and front is not None and front.min_m is not None
                     and front.min_m <= cfg.frame_req_dist)
        return Output(v, w, self.state, self.reason,
                      _m(front), _m(left), _m(right), person, frame_req)

    def _step(self, front: SectorReading, left: SectorReading, right: SectorReading,
              now: float) -> None:
        cfg = self.cfg

        if self.state in (IDLE, FORWARD):
            if not front.clear_beyond(cfg.stop_dist):
                if cfg.allow_test_turn and front.observed:
                    self._enter(STOP, "obstacle_front", now)
                else:
                    self._hold(STOP, "obstacle_front", now)
            elif self.state == IDLE:
                self._enter(FORWARD, "none", now)
            return

        if self.state == STOP:
            if not front.observed:
                self._hold(STOP, "obstacle_front", now)
            elif front.clear_beyond(cfg.clear_dist):
                if self._clear_confirmed():
                    self._enter(FORWARD, "none", now)
            elif not self._turn_space_clear(left, right):
                self.reason = "no_free_space"
            else:
                self._turn_dir = 1.0 if left.min_m >= right.min_m else -1.0
                self._enter(TURN, "obstacle_front", now)
            return

        if self.state == TURN:
            if now - self._since >= cfg.turn_timeout:
                self._hold(STOP, "turn_timeout", now)
            elif not front.observed or not self._turn_space_clear(left, right):
                self._hold(STOP, "no_free_space", now)
            elif self._clear_confirmed():
                self._enter(FORWARD, "none", now)

    def _turn_space_clear(self, left: SectorReading, right: SectorReading) -> bool:
        if not self.cfg.allow_test_turn:
            return False
        rear = sector(self._scan, math.pi, self.cfg.side_half_angle, self.cfg)
        # 구역 사이(대각선)는 위 검사에 안 걸리므로 360° 가장 가까운 물체도 회전 반경 밖이어야 한다
        return (all(side.clear_beyond(self.cfg.free_min) for side in (left, right, rear))
                and nearest(self._scan, self.cfg).clear_beyond(self.cfg.rotate_clear))

    def _sensor_fresh(self, now: float) -> bool:
        return self._sensor_rx is not None and 0 <= now - self._sensor_rx < self.cfg.sensor_timeout

    def _clear_confirmed(self) -> bool:
        # B의 메시지 송신 시각으로만 중복을 거른다. 파이1이 새 메시지에
        # 같은 라이다 취득값을 실어 보내는 경우는 현 규약으로 구별할 수 없다.
        return (self._clear_since is not None and self._sensor_rx > self._clear_since
                and self._sensor_rx - self._clear_since >= self.cfg.clear_confirm)

    def _current_person(self, now: float) -> bool | None:
        if self._person_seen is None or now - self._person_seen > self.cfg.person_max_age:
            return None
        return self._person

    def _hold(self, state: str, reason: str, now: float, latch: bool | None = None) -> None:
        """정지. 가동 중(enabled)에 생긴 정지만 재시작 잠금을 건다. 시작 전 장애는 잠그지 않는다."""
        if self.enabled if latch is None else latch:
            self._restart_required = True
            self._restart_armed = False
        self._clear_since = None
        self._enter(state, reason, now)

    def _enter(self, state: str, reason: str, now: float) -> None:
        if state != self.state:
            self._since = now
        self.state = state
        self.reason = reason
        if state != TURN:
            self._turn_dir = 0.0


def _finite(value) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _valid_scan(scan) -> bool:
    if not isinstance(scan, dict):
        return False
    angle, step, ranges = scan.get("angle_min"), scan.get("angle_step"), scan.get("ranges")
    return (isinstance(ranges, list) and bool(ranges) and _finite(angle) and _finite(step)
            and 0 < abs(step) <= math.tau and _finite(angle + step * (len(ranges) - 1)))


def _m(s: SectorReading | None) -> float | None:
    return None if s is None or s.min_m is None else round(s.min_m, 3)
