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
        self._last_scan_seq: int | None = None
        self._person: bool | None = None
        self._person_t: float | None = None      # 마지막 판정 프레임의 촬영 시각 (보낸 쪽 시계, 순서 비교용)
        self._person_seen: float | None = None   # 그 촬영 시각을 이쪽 시계로 옮긴 값 (만료 계산용)
        self._start_wait_until: float | None = None   # 첫 시작 직후 첫 sensor를 기다리는 기한
        self.refused_starts = 0
        self.last_refusal: str | None = None     # 마지막으로 시작을 거절한 이유 (로그용, 규약 밖)
        self._since = 0.0
        self._clear_since: float | None = None
        self._clear_frames = 0
        self._last_clear_rx: float | None = None
        self._near_seen = [False, False, False]       # 정면 우·중·좌 직전 근접 여부
        self._near_hold = [False, False, False]       # 근접 뒤 미관측(None) 차단 유지
        self._outer_pause = False                     # 바깥 묶음 단발 미관측 일시 정지 여부
        self._pending_obstacle_stop = False           # 두 tick 사이에 감지된 정지 거리 안 장애물 기록
        self._auto_resume_times: list[float] = []     # 최근 60초(monotonic) 자동 재개 시각
        self._obstacle_since_mono: float | None = None  # 1.0 m 이내 장애물 감지 시작 시각(monotonic)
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
                self._outer_pause = False
                if self._pending_obstacle_stop:
                    self._restart_required = True
                    self._restart_armed = False
                self._pending_obstacle_stop = False
                self._enter(IDLE, "disabled", now)
            elif not self.enabled:
                self._refuse("sync_on_ignored")
            return
        if not on:
            self.enabled = False
            self._start_wait_until = None
            self._outer_pause = False
            if self._pending_obstacle_stop:
                self._restart_required = True
            self._pending_obstacle_stop = False
            if self._restart_required:
                self._restart_armed = True
            else:
                self._reset_clear()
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
        self._outer_pause = False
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
        if any(self._near_hold):
            return "front_not_clear"
        if self._restart_required:
            if not fresh:
                return "sensor_not_fresh"
            if not self._clear_confirmed():
                return "front_not_clear"
        return None

    def _refuse(self, why: str) -> None:
        self.refused_starts += 1
        self.last_refusal = why

    def refusal_detail(self, now: float) -> dict:
        """시작 거절 원인을 로컬 로그로 판별하기 위한 읽기 전용 스냅샷(규약 B 밖)."""
        front = self._sectors[0] if self._sectors is not None else None
        if any(self._near_hold):
            source = "near_hold"
        elif self._restart_required and not self._clear_confirmed():
            source = "clear_not_confirmed"
        else:
            source = self.last_refusal or "none"
        clear_elapsed = (
            round(self._last_clear_rx - self._clear_since, 4)
            if self._clear_since is not None and self._last_clear_rx is not None
            else 0.0
        )
        return {
            "source": source,
            "near_hold_rcl": list(self._near_hold),
            "stop_sub_ratios_rcl": [round(r, 4) for r in front.stop_sub_ratios] if front else None,
            "stop_sub_mins_rcl": [round(m, 3) if m is not None else None for m in front.stop_sub_mins] if front else None,
            "applied_outer_thr": round(min(self.cfg.min_valid_ratio, max(0.0, self.cfg.outer_min_valid_ratio)), 4),
            "clear_observed": front.clear_observed if front else None,
            "clear_frames": self._clear_frames,
            "clear_elapsed_s": clear_elapsed,
            "sensor_fresh": self._sensor_fresh(now),
        }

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
        scan_seq = msg.get("scan_seq")
        if scan_seq is not None and (type(scan_seq) is not int or scan_seq < 0):
            self.last_sensor_drop_reason = "invalid_scan_seq"
            return False
        scan_t = msg.get("scan_t")
        scan_age = 0.0
        if scan_t is not None:
            if not _finite(scan_t):
                self.last_sensor_drop_reason = "invalid_scan_t"
                return False
            scan_age = wall - scan_t
            if scan_age < -self.cfg.clock_skew or scan_age > self.cfg.sensor_max_age:
                self.dropped_stale += 1
                self.last_sensor_drop_reason = "scan_clock_ahead" if scan_age < -self.cfg.clock_skew else "scan_too_old"
                # 스캔이 오래됐더라도 메시지의 estop/robot_ok=False는 즉시 정지에 반영한다.
                estop = msg.get("safety") == "estop"
                if not robot_ok or estop:
                    self._robot_ok = robot_ok
                    self._estop = estop
                    was_running = self.enabled
                    self.enabled = False
                    self._hold(IDLE, "disabled" if estop else "robot_lost", now, latch=was_running)
                return False
        self.last_sensor_drop_reason = None

        if not self._sensor_fresh(now):
            self._reset_clear()
            waiting = self._start_wait_until is not None
            if waiting and now >= self._start_wait_until:
                self._start_wait_until = None            # 첫 sensor 대기 기한이 지난 뒤 도착: 잠금
                self._hold(STOP, "link_lost", now)
            elif self.enabled and not waiting and self._sensor_rx is not None:
                self._hold(STOP, "link_lost", now)

        is_new_scan = True
        if scan_seq is not None:
            if self._last_scan_seq is not None:
                if scan_seq == self._last_scan_seq:
                    is_new_scan = False
                elif scan_seq < self._last_scan_seq:
                    self._reset_clear()                  # 스캔 번호 역행/재시작: 재출발 확인 초기화
            self._last_scan_seq = scan_seq

        self._scan = scan
        self._sectors = read_sectors(scan, self.cfg)
        front = self._sectors[0]
        self._update_near_hold(front, allow_release=is_new_scan)
        if front.min_m is not None and front.min_m <= self.cfg.frame_req_dist:
            if self._obstacle_since_mono is None:
                self._obstacle_since_mono = now
        else:
            self._obstacle_since_mono = None
        self._robot_ok = robot_ok
        self._estop = msg.get("safety") == "estop"
        # 같은 scan_seq 중복 재전송은 신선도를 연장하지 않는다(라이다 정지 시 타임아웃 보장).
        # scan_t가 있으면 실제 취득 지연을 반영해 tick()의 sensor_timeout 만료를 엄격하게 계산한다.
        if is_new_scan:
            self._sensor_rx = now - max(0.0, scan_age) if scan_t is not None else now
        self._message_t = t
        if robot_ok and not self._estop:
            self._start_wait_until = None
        if not robot_ok or self._estop:
            was_running = self.enabled
            self.enabled = False
            self._hold(IDLE, "disabled" if self._estop else "robot_lost", now, latch=was_running)
        else:
            # 두 tick 사이에 잠깐 들어온 정지 거리 안 장애물도 건너뛰지 않도록 즉시 반영한다.
            if self.enabled and front.min_m is not None and front.min_m < self.cfg.stop_dist:
                if self._outer_pause or not self.cfg.allow_test_turn:
                    self._hold(STOP, "obstacle_front", now)
                elif self.state in (IDLE, FORWARD):
                    self._pending_obstacle_stop = True
            if not any(self._near_hold) and front.clear_beyond(self.cfg.clear_dist, mode="clear"):
                if is_new_scan:
                    if (self._clear_since is None
                            or (self._last_clear_rx is not None
                                and now - self._last_clear_rx > self.cfg.clear_confirm_max_gap)):
                        self._clear_since = now
                        self._clear_frames = 1
                    else:
                        self._clear_frames += 1
                    self._last_clear_rx = now
                elif (self._last_clear_rx is not None
                      and now - self._last_clear_rx > self.cfg.clear_confirm_max_gap):
                    self._reset_clear()
            else:
                self._reset_clear()
        return True

    def _update_near_hold(self, front: SectorReading, *, allow_release: bool = True) -> None:
        """정면 우·중·좌 하위 구역별 근접 뒤 미관측(None) 사각 차단을 갱신한다."""
        near_d = max(self.cfg.near_hold_dist, self.cfg.stop_dist)
        for i in range(3):
            ratio = front.stop_sub_ratios[i]
            sub_min = front.stop_sub_mins[i]
            if sub_min is not None and sub_min <= near_d:
                self._near_seen[i] = True
            elif allow_release and ratio >= self.cfg.min_valid_ratio and (sub_min is None or sub_min >= self.cfg.stop_dist):
                self._near_seen[i] = False
                self._near_hold[i] = False
            elif self._near_seen[i] and ratio < self.cfg.min_valid_ratio:
                self._near_hold[i] = True

    def _reset_clear(self) -> None:
        self._clear_since = None
        self._clear_frames = 0
        self._last_clear_rx = None

    def on_disconnect(self, now: float) -> None:
        """서버와의 연결이 끊긴 순간. 가동 중이면 바로 정지 잠금을 건다.

        재접속 뒤 서버가 보내는 enable은 운영자의 시작과 구별할 수 없으므로, 끊김 자체를
        가동 중 장애로 잠가 둔다(운영자가 끄고 다시 켜야 하며, 그때 전방 연속 확인을 요구한다).
        """
        self._start_wait_until = None
        self._last_scan_seq = None
        self._reset_clear()
        self._outer_pause = False
        self._pending_obstacle_stop = False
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
            self._reset_clear()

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
        if self.state == FORWARD and front is not None and front.outer_relaxed_used:
            v = min(v, max(0.0, cfg.outer_low_valid_v_max))
        w = self._turn_dir * max(0.0, min(cfg.w_turn, cfg.w_max, 1.0)) if self.state == TURN else 0.0
        frame_req = (self.enabled and front is not None and front.min_m is not None
                     and front.min_m <= cfg.frame_req_dist)
        return Output(v, w, self.state, self.reason,
                      _m(front), _m(left), _m(right), person, frame_req)

    def _step(self, front: SectorReading, left: SectorReading, right: SectorReading,
              now: float) -> None:
        cfg = self.cfg
        near_blocked = any(self._near_hold)

        if self.state in (IDLE, FORWARD):
            pending_obs = self._pending_obstacle_stop
            self._pending_obstacle_stop = False
            if not front.scan_alive or near_blocked:
                self._hold(STOP, "obstacle_front", now)
                return
            stop_clear = (not pending_obs) and front.clear_beyond(cfg.stop_dist, mode="stop")
            if not stop_clear:
                is_outer_only_unobs = (
                    not pending_obs
                    and self.state == FORWARD
                    and cfg.allow_outer_auto_resume
                    and front.center_observed
                    and (front.min_m is None or front.min_m >= cfg.stop_dist)
                )
                if is_outer_only_unobs:
                    self._outer_pause = True
                    self._enter(STOP, "obstacle_front", now)
                elif cfg.allow_test_turn and front.clear_observed:
                    self._enter(STOP, "obstacle_front", now)
                else:
                    self._hold(STOP, "obstacle_front", now)
            elif self.state == IDLE:
                self._enter(FORWARD, "none", now)
            return

        if self.state == STOP:
            if not front.scan_alive or near_blocked:
                self._outer_pause = False
                self._hold(STOP, "obstacle_front", now)
                return
            if self._outer_pause:
                if not front.center_observed or (front.min_m is not None and front.min_m < cfg.stop_dist):
                    self._outer_pause = False
                    self._hold(STOP, "obstacle_front", now)
                elif front.clear_beyond(cfg.clear_dist, mode="clear") and self._clear_confirmed():
                    self._auto_resume_times = [t for t in self._auto_resume_times if now - t <= 60.0]
                    if len(self._auto_resume_times) >= cfg.auto_resume_max_per_min:
                        self._outer_pause = False
                        self._hold(STOP, "obstacle_front", now)
                    else:
                        self._auto_resume_times.append(now)
                        self._outer_pause = False
                        self._enter(FORWARD, "none", now)
                return
            if not front.clear_observed:
                self._hold(STOP, "obstacle_front", now)
            elif front.clear_beyond(cfg.clear_dist, mode="clear"):
                if self._clear_confirmed():
                    self._enter(FORWARD, "none", now)
            elif not front.clear_strict_observed:
                # 회전 진입 시에도 바깥 완화를 허용하지 않는다(엄격 관측 필요)
                self._hold(STOP, "obstacle_front", now)
            elif not self._person_clear_for_turn(now):
                self.reason = "obstacle_front"
            elif not self._turn_space_clear(left, right):
                self.reason = "no_free_space"
            else:
                self._turn_dir = 1.0 if left.min_m >= right.min_m else -1.0
                self._enter(TURN, "obstacle_front", now)
            return

        if self.state == TURN:
            # 회전 중에는 바깥 묶음이 곧 정면이 되므로 완화를 허용하지 않는다(엄격 관측 필요)
            turn_front_ok = front.scan_alive and not near_blocked and bool(front.clear_strict_observed)
            if now - self._since >= cfg.turn_timeout:
                self._hold(STOP, "turn_timeout", now)
            elif not turn_front_ok or not self._turn_space_clear(left, right):
                self._hold(STOP, "no_free_space", now)
            elif not self._person_clear_for_turn(now):
                self._enter(STOP, "obstacle_front", now)
            elif self._clear_confirmed():
                self._enter(FORWARD, "none", now)

    def _person_clear_for_turn(self, now: float) -> bool:
        if not self.cfg.require_person_clear_for_turn:
            return True
        if self._current_person(now) is not False or self._person_seen is None:
            return False
        if self._obstacle_since_mono is not None and self._person_seen < self._obstacle_since_mono:
            return False
        return True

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
        # 고유 스캔 연속 수신 수·경과 시간으로 확인한다. scan_seq가 있으면 중복 스캔은 제외된다.
        return (self._clear_since is not None
                and self._last_clear_rx is not None
                and self._last_clear_rx > self._clear_since
                and self._last_clear_rx - self._clear_since >= self.cfg.clear_confirm
                and self._clear_frames >= self.cfg.clear_confirm_frames)

    def _current_person(self, now: float) -> bool | None:
        if self._person_seen is None or now - self._person_seen > self.cfg.person_max_age:
            return None
        return self._person

    def _hold(self, state: str, reason: str, now: float, latch: bool | None = None) -> None:
        """정지. 가동 중(enabled)에 생긴 정지만 재시작 잠금을 건다. 시작 전 장애는 잠그지 않는다."""
        if self.enabled if latch is None else latch:
            self._restart_required = True
            self._restart_armed = False
        self._outer_pause = False
        self._pending_obstacle_stop = False
        self._reset_clear()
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
