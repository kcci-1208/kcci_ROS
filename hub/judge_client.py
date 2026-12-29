"""규약 B 판단 클라이언트 (최소판, corridor 1.4용. 3.1에서 다듬는다).

서버(또는 가짜 서버)에 접속해 hello로 버전을 맞추고, 받은 sensor·enable을 판단 코어에 넣고,
0.1초마다 cmd·state를 보낸다. frame_req는 값이 바뀔 때만 보낸다.
연결이 끊겨도 판단 코어(Judge)는 그대로 유지한다. 정지 잠금이 재접속만으로 풀리지 않게 하기 위해서다.
끊긴 동안은 cmd를 보낼 곳이 없고, 다시 붙으면 sensor가 없던 시간 때문에 STOP/link_lost로 시작한다. 1초 뒤 다시 접속한다.

실행: hub 폴더에서 `python3 judge_client.py --url ws://<서버 주소>:<포트>`
주소는 인자나 환경 변수 JUDGE_SERVER_URL로만 준다(저장소에 IP를 쓰지 않는다).
필요 패키지: websockets
"""
import argparse
import asyncio
import json
import logging
import os
import queue
import signal
import threading
import time

import websockets

from judge import Judge, JudgeConfig, scan_diag
from protocol_b import VERSION, decode_message, is_hello
from vision import CpuPersonDetector, DecodedFrame, unpack_frame

log = logging.getLogger("judge_client")


class TraceLogger:
    """실기 지연·수용 여부 분석용 JSONL 기록기 (규약 밖 로컬 로그, 주소·토큰 기록 금지).

    async_flush=True일 때는 단일 백그라운드 스레드가 순서대로 기록하고,
    flush_interval_s(기본 1초)마다 flush + os.fsync()를 수행해 메인 이벤트 루프를 막지 않는다.
    """

    def __init__(self, path: str | None, *, async_flush: bool = False,
                 flush_interval_s: float = 1.0, use_fsync: bool = True,
                 max_queue: int = 2048):
        self._fp = open(path, "a", encoding="utf-8") if path else None
        self._async = bool(async_flush and self._fp is not None)
        self._flush_interval = max(0.05, float(flush_interval_s))
        self._use_fsync = bool(use_fsync)
        self._dead = False
        self.dropped_writes = 0
        self._closing = threading.Event()
        self._q: queue.Queue[str] | None = None
        self._thread: threading.Thread | None = None
        if self._async:
            self._q = queue.Queue(maxsize=max(1, int(max_queue)))
            self._thread = threading.Thread(target=self._worker, daemon=True)
            self._thread.start()

    def _fail_io(self, exc: OSError) -> None:
        if not self._dead:
            self._dead = True
            log.warning("로컬 로그 쓰기 실패로 기록 중단: %s", exc)

    def _sync_fp(self) -> None:
        if self._fp is None or self._dead:
            return
        try:
            self._fp.flush()
            if self._use_fsync:
                os.fsync(self._fp.fileno())
        except OSError as e:
            self._fail_io(e)

    def _worker(self) -> None:
        assert self._q is not None and self._fp is not None
        dirty = False
        last_sync = time.monotonic()
        while not self._dead:
            rem = max(0.05, self._flush_interval - (time.monotonic() - last_sync))
            timeout = 0.05 if self._closing.is_set() else min(rem, 0.2)
            try:
                item = self._q.get(timeout=timeout)
            except queue.Empty:
                if self._closing.is_set():
                    if dirty:
                        self._sync_fp()
                    return
                if dirty and time.monotonic() - last_sync >= self._flush_interval:
                    self._sync_fp()
                    dirty = False
                    last_sync = time.monotonic()
                continue
            try:
                self._fp.write(item)
            except OSError as e:
                self._fail_io(e)
                return
            dirty = True
            now = time.monotonic()
            if now - last_sync >= self._flush_interval:
                self._sync_fp()
                dirty = False
                last_sync = now

    def write(self, record: dict, *, priority: bool = False) -> None:
        if self._fp is None or self._dead:
            return
        line = json.dumps(record, ensure_ascii=False) + "\n"
        if self._async and self._q is not None:
            try:
                self._q.put_nowait(line)
            except queue.Full:
                if priority:
                    try:
                        self._q.get_nowait()
                        self.dropped_writes += 1
                    except queue.Empty:
                        pass
                    try:
                        self._q.put_nowait(line)
                    except queue.Full:
                        self.dropped_writes += 1
                else:
                    self.dropped_writes += 1
        else:
            try:
                self._fp.write(line)
                self._fp.flush()
            except OSError as e:
                self._fail_io(e)

    def close(self) -> None:
        if self._fp is None:
            return
        if self._async and self._q is not None and self._thread is not None:
            self._closing.set()
            self._thread.join(timeout=5.0)
            self._q = None
            self._thread = None
        else:
            if not self._dead:
                self._sync_fp()
        try:
            self._fp.close()
        except OSError:
            pass
        self._fp = None


class Session:
    """접속 1회 동안의 상태. 접속이 끝나면 버린다."""

    def __init__(self, ws, judge: Judge, trace: TraceLogger | None = None,
                 scan_trace: TraceLogger | None = None, detector=None,
                 frame_req_retry_s: float = 0.5, send_timeout_s: float = 1.0):
        self.ws = ws
        self.judge = judge
        self.trace = trace
        self.scan_trace = scan_trace
        self.detector = detector
        self.frame_req_retry_s = float(frame_req_retry_s)
        self.send_timeout_s = float(send_timeout_s)
        self._wake = asyncio.Event()
        self.seq = 0
        self.rx_seq = None
        self.seq_gaps = 0
        self.bad = 0
        self.frame_req = False
        self._frame_req_inflight = False
        self._frame_req_sent_mono: float | None = None
        self._pending_frame: DecodedFrame | None = None
        self._infer_task: asyncio.Task | None = None
        self._closed = False
        self.synced = False      # 접속 뒤 첫 enable(상태 동기화)을 받았는가
        self.last_sensor_seq: int | None = None
        self.last_sensor_t: float | None = None
        self.last_sensor_rx_mono: float | None = None
        self.last_diag: dict | None = None
        self._last_state_pair: tuple[str, str] | None = None
        self.frame_rx_count = 0
        self._last_frame_rx_mono: float | None = None

    def close(self) -> None:
        self._closed = True
        self._wake.set()
        self._pending_frame = None
        if self._infer_task is not None and not self._infer_task.done():
            self._infer_task.cancel()

    def _trace(self, record: dict) -> None:
        if self.trace is not None:
            self.trace.write(record)

    async def send(self, body: dict) -> tuple[int, float]:
        self.seq += 1
        tx_wall = time.time()
        payload = json.dumps({**body, "seq": self.seq, "t": tx_wall})
        await asyncio.wait_for(self.ws.send(payload), timeout=self.send_timeout_s)
        return self.seq, tx_wall

    def _schedule_frame(self, frame: DecodedFrame) -> None:
        """큐 크기 1로 최신 프레임만 보관하고 단일 비동기 워커로 추론을 넘긴다."""
        if self._closed or self.detector is None:
            return
        self._pending_frame = frame
        if self._infer_task is None or self._infer_task.done():
            self._infer_task = asyncio.create_task(self._infer_worker())

    async def _infer_worker(self) -> None:
        while not self._closed and self._pending_frame is not None:
            frame = self._pending_frame
            self._pending_frame = None
            try:
                person, score = await asyncio.to_thread(self.detector.detect_jpeg, frame.jpeg)
            except asyncio.CancelledError:
                return
            except Exception as e:
                log.warning("사람 검출 예외 무시: %s", e.__class__.__name__)
                person, score = None, None
            if self._closed:
                return
            now = time.monotonic()
            wall_now = time.time()
            age = wall_now - frame.capture_t
            expired = age > self.judge.cfg.person_max_age
            if not expired:
                self.judge.on_person(person, frame.capture_t, now, wall_now=wall_now)
                self._wake.set()
            self._trace({
                "event": "person_infer",
                "frame_id": frame.frame_id,
                "capture_t": frame.capture_t,
                "age_s": round(age, 6),
                "expired": expired,
                "person": None if expired else person,
                "score": score,
                "rx_wall_t": wall_now,
                "rx_mono_t": now,
            })
            self._frame_req_inflight = False
            if self.frame_req and not self._closed and self._pending_frame is None:
                try:
                    await self.send({"type": "frame_req", "on": True})
                    self._frame_req_inflight = True
                    self._frame_req_sent_mono = time.monotonic()
                except Exception:
                    # 송신 실패·타임아웃 시에도 inflight를 유지해 tick_loop 재요청이 멈추지 않게 한다.
                    self._frame_req_inflight = True
                    self._frame_req_sent_mono = time.monotonic()
                    return

    def on_message(self, raw) -> None:
        now = time.monotonic()   # 타임아웃은 이쪽 단조 시계, sensor의 t 비교는 벽시계(wall_now)
        wall_now = time.time()
        # 규약 B v0.2 바이너리 frame: 검출기가 연결돼 있으면 워커로 넘기고, 아니면 기록만 남긴다.
        if isinstance(raw, bytes):
            self.frame_rx_count += 1
            gap_s = round(now - self._last_frame_rx_mono, 6) if self._last_frame_rx_mono is not None else None
            self._last_frame_rx_mono = now
            decoded = unpack_frame(raw)
            self._trace({"event": "frame_rx", "index": self.frame_rx_count,
                         "bytes": len(raw), "gap_s": gap_s,
                         "frame_id": decoded.frame_id if decoded else None,
                         "capture_t": decoded.capture_t if decoded else None,
                         "rx_wall_t": wall_now, "rx_mono_t": now})
            if self.detector is not None:
                if decoded is not None:
                    self._frame_req_inflight = False   # 유효 응답 수신 완료: 추론 중 중복 재요청 방지
                    self._schedule_frame(decoded)
                else:
                    # 손상 프레임은 추론을 시작하지 않으므로 inflight와 sent_mono를 유지해
                    # tick_loop의 frame_req_retry_s 재요청이 제때 동작하게 한다.
                    self._frame_req_inflight = True
                    if self._frame_req_sent_mono is None:
                        self._frame_req_sent_mono = now
            return
        msg = decode_message(raw)
        if msg is None:
            self.bad += 1
            log.warning("형식이 틀린 메시지 무시 (%d번째)", self.bad)
            self._trace({"event": "rx_ignored", "reason": "bad_format",
                         "rx_wall_t": wall_now, "rx_mono_t": now})
            return
        kind, seq = msg["type"], msg["seq"]
        if self.rx_seq is not None:
            if seq <= self.rx_seq:
                log.warning("중복·역순 메시지 무시: %s seq=%d (직전 %d)", kind, seq, self.rx_seq)
                self._trace({"event": "rx_ignored", "reason": "dup_or_out_of_order",
                             "type": kind, "seq": seq, "prev_seq": self.rx_seq,
                             "rx_wall_t": wall_now, "rx_mono_t": now})
                return
            if seq > self.rx_seq + 1:
                self.seq_gaps += seq - self.rx_seq - 1
                log.info("seq 건너뜀 %d -> %d", self.rx_seq, seq)
        self.rx_seq = seq
        if kind == "sensor":
            prev_pair = (self.judge.state, self.judge.reason)
            accepted = self.judge.on_sensor(msg, now, wall_now=wall_now)
            sensor_t = msg.get("t")
            diag = None
            if accepted:
                self.last_sensor_seq = seq
                self.last_sensor_t = sensor_t
                self.last_sensor_rx_mono = now
                try:
                    diag = scan_diag(msg["scan"], self.judge.cfg)
                except Exception as e:
                    log.warning("scan_diag 예외 무시: %s", e.__class__.__name__)
                    diag = {"observed": None, "diag_cause": f"diag_error:{e.__class__.__name__}"}
                self.last_diag = diag
                self._wake.set()
            else:
                if (self.judge.state, self.judge.reason) != prev_pair:
                    self._wake.set()
                log.debug("sensor 버림 (%s, 누적 %d)",
                          self.judge.last_sensor_drop_reason, self.judge.dropped_stale)
            scan_seq = msg.get("scan_seq")
            scan_t = msg.get("scan_t")
            self._trace({
                "event": "sensor_rx",
                "seq": seq,
                "sensor_t": sensor_t,
                "scan_seq": scan_seq if type(scan_seq) is int else None,
                "scan_t": scan_t if type(scan_t) in (int, float) else None,
                "scan_age_s": round(wall_now - scan_t, 6) if type(scan_t) in (int, float) else None,
                "rx_wall_t": wall_now,
                "rx_mono_t": now,
                "age_s": round(wall_now - sensor_t, 6) if isinstance(sensor_t, (int, float)) else None,
                "accepted": accepted,
                "drop_reason": None if accepted else self.judge.last_sensor_drop_reason,
                "robot_ok": msg.get("robot_ok"),
                "safety": msg.get("safety"),
                "scan_diag": diag,
            })
            if self.scan_trace is not None and isinstance(msg.get("scan"), dict):
                self.scan_trace.write({
                    "seq": seq,
                    "t": sensor_t,
                    "rx_wall_t": wall_now,
                    "accepted": accepted,
                    "drop_reason": None if accepted else self.judge.last_sensor_drop_reason,
                    "scan": msg["scan"],
                })
        elif kind == "enable":
            on = msg.get("on")
            if isinstance(on, bool):
                before = self.judge.refused_starts
                sync = not self.synced           # 접속 직후 첫 enable은 동기화(운영자 조작 아님)
                self.synced = True
                self.judge.on_enable(on, now, sync=sync)
                self._wake.set()
                log.info("enable %s%s", on, " (접속 동기화)" if sync else "")
                refused = self.judge.last_refusal if self.judge.refused_starts != before else None
                refusal_detail = self.judge.refusal_detail(now) if refused else None
                if refused:
                    log.warning("시작 거절: %s (source=%s, diag=%s)",
                                refused,
                                refusal_detail.get("source") if refusal_detail else "none",
                                self.last_diag["diag_cause"] if self.last_diag else "none")
                self._trace({
                    "event": "enable_rx",
                    "seq": seq,
                    "msg_t": msg.get("t"),
                    "rx_wall_t": wall_now,
                    "rx_mono_t": now,
                    "on": on,
                    "sync": sync,
                    "refused": refused,
                    "refusal_detail": refusal_detail,
                })
            else:
                self.bad += 1
        elif kind == "hello":
            pass                                     # 접속 직후에만 확인
        else:
            log.debug("처리하지 않는 메시지 %s", kind)

    async def tick_loop(self, period: float) -> None:
        while not self._closed:
            # 송신 await 중 들어온 새 이벤트가 유실되지 않도록 판단·송신 전에 clear한다.
            self._wake.clear()
            tick_mono = time.monotonic()
            # await 중 새 sensor가 들어와도 판단에 쓴 입력 스냅샷이 어긋나지 않도록 먼저 복사한다.
            snap_seq = self.last_sensor_seq
            snap_t = self.last_sensor_t
            snap_rx_mono = self.last_sensor_rx_mono
            snap_diag = self.last_diag
            out = self.judge.tick(tick_mono)
            cmd_seq, tx_wall = await self.send(out.cmd_msg())
            cmd_sent_mono = time.monotonic()
            state_seq, _ = await self.send(out.state_msg())
            pair = (out.state, out.reason)
            if pair != self._last_state_pair:
                self._last_state_pair = pair
                log.info("상태: %s/%s (front_m=%s, diag=%s)",
                         out.state, out.reason, out.front_m,
                         snap_diag["diag_cause"] if snap_diag else "none")
            self._trace({
                "event": "tick_tx",
                "cmd_seq": cmd_seq,
                "state_seq": state_seq,
                "tx_wall_t": tx_wall,
                "tx_mono_t": tick_mono,
                "cmd_sent_mono_t": cmd_sent_mono,
                "last_sensor_seq": snap_seq,
                "last_sensor_t": snap_t,
                "last_sensor_rx_mono_t": snap_rx_mono,
                "v": out.v,
                "w": out.w,
                "state": out.state,
                "reason": out.reason,
                "front_m": out.front_m,
                "observed": snap_diag["observed"] if snap_diag else None,
                "diag_cause": snap_diag["diag_cause"] if snap_diag else None,
                "outer_relaxed_used": snap_diag.get("outer_relaxed_used") if snap_diag else None,
                "scan_alive": snap_diag.get("scan_alive") if snap_diag else None,
            })
            if out.frame_req != self.frame_req:
                self.frame_req = out.frame_req
                await self.send({"type": "frame_req", "on": out.frame_req})
                self._frame_req_inflight = out.frame_req
                self._frame_req_sent_mono = tick_mono if out.frame_req else None
            elif (self.detector is not None and self.frame_req and self._frame_req_inflight
                  and self._frame_req_sent_mono is not None
                  and tick_mono - self._frame_req_sent_mono >= self.frame_req_retry_s):
                await self.send({"type": "frame_req", "on": True})
                self._frame_req_sent_mono = tick_mono
            due = tick_mono + period
            wait_s = max(0.0, due - time.monotonic())
            if not self._closed:
                try:
                    await asyncio.wait_for(self._wake.wait(), timeout=wait_s)
                except asyncio.TimeoutError:
                    pass


async def handshake(ws, timeout: float = 2.0, version: str = VERSION) -> str:
    await ws.send(json.dumps({"type": "hello", "seq": 0, "t": time.time(),
                              "role": "judge", "version": version}))
    try:
        msg = decode_message(await asyncio.wait_for(ws.recv(), timeout))
    except asyncio.TimeoutError:
        msg = None
    if not is_hello(msg, "server"):
        log.warning("유효한 서버 hello를 받지 못함")
        return "bad_hello"
    if msg["version"] != version:
        log.error("규약 버전이 다름: %s (내 버전 %s). 연결을 끊는다", msg["version"], version)
        return "version"
    return "ready"


async def receive_loop(ws, session):
    async for raw in ws:
        session.on_message(raw)


async def run_once(url: str, judge: Judge, trace: TraceLogger | None = None,
                   scan_trace: TraceLogger | None = None, version: str = VERSION,
                   detector=None) -> str:
    """한 번 접속해서 끊길 때까지 돈다. 끝난 이유를 돌려준다."""
    async with websockets.connect(url) as ws:
        status = await handshake(ws, version=version)
        if status != "ready":
            if trace is not None:
                trace.write({"event": "lifecycle", "state": "handshake_failed", "reason": status,
                             "wall_t": time.time(), "mono_t": time.monotonic()})
            return status
        s = Session(ws, judge, trace=trace, scan_trace=scan_trace, detector=detector)
        if trace is not None:
            trace.write({"event": "lifecycle", "state": "connected", "version": version,
                         "wall_t": time.time(), "mono_t": time.monotonic()})
        ticker = asyncio.create_task(s.tick_loop(judge.cfg.tick))
        receiver = asyncio.create_task(receive_loop(ws, s))
        try:
            done, _ = await asyncio.wait((ticker, receiver), return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        finally:
            s.close()
            s.judge.on_disconnect(time.monotonic())   # 끊긴 순간 가동 중이면 정지 잠금
            ticker.cancel()
            receiver.cancel()
            await asyncio.gather(ticker, receiver, return_exceptions=True)
            log.info("연결 종료: seq 건너뜀 %d, 형식 오류 %d, 버린 sensor 누적 %d",
                     s.seq_gaps, s.bad, s.judge.dropped_stale)
            if trace is not None:
                trace.write({"event": "lifecycle", "state": "disconnected",
                             "seq_gaps": s.seq_gaps, "bad": s.bad,
                             "dropped_stale": s.judge.dropped_stale,
                             "frame_rx_count": s.frame_rx_count,
                             "wall_t": time.time(), "mono_t": time.monotonic()},
                            priority=True)
        return "closed"


async def run(url: str, cfg: JudgeConfig, retry: float = 1.0, once: bool = False,
              log_jsonl: str | None = None, log_scan: str | None = None,
              version: str = VERSION, detector=None, async_log: bool = False) -> None:
    judge = Judge(cfg)                               # 재접속해도 같은 판단 코어를 쓴다
    trace = TraceLogger(log_jsonl, async_flush=async_log) if log_jsonl else None
    scan_trace = TraceLogger(log_scan, async_flush=async_log) if log_scan else None
    try:
        while True:
            try:
                why = await run_once(url, judge, trace=trace, scan_trace=scan_trace,
                                     version=version, detector=detector)
            except (OSError, asyncio.TimeoutError, websockets.ConnectionClosed, websockets.InvalidHandshake) as e:
                why = f"error: {e.__class__.__name__}"
            log.info("연결 끝 (%s)", why)
            if once or why == "version":
                return
            await asyncio.sleep(retry)
    finally:
        if trace is not None:
            trace.close()
        if scan_trace is not None:
            scan_trace.close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--url", default=os.environ.get("JUDGE_SERVER_URL", "ws://127.0.0.1:8765"))
    ap.add_argument("--once", action="store_true", help="끊기면 재접속하지 않고 끝냄")
    ap.add_argument("--protocol-version", default=VERSION,
                    help=f"규약 B 버전 (기본 {VERSION}, 영상 중계 연동 시 B-0.2)")
    ap.add_argument("--outer-min-valid-ratio", type=float, default=0.30,
                    help="열린 공간이 사전 확인된 시험 환경용 좌·우 바깥 묶음 유효율 기준 (기본 0.30)")
    ap.add_argument("--allow-outer-auto-resume", action="store_true",
                    help="통제 시험 전용: 중앙 정상+바깥 단발 미관측 정지 시 자동 재개 허용")
    ap.add_argument("--allow-test-turn", action="store_true",
                    help="통제 시험 전용: 제자리 회전 회피 허용 (기본 꺼짐)")
    ap.add_argument("--person-model", default=None,
                    help="CPU 사람 검출 TFLite 모델 경로 (지정 시 바이너리 frame 검출 활성화)")
    ap.add_argument("--person-score", type=float, default=0.5,
                    help="사람 검출 점수 기준 (기본 0.5)")
    ap.add_argument("--no-rotate", action="store_true",
                    help="영상 180도 회전을 하지 않음 (기본 180도 회전)")
    ap.add_argument("--log-jsonl", default=None,
                    help="지연·수용 여부·스캔 진단 분석용 JSONL 기록 파일 경로 (선택)")
    ap.add_argument("--log-scan", default=None,
                    help="원본 sensor.scan 저장용 JSONL 경로 (선택, 저장소 밖에 저장)")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    detector = None
    if a.person_model:
        detector = CpuPersonDetector(a.person_model, score_threshold=a.person_score,
                                     rotate_180=not a.no_rotate)
    cfg = JudgeConfig(
        outer_min_valid_ratio=a.outer_min_valid_ratio,
        allow_outer_auto_resume=a.allow_outer_auto_resume,
        allow_test_turn=a.allow_test_turn,
        require_person_clear_for_turn=detector is not None,
    )
    if (a.outer_min_valid_ratio < cfg.min_valid_ratio
            or a.allow_outer_auto_resume or a.allow_test_turn or detector is not None):
        log.info("시험/확장 옵션 활성: protocol=%s outer_min_valid_ratio=%.2f "
                 "allow_outer_auto_resume=%s allow_test_turn=%s person_detector=%s",
                 a.protocol_version, cfg.outer_min_valid_ratio,
                 cfg.allow_outer_auto_resume, cfg.allow_test_turn, detector is not None)
    async def _run_with_signals() -> None:
        task = asyncio.current_task()
        loop = asyncio.get_running_loop()
        if hasattr(signal, "SIGTERM") and task is not None:
            try:
                loop.add_signal_handler(signal.SIGTERM, task.cancel)
            except (NotImplementedError, RuntimeError):
                pass
        await run(a.url, cfg, once=a.once, log_jsonl=a.log_jsonl, log_scan=a.log_scan,
                  version=a.protocol_version, detector=detector, async_log=True)

    try:
        asyncio.run(_run_with_signals())
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass


if __name__ == "__main__":
    main()
