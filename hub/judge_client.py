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
import time

import websockets

from judge import Judge, JudgeConfig, scan_diag
from protocol_b import VERSION, decode_message, is_hello

log = logging.getLogger("judge_client")


class TraceLogger:
    """실기 지연·수용 여부 분석용 JSONL 기록기 (규약 밖 로컬 로그, 주소·토큰 기록 금지)."""

    def __init__(self, path: str | None):
        self._fp = open(path, "a", encoding="utf-8") if path else None

    def write(self, record: dict) -> None:
        if self._fp is None:
            return
        self._fp.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._fp.flush()

    def close(self) -> None:
        if self._fp is not None:
            self._fp.close()
            self._fp = None


class Session:
    """접속 1회 동안의 상태. 접속이 끝나면 버린다."""

    def __init__(self, ws, judge: Judge, trace: TraceLogger | None = None,
                 scan_trace: TraceLogger | None = None):
        self.ws = ws
        self.judge = judge
        self.trace = trace
        self.scan_trace = scan_trace
        self.seq = 0
        self.rx_seq = None
        self.seq_gaps = 0
        self.bad = 0
        self.frame_req = False
        self.synced = False      # 접속 뒤 첫 enable(상태 동기화)을 받았는가
        self.last_sensor_seq: int | None = None
        self.last_sensor_t: float | None = None
        self.last_sensor_rx_mono: float | None = None
        self.last_diag: dict | None = None
        self._last_state_pair: tuple[str, str] | None = None
        self.frame_rx_count = 0
        self._last_frame_rx_mono: float | None = None

    def _trace(self, record: dict) -> None:
        if self.trace is not None:
            self.trace.write(record)

    async def send(self, body: dict) -> tuple[int, float]:
        self.seq += 1
        tx_wall = time.time()
        await self.ws.send(json.dumps({**body, "seq": self.seq, "t": tx_wall}))
        return self.seq, tx_wall

    def on_message(self, raw) -> None:
        now = time.monotonic()   # 타임아웃은 이쪽 단조 시계, sensor의 t 비교는 벽시계(wall_now)
        wall_now = time.time()
        # 규약 B의 바이너리 frame은 제어에는 쓰지 않고 수신 시각·길이만 기록한다.
        if isinstance(raw, bytes):
            self.frame_rx_count += 1
            gap_s = round(now - self._last_frame_rx_mono, 6) if self._last_frame_rx_mono is not None else None
            self._last_frame_rx_mono = now
            self._trace({"event": "frame_rx", "index": self.frame_rx_count,
                         "bytes": len(raw), "gap_s": gap_s,
                         "rx_wall_t": wall_now, "rx_mono_t": now})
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
            else:
                log.debug("sensor 버림 (%s, 누적 %d)",
                          self.judge.last_sensor_drop_reason, self.judge.dropped_stale)
            self._trace({
                "event": "sensor_rx",
                "seq": seq,
                "sensor_t": sensor_t,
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
                log.info("enable %s%s", on, " (접속 동기화)" if sync else "")
                refused = self.judge.last_refusal if self.judge.refused_starts != before else None
                if refused:
                    log.warning("시작 거절: %s (diag=%s)",
                                refused, self.last_diag["diag_cause"] if self.last_diag else "none")
                self._trace({
                    "event": "enable_rx",
                    "seq": seq,
                    "msg_t": msg.get("t"),
                    "rx_wall_t": wall_now,
                    "rx_mono_t": now,
                    "on": on,
                    "sync": sync,
                    "refused": refused,
                })
            else:
                self.bad += 1
        elif kind == "hello":
            pass                                     # 접속 직후에만 확인
        else:
            log.debug("처리하지 않는 메시지 %s", kind)

    async def tick_loop(self, period: float) -> None:
        nxt = time.monotonic()
        while True:
            tick_mono = time.monotonic()
            out = self.judge.tick(tick_mono)
            cmd_seq, tx_wall = await self.send(out.cmd_msg())
            state_seq, _ = await self.send(out.state_msg())
            pair = (out.state, out.reason)
            if pair != self._last_state_pair:
                self._last_state_pair = pair
                log.info("상태: %s/%s (front_m=%s, diag=%s)",
                         out.state, out.reason, out.front_m,
                         self.last_diag["diag_cause"] if self.last_diag else "none")
            self._trace({
                "event": "tick_tx",
                "cmd_seq": cmd_seq,
                "state_seq": state_seq,
                "tx_wall_t": tx_wall,
                "tx_mono_t": tick_mono,
                "last_sensor_seq": self.last_sensor_seq,
                "last_sensor_t": self.last_sensor_t,
                "last_sensor_rx_mono_t": self.last_sensor_rx_mono,
                "v": out.v,
                "w": out.w,
                "state": out.state,
                "reason": out.reason,
                "front_m": out.front_m,
                "observed": self.last_diag["observed"] if self.last_diag else None,
                "diag_cause": self.last_diag["diag_cause"] if self.last_diag else None,
            })
            if out.frame_req != self.frame_req:
                self.frame_req = out.frame_req
                await self.send({"type": "frame_req", "on": out.frame_req})
            nxt += period
            await asyncio.sleep(max(0.0, nxt - time.monotonic()))


async def handshake(ws, timeout: float = 2.0) -> str:
    await ws.send(json.dumps({"type": "hello", "seq": 0, "t": time.time(),
                              "role": "judge", "version": VERSION}))
    try:
        msg = decode_message(await asyncio.wait_for(ws.recv(), timeout))
    except asyncio.TimeoutError:
        msg = None
    if not is_hello(msg, "server"):
        log.warning("유효한 서버 hello를 받지 못함")
        return "bad_hello"
    if msg["version"] != VERSION:
        log.error("규약 버전이 다름: %s (내 버전 %s). 연결을 끊는다", msg["version"], VERSION)
        return "version"
    return "ready"


async def receive_loop(ws, session):
    async for raw in ws:
        session.on_message(raw)


async def run_once(url: str, judge: Judge, trace: TraceLogger | None = None,
                   scan_trace: TraceLogger | None = None) -> str:
    """한 번 접속해서 끊길 때까지 돈다. 끝난 이유를 돌려준다."""
    async with websockets.connect(url) as ws:
        status = await handshake(ws)
        if status != "ready":
            if trace is not None:
                trace.write({"event": "lifecycle", "state": "handshake_failed", "reason": status,
                             "wall_t": time.time(), "mono_t": time.monotonic()})
            return status
        s = Session(ws, judge, trace=trace, scan_trace=scan_trace)
        if trace is not None:
            trace.write({"event": "lifecycle", "state": "connected", "version": VERSION,
                         "wall_t": time.time(), "mono_t": time.monotonic()})
        ticker = asyncio.create_task(s.tick_loop(judge.cfg.tick))
        receiver = asyncio.create_task(receive_loop(ws, s))
        try:
            done, _ = await asyncio.wait((ticker, receiver), return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        finally:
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
                             "wall_t": time.time(), "mono_t": time.monotonic()})
        return "closed"


async def run(url: str, cfg: JudgeConfig, retry: float = 1.0, once: bool = False,
              log_jsonl: str | None = None, log_scan: str | None = None) -> None:
    judge = Judge(cfg)                               # 재접속해도 같은 판단 코어를 쓴다
    trace = TraceLogger(log_jsonl) if log_jsonl else None
    scan_trace = TraceLogger(log_scan) if log_scan else None
    try:
        while True:
            try:
                why = await run_once(url, judge, trace=trace, scan_trace=scan_trace)
            except (OSError, websockets.ConnectionClosed, websockets.InvalidHandshake) as e:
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
    ap.add_argument("--log-jsonl", default=None,
                    help="지연·수용 여부·스캔 진단 분석용 JSONL 기록 파일 경로 (선택)")
    ap.add_argument("--log-scan", default=None,
                    help="원본 sensor.scan 저장용 JSONL 경로 (선택, 저장소 밖에 저장)")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    try:
        asyncio.run(run(a.url, JudgeConfig(), once=a.once,
                        log_jsonl=a.log_jsonl, log_scan=a.log_scan))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
