"""파이2 판단 로그(--log-jsonl), ping 로그, 로봇 CSV를 합쳐 지연·판단 지표를 요약한다.

사용 예:
  python3 latency_report.py --judge-jsonl run.jsonl
  python3 latency_report.py --judge-jsonl run.jsonl --ping ping.log --robot-csv robot.csv --chrony-error-ms 5
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
from collections import Counter
from typing import Any


PING_TIME_RE = re.compile(r"time[=<]\s*([0-9]+(?:\.[0-9]+)?)\s*ms", re.IGNORECASE)
PING_LOSS_RE = re.compile(r"(\d+(?:\.\d+)?)%\s*packet\s*loss", re.IGNORECASE)
PING_SEQ_RE = re.compile(r"icmp_seq[= ](\d+)", re.IGNORECASE)
PING_TXRX_RE = re.compile(r"(\d+)\s+packets\s+transmitted,\s+(\d+)\s+(?:packets\s+)?received", re.IGNORECASE)


def percentile(values: list[float], p: float) -> float | None:
    if not values:
        return None
    s = sorted(values)
    idx = min(len(s) - 1, max(0, int(math.ceil(len(s) * p)) - 1))
    return s[idx]


def stats_ms(values_s: list[float], *, scale: float = 1000.0) -> dict[str, Any]:
    n = len(values_s)
    if n == 0:
        return {"n": 0, "p50": None, "p95": None, "p99": None, "max": None, "p99_low_n": True}
    vals = [v * scale for v in values_s]
    return {
        "n": n,
        "p50": round(percentile(vals, 0.50), 2),
        "p95": round(percentile(vals, 0.95), 2),
        "p99": round(percentile(vals, 0.99), 2),
        "max": round(max(vals), 2),
        "p99_low_n": n < 100,
    }


def analyze_judge_jsonl(path: str) -> dict[str, Any]:
    """judge_client.py --log-jsonl 파일에서 통신 지연·판단 개선 지표를 집계한다."""
    bad_lines = 0
    events = Counter()
    drop_reasons = Counter()
    state_reasons = Counter()
    ages_s: list[float] = []
    acc_gaps: list[float] = []
    rx_gaps: list[float] = []          # 수용 여부와 무관한 수신 간격 (통신 공백)
    tick_gaps: list[float] = []
    prev_acc_mono: float | None = None
    prev_rx_mono: float | None = None
    used_sensor_mono: float | None = None   # 틱에 이미 쓰인 센서 (같은 센서의 재사용 틱 구분)
    reused_ticks = 0
    prev_tick_mono: float | None = None
    wait_to_tick_s: list[float] = []
    judge_send_s: list[float] = []
    seq_gaps = 0
    open_seq_gaps = 0
    seq_gaps_incomplete = False
    session_open = False
    session_had_data = False
    prev_seq: int | None = None
    accepted = 0
    robot_ok_true = 0
    outer_relaxed_cnt = 0
    scan_alive_fail_cnt = 0
    stop_transitions: list[dict[str, Any]] = []
    prev_state: str | None = None
    reconnects = 0

    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except ValueError:
                bad_lines += 1
                continue
            if not isinstance(r, dict):
                bad_lines += 1
                continue
            ev = r.get("event")
            events[ev] += 1
            if ev == "lifecycle":
                lstate = r.get("state")
                if lstate == "connected":
                    if session_open or session_had_data:
                        seq_gaps += open_seq_gaps
                        seq_gaps_incomplete = True
                    session_open = True
                    session_had_data = False
                    open_seq_gaps = 0
                    prev_seq = None
                    prev_acc_mono = None
                    prev_rx_mono = None
                    used_sensor_mono = None
                    prev_tick_mono = None
                    prev_state = None
                elif lstate == "disconnected":
                    reconnects += 1
                    dis_gaps = r.get("seq_gaps")
                    if isinstance(dis_gaps, int) and dis_gaps >= 0:
                        seq_gaps += dis_gaps
                    else:
                        seq_gaps += open_seq_gaps
                        seq_gaps_incomplete = True
                    session_open = False
                    session_had_data = False
                    open_seq_gaps = 0
                    prev_seq = None
                    prev_acc_mono = None
                    prev_rx_mono = None
                    used_sensor_mono = None
                    prev_tick_mono = None
                    prev_state = None
            elif ev == "enable_rx":
                session_had_data = True
                seq = r.get("seq")
                if isinstance(seq, int):
                    if prev_seq is not None and seq > prev_seq + 1:
                        open_seq_gaps += seq - prev_seq - 1
                    if prev_seq is None or seq > prev_seq:
                        prev_seq = seq
            elif ev == "sensor_rx":
                session_had_data = True
                seq = r.get("seq")
                if isinstance(seq, int):
                    if prev_seq is not None and seq > prev_seq + 1:
                        open_seq_gaps += seq - prev_seq - 1
                    if prev_seq is None or seq > prev_seq:
                        prev_seq = seq
                if r.get("robot_ok") is True:
                    robot_ok_true += 1
                age = r.get("age_s")
                if isinstance(age, (int, float)) and math.isfinite(age):
                    ages_s.append(float(age))
                rm = r.get("rx_mono_t")
                rm_f = float(rm) if isinstance(rm, (int, float)) and math.isfinite(rm) else None
                if rm_f is not None:
                    if prev_rx_mono is not None and rm_f >= prev_rx_mono:
                        rx_gaps.append(rm_f - prev_rx_mono)
                    prev_rx_mono = rm_f
                if r.get("accepted"):
                    accepted += 1
                    if rm_f is not None:
                        if prev_acc_mono is not None and rm_f >= prev_acc_mono:
                            acc_gaps.append(rm_f - prev_acc_mono)
                        prev_acc_mono = rm_f
                    d = r.get("scan_diag") or {}
                    if d.get("outer_relaxed_used") is True:
                        outer_relaxed_cnt += 1
                    if d.get("scan_alive") is False:
                        scan_alive_fail_cnt += 1
                else:
                    drop_reasons[r.get("drop_reason") or "unknown"] += 1
            elif ev == "tick_tx":
                st = r.get("state")
                rsn = r.get("reason")
                state_reasons[(st, rsn)] += 1
                tm = r.get("tx_mono_t")
                if isinstance(tm, (int, float)) and math.isfinite(tm):
                    tm_f = float(tm)
                    if prev_tick_mono is not None and tm_f >= prev_tick_mono:
                        tick_gaps.append(tm_f - prev_tick_mono)
                    prev_tick_mono = tm_f
                    lrx = r.get("last_sensor_rx_mono_t")
                    if isinstance(lrx, (int, float)) and math.isfinite(lrx) and tm_f >= lrx:
                        # 센서가 온 뒤 첫 틱까지만 대기로 센다. 새 센서가 없어 다시 쓴 틱은 대기가 아니다.
                        if lrx != used_sensor_mono:
                            wait_to_tick_s.append(float(tm_f - lrx))
                            used_sensor_mono = lrx
                        else:
                            reused_ticks += 1
                    cs = r.get("cmd_sent_mono_t")
                    if isinstance(cs, (int, float)) and math.isfinite(cs) and cs >= tm_f:
                        judge_send_s.append(float(cs - tm_f))
                if prev_state == "FORWARD" and st == "STOP":
                    stop_transitions.append({
                        "tx_wall_t": r.get("tx_wall_t"),
                        "reason": rsn,
                        "front_m": r.get("front_m"),
                    })
                prev_state = st

    if session_open or session_had_data:
        seq_gaps += open_seq_gaps
        seq_gaps_incomplete = True

    sensor_total = events["sensor_rx"]
    too_old = drop_reasons["too_old"]

    return {
        "bad_lines": bad_lines,
        "events": dict(events),
        "sensor_total": sensor_total,
        "accepted": accepted,
        "robot_ok_true": robot_ok_true,
        "drop_reasons": dict(drop_reasons),
        "too_old_ratio_pct": round(100.0 * too_old / sensor_total, 2) if sensor_total else 0.0,
        "seq_gaps": seq_gaps,
        "seq_gaps_incomplete": seq_gaps_incomplete,
        "reconnects": reconnects,
        "age_ms": stats_ms(ages_s),
        # 간격을 잴 수용 센서가 2건 미만이면 0회가 아니라 None(측정 불가)
        "sensor_gap_gt_500ms": sum(g > 0.5 for g in acc_gaps) if acc_gaps else None,
        "sensor_gap_max_ms": round(max(acc_gaps) * 1000.0, 2) if acc_gaps else None,
        "rx_gap_gt_500ms": sum(g > 0.5 for g in rx_gaps) if rx_gaps else None,
        "rx_gap_max_ms": round(max(rx_gaps) * 1000.0, 2) if rx_gaps else None,
        "cmd_period_ms": stats_ms(tick_gaps),
        "wait_to_tick_ms": stats_ms(wait_to_tick_s),
        "reused_ticks": reused_ticks,
        "judge_send_ms": stats_ms(judge_send_s),
        "state_reasons": {f"{k[0]}/{k[1]}": v for k, v in state_reasons.most_common()},
        "stop_transitions": stop_transitions,
        "outer_relaxed_cnt": outer_relaxed_cnt,
        "scan_alive_fail_cnt": scan_alive_fail_cnt,
    }


def analyze_ping_log(path: str) -> dict[str, Any]:
    """Linux ping 로그에서 RTT 분포와 손실률을 파싱한다(DUP! 제외)."""
    rtts_ms: list[float] = []
    unnumbered_timeouts = 0
    answered: set[int] = set()
    unanswered: set[int] = set()
    seg_missing = 0
    has_any_seq = False
    wrap_base = 0
    last_raw_seq: int | None = None
    dups = 0
    summary_loss_pct: float | None = None
    tx_cnt: int | None = None
    rx_cnt: int | None = None

    def _flush_seq_segment() -> None:
        nonlocal seg_missing, answered, unanswered, wrap_base, last_raw_seq
        seen = answered | unanswered
        if seen:
            seg_missing += max(seen) - min(seen) + 1 - len(seen)
        answered = set()
        unanswered = set()
        wrap_base = 0
        last_raw_seq = None

    def _unwrap_seq(raw_seq: int) -> int:
        nonlocal wrap_base, last_raw_seq, has_any_seq
        has_any_seq = True
        if last_raw_seq is not None and raw_seq < last_raw_seq and (last_raw_seq - raw_seq) > 32768:
            # 16비트 icmp_seq(65535 -> 0) 순환 처리
            wrap_base += 65536
        last_raw_seq = raw_seq
        return wrap_base + raw_seq

    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if line.startswith("PING ") and (answered or unanswered):
                _flush_seq_segment()
            if "DUP!" in line:
                dups += 1
                continue
            m = PING_TIME_RE.search(line)
            m_seq = PING_SEQ_RE.search(line)
            if m:
                if m_seq:
                    answered.add(_unwrap_seq(int(m_seq.group(1))))
                rtts_ms.append(float(m.group(1)))
                continue
            lower = line.lower()
            if any(w in lower for w in ("timeout", "timed out", "unreachable", "no answer")):
                if m_seq:
                    unanswered.add(_unwrap_seq(int(m_seq.group(1))))
                else:
                    unnumbered_timeouts += 1
            m_tx = PING_TXRX_RE.search(line)
            if m_tx:
                tx_cnt, rx_cnt = int(m_tx.group(1)), int(m_tx.group(2))
            m_loss = PING_LOSS_RE.search(line)
            if m_loss:
                summary_loss_pct = float(m_loss.group(1))

    # `ping -O`는 늦게 온 응답도 "no answer yet"을 먼저 찍으므로, 끝내 답이 없는 번호만 손실로 센다.
    timeouts = unnumbered_timeouts + len(unanswered - answered)
    counted_total = len(rtts_ms) + timeouts
    # 기본 ping은 손실 줄을 찍지 않는다. 손실 줄이 없으면 0%가 아니라 None(모름)이다.
    has_loss_lines = bool(unanswered) or unnumbered_timeouts > 0
    counted_loss_pct = round(100.0 * timeouts / counted_total, 2) if has_loss_lines else None
    seen = answered | unanswered
    if seen:
        seg_missing += max(seen) - min(seen) + 1 - len(seen)
    # 처음과 마지막 번호 사이에서 빠진 수(16비트 순환 반영). 로그 앞뒤의 손실은 알 수 없다.
    missing_seq = seg_missing if has_any_seq else None
    return {
        "rtt_ms": stats_ms(rtts_ms, scale=1.0),
        "dups_ignored": dups,
        "timeouts_counted": timeouts,
        "missing_seq": missing_seq,
        "counted_loss_pct": counted_loss_pct,
        "summary_loss_pct": summary_loss_pct,
        "summary_tx": tx_cnt,
        "summary_rx": rx_cnt,
    }


def analyze_robot_circle(
    robot_csv: str,
    judge_summary: dict[str, Any],
    *,
    enter_dist: float = 0.50,
    exit_dist: float = 0.55,
    speed_eps: float = 1e-4,
    max_window_s: float = 2.0,
    chrony_error_ms: float | None = None,
) -> dict[str, Any]:
    """로봇 CSV(wall_t,front_m,cmd_v)에서 장애물 진입→cmd=0 한 서클 왕복을 매칭한다."""
    rows: list[tuple[float, float, float]] = []
    bad_rows = 0
    with open(robot_csv, encoding="utf-8", errors="replace", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t = float(row["wall_t"])
                fm = float(row["front_m"])
                cv = float(row["cmd_v"])
            except (KeyError, TypeError, ValueError):
                bad_rows += 1
                continue
            if not (math.isfinite(t) and math.isfinite(fm) and math.isfinite(cv)) or fm <= 0.0:
                bad_rows += 1
                continue
            rows.append((t, fm, cv))

    in_obstacle = False
    transitions: list[tuple[int, float]] = []
    already_stopped = 0
    for i, (t, fm, cv) in enumerate(rows):
        if not in_obstacle and fm < enter_dist:
            in_obstacle = True
            prev_cv = rows[i - 1][2] if i > 0 else cv
            if abs(prev_cv) < speed_eps:
                already_stopped += 1
            else:
                transitions.append((i, t))
        elif in_obstacle and fm >= exit_dist:
            in_obstacle = False

    err_s = (chrony_error_ms / 1000.0) if chrony_error_ms is not None else 0.05
    j_stops = [
        s for s in judge_summary.get("stop_transitions", [])
        if isinstance(s.get("tx_wall_t"), (int, float))
    ]
    circle_s: list[float] = []
    ambiguous = 0
    unmatched = 0
    other_reason = 0

    for idx, t0 in transitions:
        # 로봇 시계 기준으로 t0 이후 첫 cmd_v≈0 도달 시각 t4 탐색
        t4 = None
        for j in range(idx, len(rows)):
            tj, _, cvj = rows[j]
            if tj - t0 > max_window_s:
                break
            if abs(cvj) < speed_eps:
                t4 = tj
                break
        if t4 is None:
            unmatched += 1
            continue
        # 파이2 STOP 전이와 교차 매칭 (시계 오차만큼 여유)
        cands = [
            s for s in j_stops
            if (t0 - err_s) <= s["tx_wall_t"] <= (t4 + err_s)
        ]
        if len(cands) > 1:
            ambiguous += 1
            continue
        if len(cands) == 1 and cands[0].get("reason") != "obstacle_front":
            other_reason += 1
            continue
        circle_s.append(t4 - t0)

    return {
        "bad_rows": bad_rows,
        "eligible_transitions": len(transitions),
        "already_stopped_excluded": already_stopped,
        "matched": len(circle_s),
        "ambiguous_excluded": ambiguous,
        "other_reason_excluded": other_reason,
        "unmatched": unmatched,
        "circle_rtt_ms": stats_ms(circle_s),
        "chrony_error_ms": chrony_error_ms,
        "one_way_status": (
            "미산출 (파이1 로그 없음 — 전체 왕복 t4-t0만 로봇 시계로 계산)"
        ),
    }


def _gap_text(count: int | None, max_ms: float | None) -> str:
    return "측정 불가 (sensor 2건 미만)" if count is None else f"{count}회 (최대 {max_ms} ms)"


def _pct_text(pct: float | None) -> str:
    return "모름" if pct is None else f"{pct}%"


def format_report(
    judge: dict[str, Any],
    ping: dict[str, Any] | None = None,
    circle: dict[str, Any] | None = None,
) -> str:
    lines = ["=== 파이2 판단·지연 요약 ==="]
    if judge["sensor_total"] == 0 and judge["events"].get("tick_tx", 0) == 0:
        lines.append("데이터 없음 (유효한 sensor_rx/tick_tx 기록이 없습니다)")
        if judge["bad_lines"]:
            lines.append(f"파싱 실패 줄: {judge['bad_lines']}")
        return "\n".join(lines)

    a = judge["age_ms"]
    p99_note = " (표본<100 주의)" if a["p99_low_n"] else ""
    gap_note = "(미종료 추정)" if judge.get("seq_gaps_incomplete") else ""
    lines.append(
        f"- sensor_rx: 총 {judge['sensor_total']}건 (수용 {judge['accepted']}, robot_ok {judge['robot_ok_true']}, "
        f"too_old {judge['drop_reasons'].get('too_old', 0)} [{judge['too_old_ratio_pct']}%], "
        f"seq_gaps {judge['seq_gaps']}{gap_note}, 재접속 {judge['reconnects']}, 파싱실패 {judge['bad_lines']})"
    )
    lines.append(
        f"- sensor 지연(age_s): N={a['n']} | P50 {a['p50']} ms | P95 {a['p95']} ms | "
        f"P99 {a['p99']} ms{p99_note} | Max {a['max']} ms"
    )
    if judge["drop_reasons"]:
        lines.append("- 버린 sensor 사유: " + ", ".join(
            f"{k} {v}건" for k, v in sorted(judge["drop_reasons"].items(), key=lambda kv: -kv[1])))
    lines.append(
        f"- 수용 sensor 공백(>0.5s): {_gap_text(judge['sensor_gap_gt_500ms'], judge['sensor_gap_max_ms'])}"
    )
    lines.append(
        f"- 전체 수신 공백(>0.5s, 버린 것 포함): {_gap_text(judge['rx_gap_gt_500ms'], judge['rx_gap_max_ms'])}"
    )
    cp = judge["cmd_period_ms"]
    lines.append(
        f"- cmd 송신 간격(상한 100 ms): N={cp['n']} | P50 {cp['p50']} ms | P95 {cp['p95']} ms | Max {cp['max']} ms"
    )
    wt = judge["wait_to_tick_ms"]
    js = judge["judge_send_ms"]
    lines.append(
        f"- 파이2 내부: 센서→첫 틱 대기 P50 {wt['p50']} ms (P95 {wt['p95']} ms, N={wt['n']}, 재사용 틱 {judge['reused_ticks']}건 제외) | 판단+송신 P50 {js['p50']} ms (P95 {js['p95']} ms)"
    )
    lines.append(
        f"- 판단 지표: FORWARD→STOP 전이 {len(judge['stop_transitions'])}회 | "
        f"바깥완화 적용 {judge['outer_relaxed_cnt']}건 | scan_alive 실패 {judge['scan_alive_fail_cnt']}건"
    )
    top_sr = ", ".join(f"{k}:{v}" for k, v in list(judge["state_reasons"].items())[:6])
    lines.append(f"- 상태/사유 분포: {top_sr}")

    if ping is not None:
        pr = ping["rtt_ms"]
        lines.append("=== Ping 요약 ===")
        lines.append(
            f"- RTT: N={pr['n']} | P50 {pr['p50']} ms | P95 {pr['p95']} ms | Max {pr['max']} ms "
            f"(DUP 제외 {ping['dups_ignored']})"
        )
        lines.append(
            f"- 손실률: 요약행 {_pct_text(ping['summary_loss_pct'])} | "
            f"직접집계 {_pct_text(ping['counted_loss_pct'])} (무응답 {ping['timeouts_counted']}) | "
            f"중간에 빠진 번호 {'모름' if ping['missing_seq'] is None else ping['missing_seq']}"
        )

    if circle is not None:
        cr = circle["circle_rtt_ms"]
        lines.append("=== 한 서클 왕복 (로봇→파이1→파이2→파이1→로봇) ===")
        lines.append(
            f"- 매칭: {circle['matched']}/{circle['eligible_transitions']} "
            f"(기정지 제외 {circle['already_stopped_excluded']}, 모호 제외 {circle['ambiguous_excluded']}, "
            f"타사유 제외 {circle['other_reason_excluded']}, 미매칭 {circle['unmatched']})"
        )
        lines.append(
            f"- 전체 왕복(t4-t0, 로봇 시계): N={cr['n']} | P50 {cr['p50']} ms | P95 {cr['p95']} ms | Max {cr['max']} ms"
        )
        lines.append(f"- 편도 분해: {circle['one_way_status']}")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description="파이2 판단·지연 로그 통합 요약기")
    ap.add_argument("--judge-jsonl", required=True, help="judge_client.py --log-jsonl 파일")
    ap.add_argument("--ping", default=None, help="Linux ping 출력 로그 파일 (선택)")
    ap.add_argument("--robot-csv", default=None, help="로봇 리스너 CSV(wall_t,front_m,cmd_v) (선택)")
    ap.add_argument("--chrony-error-ms", type=float, default=None, help="chrony 시계 오차 추정치(ms)")
    a = ap.parse_args()
    j = analyze_judge_jsonl(a.judge_jsonl)
    p = analyze_ping_log(a.ping) if a.ping else None
    c = analyze_robot_circle(a.robot_csv, j, chrony_error_ms=a.chrony_error_ms) if a.robot_csv else None
    print(format_report(j, p, c))


if __name__ == "__main__":
    main()
