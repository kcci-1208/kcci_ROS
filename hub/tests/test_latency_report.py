"""TraceLogger 주기 fsync와 latency_report.py 단위 테스트."""
import json
import os
import tempfile
import time
import unittest

from judge_client import TraceLogger
from latency_report import (
    analyze_judge_jsonl,
    analyze_ping_log,
    analyze_robot_circle,
    format_report,
)


class TraceLoggerAndLatencyReportTest(unittest.TestCase):
    def test_async_trace_logger_flushes_periodically_and_on_close(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "trace.jsonl")
            tl = TraceLogger(p, async_flush=True, flush_interval_s=0.1, use_fsync=True)
            tl.write({"event": "a", "n": 1})
            time.sleep(0.25)
            # 새 줄이 없어도 주기 flush로 디스크에 반영됨
            with open(p, encoding="utf-8") as f:
                lines = [json.loads(x) for x in f if x.strip()]
            self.assertEqual(len(lines), 1)
            tl.write({"event": "b", "n": 2})
            tl.close()
            with open(p, encoding="utf-8") as f:
                lines = [json.loads(x) for x in f if x.strip()]
            self.assertEqual([x["n"] for x in lines], [1, 2])

    def test_empty_and_truncated_jsonl_do_not_crash(self):
        with tempfile.TemporaryDirectory() as td:
            empty_p = os.path.join(td, "empty.jsonl")
            open(empty_p, "w", encoding="utf-8").close()
            rep = format_report(analyze_judge_jsonl(empty_p))
            self.assertIn("데이터 없음", rep)

            trunc_p = os.path.join(td, "trunc.jsonl")
            with open(trunc_p, "w", encoding="utf-8") as f:
                f.write(json.dumps({"event": "sensor_rx", "seq": 1, "age_s": 0.01, "accepted": True,
                                    "rx_mono_t": 1.0, "robot_ok": True, "scan_diag": {}}) + "\n")
                f.write('{"event": "sensor_rx", "broken": \n')
            res = analyze_judge_jsonl(trunc_p)
            self.assertEqual(res["sensor_total"], 1)
            self.assertEqual(res["bad_lines"], 1)

    def test_ping_parser_ignores_dup_and_counts_timeout(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "ping.log")
            with open(p, "w", encoding="utf-8") as f:
                f.write("64 bytes from x: icmp_seq=1 ttl=64 time=0.20 ms\n")
                f.write("64 bytes from x: icmp_seq=1 ttl=64 time=0.25 ms (DUP!)\n")
                f.write("Request timeout for icmp_seq 2\n")
                f.write("64 bytes from x: icmp_seq=3 ttl=64 time=1.40 ms\n")
                f.write("3 packets transmitted, 2 received, 33% packet loss, time 400ms\n")
            res = analyze_ping_log(p)
            self.assertEqual(res["rtt_ms"]["n"], 2)
            self.assertEqual(res["dups_ignored"], 1)
            self.assertEqual(res["timeouts_counted"], 1)
            self.assertEqual(res["summary_loss_pct"], 33.0)

    def test_robot_circle_matching_and_excludes_already_stopped(self):
        with tempfile.TemporaryDirectory() as td:
            j_path = os.path.join(td, "j.jsonl")
            r_path = os.path.join(td, "r.csv")
            with open(j_path, "w", encoding="utf-8") as f:
                f.write(json.dumps({"event": "tick_tx", "tx_wall_t": 100.0, "tx_mono_t": 10.0,
                                    "cmd_sent_mono_t": 10.002, "last_sensor_rx_mono_t": 9.95,
                                    "state": "FORWARD", "reason": "none"}) + "\n")
                f.write(json.dumps({"event": "tick_tx", "tx_wall_t": 100.12, "tx_mono_t": 10.1,
                                    "cmd_sent_mono_t": 10.103, "last_sensor_rx_mono_t": 10.08,
                                    "state": "STOP", "reason": "obstacle_front"}) + "\n")
            with open(r_path, "w", encoding="utf-8") as f:
                f.write("wall_t,front_m,cmd_v\n")
                f.write("100.00,1.20,0.10\n")
                f.write("100.10,0.40,0.10\n")   # t0=100.10 (전진 중 진입)
                f.write("100.18,0.40,0.00\n")   # t4=100.18 -> 왕복 80 ms
                f.write("100.50,1.20,0.00\n")   # 해제
                f.write("100.60,0.40,0.00\n")   # 이미 정지 중 진입 -> 제외
            js = analyze_judge_jsonl(j_path)
            cs = analyze_robot_circle(r_path, js, chrony_error_ms=10.0)
            self.assertEqual(cs["eligible_transitions"], 1)
            self.assertEqual(cs["already_stopped_excluded"], 1)
            self.assertEqual(cs["matched"], 1)
            self.assertAlmostEqual(cs["circle_rtt_ms"]["p50"], 80.0, places=1)

    def test_trace_logger_handles_io_error_and_full_queue(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "err.jsonl")
            tl = TraceLogger(p, async_flush=False)

            class FailingFP:
                def write(self, _):
                    raise OSError("disk full")

                def flush(self):
                    raise OSError("disk full")

                def close(self):
                    pass

            tl._fp.close()
            tl._fp = FailingFP()
            # OSError가 발생해도 예외를 밖으로 던지지 않고 기록만 중단한다
            tl.write({"event": "x"})
            self.assertTrue(tl._dead)
            tl.write({"event": "y"})
            tl.close()

            # 비동기 모드 큐 상한 초과 시 블로킹하지 않고 priority disconnected는 close()에서 유실되지 않음
            p2 = os.path.join(td, "bounded.jsonl")
            tl2 = TraceLogger(p2, async_flush=True, flush_interval_s=0.2, use_fsync=False, max_queue=1)
            for i in range(20):
                tl2.write({"event": "flood", "i": i})
            tl2.write({"event": "lifecycle", "state": "disconnected", "seq_gaps": 0}, priority=True)
            tl2.close()
            with open(p2, encoding="utf-8") as f:
                recs = [json.loads(x) for x in f if x.strip()]
            self.assertTrue(any(r.get("event") == "lifecycle" and r.get("state") == "disconnected" for r in recs))

    def test_seq_gaps_uses_official_disconnected_and_splits_sessions(self):
        with tempfile.TemporaryDirectory() as td:
            # 1) 정상 종료 세션: enable_rx가 중간 seq를 써도 disconnected 공식 seq_gaps=0을 사용
            p_clean = os.path.join(td, "clean.jsonl")
            with open(p_clean, "w", encoding="utf-8") as f:
                for rec in [
                    {"event": "lifecycle", "state": "connected", "mono_t": 1.0},
                    {"event": "sensor_rx", "seq": 1, "age_s": 0.01, "accepted": True, "rx_mono_t": 1.1, "robot_ok": True, "scan_diag": {}},
                    {"event": "enable_rx", "seq": 2, "on": True},
                    {"event": "sensor_rx", "seq": 3, "age_s": 0.01, "accepted": True, "rx_mono_t": 1.2, "robot_ok": True, "scan_diag": {}},
                    {"event": "lifecycle", "state": "disconnected", "seq_gaps": 0, "mono_t": 1.3},
                ]:
                    f.write(json.dumps(rec) + "\n")
            res_clean = analyze_judge_jsonl(p_clean)
            self.assertEqual(res_clean["seq_gaps"], 0)
            self.assertFalse(res_clean["seq_gaps_incomplete"])

            # 2) 다중 세션 + 마지막 세션 미종료: 세션 간 공백은 gap에서 제외, 미종료 세션은 fallback 집계
            p_multi = os.path.join(td, "multi.jsonl")
            with open(p_multi, "w", encoding="utf-8") as f:
                for rec in [
                    {"event": "lifecycle", "state": "connected", "mono_t": 1.0},
                    {"event": "sensor_rx", "seq": 1, "age_s": 0.01, "accepted": True, "rx_mono_t": 1.0, "robot_ok": True, "scan_diag": {}},
                    {"event": "sensor_rx", "seq": 2, "age_s": 0.01, "accepted": True, "rx_mono_t": 1.1, "robot_ok": True, "scan_diag": {}},
                    {"event": "tick_tx", "tx_mono_t": 1.0, "cmd_sent_mono_t": 1.001, "state": "IDLE", "reason": "disabled"},
                    {"event": "tick_tx", "tx_mono_t": 1.1, "cmd_sent_mono_t": 1.101, "state": "FORWARD", "reason": "none"},
                    {"event": "lifecycle", "state": "disconnected", "seq_gaps": 0, "mono_t": 1.2},
                    # 100초 뒤 재접속 (미종료 세션, seq 3 누락; 첫 tick이 STOP이어도 세션 간 가짜 전이로 잡지 않음)
                    {"event": "lifecycle", "state": "connected", "mono_t": 101.0},
                    {"event": "sensor_rx", "seq": 1, "age_s": 0.01, "accepted": True, "rx_mono_t": 101.0, "robot_ok": True, "scan_diag": {}},
                    {"event": "enable_rx", "seq": 2, "on": True},
                    {"event": "sensor_rx", "seq": 4, "age_s": 0.01, "accepted": True, "rx_mono_t": 101.1, "robot_ok": True, "scan_diag": {}},
                    {"event": "tick_tx", "tx_mono_t": 101.0, "cmd_sent_mono_t": 101.001, "state": "STOP", "reason": "link_lost"},
                    {"event": "tick_tx", "tx_mono_t": 101.1, "cmd_sent_mono_t": 101.101, "state": "STOP", "reason": "link_lost"},
                ]:
                    f.write(json.dumps(rec) + "\n")
            res_multi = analyze_judge_jsonl(p_multi)
            self.assertEqual(res_multi["seq_gaps"], 1)
            self.assertTrue(res_multi["seq_gaps_incomplete"])
            self.assertEqual(res_multi["sensor_gap_gt_500ms"], 0)
            self.assertAlmostEqual(res_multi["sensor_gap_max_ms"], 100.0, places=1)
            self.assertAlmostEqual(res_multi["cmd_period_ms"]["max"], 100.0, places=1)
            self.assertEqual(len(res_multi["stop_transitions"]), 0)
            self.assertIn("미종료 추정", format_report(res_multi))

    def test_rx_vs_accepted_gaps_reused_ticks_and_ping_missing_seq(self):
        with tempfile.TemporaryDirectory() as td:
            # 수용 공백과 전체 수신 공백 분리, 재사용 틱 제외 확인
            j_path = os.path.join(td, "j2.jsonl")
            with open(j_path, "w", encoding="utf-8") as f:
                for rec in [
                    {"event": "lifecycle", "state": "connected", "mono_t": 1.0},
                    {"event": "sensor_rx", "seq": 1, "age_s": 0.01, "accepted": True, "rx_mono_t": 1.0, "robot_ok": True, "scan_diag": {}},
                    {"event": "tick_tx", "tx_mono_t": 1.02, "cmd_sent_mono_t": 1.021, "last_sensor_rx_mono_t": 1.0, "state": "IDLE", "reason": "disabled"},
                    # 같은 센서(rx_mono_t=1.0)를 재사용한 두 번째 틱 -> wait_to_tick_ms에서 제외
                    {"event": "tick_tx", "tx_mono_t": 1.12, "cmd_sent_mono_t": 1.121, "last_sensor_rx_mono_t": 1.0, "state": "IDLE", "reason": "disabled"},
                    {"event": "sensor_rx", "seq": 2, "age_s": 0.40, "accepted": False, "drop_reason": "too_old", "rx_mono_t": 1.3, "robot_ok": True},
                    {"event": "sensor_rx", "seq": 3, "age_s": 0.01, "accepted": True, "rx_mono_t": 1.6, "robot_ok": True, "scan_diag": {}},
                    {"event": "lifecycle", "state": "disconnected", "seq_gaps": 0, "mono_t": 1.7},
                ]:
                    f.write(json.dumps(rec) + "\n")
            res = analyze_judge_jsonl(j_path)
            self.assertEqual(res["sensor_gap_gt_500ms"], 1)   # 수용 간격: 1.6 - 1.0 = 0.6s > 0.5s
            self.assertEqual(res["rx_gap_gt_500ms"], 0)       # 전체 수신 간격: 0.3s, 0.3s
            self.assertEqual(res["wait_to_tick_ms"]["n"], 1)
            self.assertEqual(res["reused_ticks"], 1)
            self.assertAlmostEqual(res["wait_to_tick_ms"]["p50"], 20.0, places=1)
            rep = format_report(res)
            self.assertIn("재사용 틱 1건 제외", rep)
            self.assertIn("too_old 1건", rep)

            # 기본 ping(손실 줄 없음)은 counted_loss_pct=None(모름), 빠진 번호(icmp_seq=2)는 missing_seq=1
            p_path = os.path.join(td, "p2.log")
            with open(p_path, "w", encoding="utf-8") as f:
                f.write("64 bytes from x: icmp_seq=1 ttl=64 time=1.0 ms\n")
                f.write("64 bytes from x: icmp_seq=3 ttl=64 time=2.0 ms\n")
            pres = analyze_ping_log(p_path)
            self.assertIsNone(pres["counted_loss_pct"])
            self.assertEqual(pres["missing_seq"], 1)

            # Codex/Claude 검토 회귀: 16비트 icmp_seq(65535 -> 0) 순환 시 누락 0건으로 정확 집계
            p_wrap = os.path.join(td, "p_wrap.log")
            with open(p_wrap, "w", encoding="utf-8") as f:
                f.write("64 bytes from x: icmp_seq=65534 ttl=64 time=1.0 ms\n")
                f.write("64 bytes from x: icmp_seq=65535 ttl=64 time=1.1 ms\n")
                f.write("64 bytes from x: icmp_seq=0 ttl=64 time=1.2 ms\n")
                f.write("64 bytes from x: icmp_seq=1 ttl=64 time=1.3 ms\n")
            pres_w = analyze_ping_log(p_wrap)
            self.assertEqual(pres_w["missing_seq"], 0)


if __name__ == "__main__":
    unittest.main()
