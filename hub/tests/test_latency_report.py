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


if __name__ == "__main__":
    unittest.main()
