"""위치 기준 정지 시험(바퀴 공중). 비상정지 5회, 타임아웃 5회를 0.2 m/s에서 잰다. 로봇 안에서 실행: python3 -u bench_stop_pose.py
정지 시각은 /odom 위치(pose)가 마지막으로 최종 위치에서 0.5 mm 넘게 벗어나 있던 시각이다. /odom 속도 값은 명령 되돌림이라 쓰지 않는다.
서버·rosbridge를 끈 상태(/cmd_vel_auto 발행자 0)에서만 실행한다. 바퀴가 공중에 떠 있어야 한다."""
import csv, math, os, sys, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool
SPEED, RUN_S, AFTER_S, N = 0.2, 3.0, 1.5, 5
rclpy.init(); n = Node("bench_stop_pose"); pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
st = {"x": None, "y": None, "o_t": 0.0, "stamp": 0.0, "cv": None, "cv_t": 0.0, "mode": "?"}
log = []   # (t, x, y, cv)
def on_odom(m): st.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, o_t=time.monotonic(), stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
def on_cmd(m): st.update(cv=m.linear.x, cv_t=time.monotonic())
n.create_subscription(Odometry, "/odom", on_odom, 10)
n.create_subscription(Twist, "/cmd_vel", on_cmd, 10)
n.create_subscription(String, "/safety_state", lambda m: st.update(mode=m.data), 10)
cli = n.create_client(SetBool, "/estop")
def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.002)
def sample_until(dur, send_until=None, hook=None):
    """dur초 동안 표본을 모으고, send_until(초)까지 SPEED를 20 Hz로 보낸다. hook(el)은 매 반복 호출."""
    t0 = time.monotonic(); nxt = 0.0; last = None
    while time.monotonic() - t0 < dur:
        now = time.monotonic(); el = now - t0
        if send_until is not None and el < send_until and now >= nxt:
            t = Twist(); t.linear.x = SPEED; pub.publish(t); nxt = now + 0.05; last = now
        rclpy.spin_once(n, timeout_sec=0.002)
        if st["x"] is not None: log.append((time.time(), st["x"], st["y"], st["cv"] if st["cv"] is not None else float("nan"), st["stamp"]))
        if hook: hook(el)
    return last
def estop_call(on):
    t = time.time(); tm = time.monotonic(); f = cli.call_async(SetBool.Request(data=on))
    while not f.done() and time.monotonic() - tm < 2.0: rclpy.spin_once(n, timeout_sec=0.002); log.append((time.time(), st["x"], st["y"], st["cv"] if st["cv"] is not None else float("nan"), st["stamp"]))
    return t, time.time()
def pose_stop(t_ref, t_end, k=0):
    """k=0: 수신 시각 기준, k=4: /odom 헤더 시각 기준. 같은 /odom 표본의 위치가 최종 위치에서 0.5 mm 넘게 벗어난 마지막 시각."""
    seg = [r for r in log if t_ref - 0.2 <= r[k] <= t_end + 1.0 and r[4] > 0]
    fin = seg[-1]; moved = [r for r in seg if r[k] >= t_ref and math.hypot(r[1] - fin[1], r[2] - fin[2]) > 0.0005]
    at_ref = min(seg, key=lambda r: abs(r[k] - t_ref))
    return (moved[-1][k] - t_ref) if moved else 0.0, math.hypot(fin[1] - at_ref[1], fin[2] - at_ref[2])
def cv_zero(t_ref):
    z = [r[0] for r in log if r[0] >= t_ref and r[3] == r[3] and abs(r[3]) < 1e-6]
    return (z[0] - t_ref) if z else float("nan")
spin(2.0)
if n.count_publishers("/cmd_vel_auto") - 1 != 0 or time.monotonic() - st["o_t"] > 0.6 or not cli.wait_for_service(timeout_sec=2.0):
    print("시작 불가: /cmd_vel_auto 발행자, /odom, /estop 확인"); rclpy.shutdown(); raise SystemExit(1)
print("바퀴가 공중에 있어야 합니다. 0.2 m/s, 비상정지 %d회 + 타임아웃 %d회 (위치 기준)" % (N, N), flush=True)
res_e, res_t = [], []
for i in range(N):
    log.clear(); box = {}
    def hook(el):
        if "call" not in box and el >= RUN_S:
            box["call"], box["resp"] = estop_call(True)
    sample_until(RUN_S + AFTER_S, send_until=RUN_S + AFTER_S, hook=hook)      # 발동 중에도 계속 보내 입력 무시를 같이 본다
    tc = box["call"]; sp, dist = pose_stop(tc, log[-1][0]); sp4, _ = pose_stop(tc, log[-1][0], 4)
    res_e.append((box["resp"] - tc, cv_zero(tc), sp, dist, sp4)); estop_call(False); spin(1.0)
    print("비상정지 %d: 응답 %.3fs, /cmd_vel 0까지 %.3fs, 위치 정지 수신기준 %.3fs / 헤더기준 %.3fs, 호출 뒤 이동 %.1f mm" % (i + 1, res_e[-1][0], res_e[-1][1], res_e[-1][2], sp4, res_e[-1][3] * 1000), flush=True)
for i in range(N):
    log.clear()
    sample_until(RUN_S, send_until=RUN_S); last = max(r[0] for r in log if r[3] == r[3] and r[3] > 0.05)   # 마지막으로 /cmd_vel>0 을 받은 시각의 근사
    sample_until(AFTER_S + 0.5)
    sp, dist = pose_stop(last, log[-1][0]); sp4, _ = pose_stop(last, log[-1][0], 4); res_t.append((cv_zero(last), sp, dist, sp4))
    print("타임아웃 %d: 마지막 /cmd_vel>0 뒤 /cmd_vel 0까지 %.3fs, 위치 정지 수신기준 %.3fs / 헤더기준 %.3fs, 이동 %.1f mm" % (i + 1, res_t[-1][0], res_t[-1][1], sp4, res_t[-1][2] * 1000), flush=True)
    spin(1.0)
def stat(vals): return "최소 %.3f 평균 %.3f 최대 %.3f" % (min(vals), sum(vals) / len(vals), max(vals))
print("== 요약 (초)")
print("비상정지 응답        ", stat([r[0] for r in res_e])); print("비상정지 /cmd_vel 0  ", stat([r[1] for r in res_e])); print("비상정지 위치 정지(수신)", stat([r[2] for r in res_e])); print("비상정지 위치 정지(헤더)", stat([r[4] for r in res_e]))
print("타임아웃 /cmd_vel 0  ", stat([r[0] for r in res_t])); print("타임아웃 위치 정지(수신)", stat([r[1] for r in res_t])); print("타임아웃 위치 정지(헤더)", stat([r[3] for r in res_t]))
print("호출 뒤 이동(mm) 비상정지 최대 %.1f, 타임아웃 최대 %.1f" % (max(r[3] for r in res_e) * 1000, max(r[2] for r in res_t) * 1000))
rclpy.shutdown()
