"""지면 속도 구분 시험: 0.05/0.10/0.15/0.20 m/s를 각 3초 보내고, 위치(x,y,yaw)로 실제 속도를 잰다.
로봇 안에서 실행. 서버·rosbridge 끈 상태. 중단: 총 이동 0.6 m, 정면 0.5 m 미만, /odom·/cmd_vel 0.6초 끊김, Ctrl-C = 비상정지."""
import csv, math, os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from stella_safety.core import front_min_distance
STEPS, SEND, REST, MAX_TRAVEL, MIN_FRONT = [0.05, 0.10, 0.15, 0.20], 3.0, 1.5, 0.6, 0.5
rclpy.init(); n = Node("speed_sweep"); pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
st = {"x": None, "y": None, "yaw": None, "ov": None, "o_t": 0.0, "cv": None, "cv_t": 0.0, "front": None}
def on_odom(m):
    q = m.pose.pose.orientation
    st.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)), ov=m.twist.twist.linear.x, o_t=time.monotonic())
n.create_subscription(Odometry, "/odom", on_odom, 10)
n.create_subscription(Twist, "/cmd_vel", lambda m: st.update(cv=m.linear.x, cv_t=time.monotonic()), 10)
n.create_subscription(LaserScan, "/scan", lambda m: st.update(front=front_min_distance(m.ranges, m.angle_min, m.angle_increment, 30.0, m.range_min, m.range_max)), qos_profile_sensor_data)
cli = n.create_client(SetBool, "/estop")
def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def estop(on):
    f = cli.call_async(SetBool.Request(data=on)); t = time.monotonic()
    while not f.done() and time.monotonic() - t < 2.0: rclpy.spin_once(n, timeout_sec=0.005)
spin(2.0)
pubs = n.count_publishers("/cmd_vel_auto") - 1
fr = st["front"]
if pubs != 0 or time.monotonic() - st["o_t"] > 0.6 or not cli.wait_for_service(timeout_sec=2.0) or fr is None or fr < 0.8:
    print("시작 불가: 발행자 %d, /odom %s, 정면 %s" % (pubs, "정상" if time.monotonic() - st["o_t"] < 0.6 else "끊김", fr)); rclpy.shutdown(); raise SystemExit(1)
x0, y0, yaw0 = st["x"], st["y"], st["yaw"]
print("정면 %.2f m에서 시작. 속도 %s m/s를 각 %.0f초 전진" % (fr, STEPS, SEND))
rows = []; marks = []; reason = None; t0 = time.monotonic(); nxt = 0.0
def run_phase(speed, dur):
    global reason, nxt
    ts = time.monotonic()
    while time.monotonic() - ts < dur:
        now = time.monotonic(); el = now - t0
        if now >= nxt:
            t = Twist(); t.linear.x = speed; pub.publish(t); nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.003)
        tr = math.hypot(st["x"] - x0, st["y"] - y0)
        rows.append((el, st["x"], st["y"], st["yaw"], st["cv"], st["ov"], st["front"]))
        if tr >= MAX_TRAVEL: reason = "총 이동 %.2f m" % tr
        elif st["front"] is not None and st["front"] < MIN_FRONT: reason = "정면 %.2f m" % st["front"]
        elif now - st["o_t"] > 0.6: reason = "/odom 끊김"
        elif now - st["cv_t"] > 0.6: reason = "/cmd_vel 끊김"
        if reason: return False
    return True
try:
    for v in STEPS:
        a = time.monotonic() - t0
        ok = run_phase(v, SEND); marks.append((v, a, time.monotonic() - t0))
        if not ok: break
        if not run_phase(0.0, REST): break
except KeyboardInterrupt:
    reason = "Ctrl-C"
estop(True); pub.publish(Twist()); spin(1.0); estop(False)
with open(os.path.expanduser("~/speed_sweep_last.csv"), "w", newline="", encoding="utf-8") as f:
    w = csv.writer(f); w.writerow(["시각_s", "x", "y", "yaw_rad", "cmd_vel", "odom_속도", "정면_m"])
    for r in rows: w.writerow(["" if v is None else "%.4f" % v for v in r])
print("종료 사유: %s" % (reason or "4단계 모두 완료"))
print("%6s %6s %9s %11s %7s %10s %10s" % ("명령", "구간", "위치증가", "위치기준속도", "비율", "yaw변화", "옆(y)이동"))
for v, a, b in marks:
    p = [r for r in rows if a + 1.0 <= r[0] <= b]      # 처음 1초는 가속 구간이라 뺀다
    if len(p) < 5: print("%6.2f   (구간 기록 부족)" % v); continue
    d = math.hypot(p[-1][1] - p[0][1], p[-1][2] - p[0][2]); dt = p[-1][0] - p[0][0]
    dyaw = (math.degrees(p[-1][3] - p[0][3]) + 180) % 360 - 180
    # 진행 방향 기준 옆 이동: 시작 yaw 방향의 직교 성분
    ang = p[0][3]; dx, dy = p[-1][1] - p[0][1], p[-1][2] - p[0][2]; lat = -dx * math.sin(ang) + dy * math.cos(ang)
    print("%6.2f %4.1fs %8.3fm %9.3fm/s %6.0f%% %+8.1f도 %+9.3fm" % (v, dt, d, d / dt, 100 * d / dt / v, dyaw, lat))
tr = math.hypot(rows[-1][1] - x0, rows[-1][2] - y0); print("총 이동 %.3f m, 전체 yaw 변화 %+.1f도 (저장: ~/speed_sweep_last.csv)" % (tr, (math.degrees(rows[-1][3] - yaw0) + 180) % 360 - 180))
rclpy.shutdown()
