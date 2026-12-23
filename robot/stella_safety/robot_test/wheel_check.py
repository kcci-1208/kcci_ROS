"""바퀴 띄운 상태 좌우 바퀴 비교 시험: 0.1 m/s를 10초 보내고, 엔코더 위치(x,y,yaw)에서 좌우 바퀴가 각각 얼마나 돌았는지 환산한다.
로봇 안에서 실행. 바퀴가 공중에 떠 있어야 함. 서버·rosbridge 끈 상태. 중단: /odom·/cmd_vel 0.6초 끊김, Ctrl-C = 비상정지.
환산(stella_md main.cpp 기준): 좌 = 이동 + 0.09*yaw, 우 = 이동 - 0.09*yaw (m). 1회전 = 0.21038 m."""
import math, os, time, csv
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
SEND, REST, SPEED, REV, HALF = 10.0, 2.0, 0.1, 0.21038, 0.09
rclpy.init(); n = Node("wheel_check"); pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
st = {"x": None, "y": None, "th": None, "o_t": 0.0, "cv": None, "cv_t": 0.0}
def on_odom(m):
    q = m.pose.pose.orientation
    st.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, th=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)), o_t=time.monotonic())
n.create_subscription(Odometry, "/odom", on_odom, 10)
n.create_subscription(Twist, "/cmd_vel", lambda m: st.update(cv=m.linear.x, cv_t=time.monotonic()), 10)
cli = n.create_client(SetBool, "/estop")
def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def estop(on):
    f = cli.call_async(SetBool.Request(data=on)); t = time.monotonic()
    while not f.done() and time.monotonic() - t < 2.0: rclpy.spin_once(n, timeout_sec=0.005)
spin(2.0)
if n.count_publishers("/cmd_vel_auto") - 1 != 0 or time.monotonic() - st["o_t"] > 0.6 or not cli.wait_for_service(timeout_sec=2.0):
    print("시작 불가: /cmd_vel_auto 발행자, /odom, /estop 확인"); rclpy.shutdown(); raise SystemExit(1)
x0, y0, th0 = st["x"], st["y"], st["th"]; rows = []; reason = None; nxt = 0.0
print("바퀴를 띄운 상태로 %.1f m/s를 %.0f초 보냅니다. 좌우 바퀴가 도는 모습을 보세요(바퀴에 테이프를 붙여 회전수를 세면 좋음)." % (SPEED, SEND), flush=True)
t0 = time.monotonic()
try:
    while True:
        now = time.monotonic(); el = now - t0
        if el < SEND and now >= nxt:
            t = Twist(); t.linear.x = SPEED; pub.publish(t); nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.003)
        rows.append((el, st["x"], st["y"], st["th"]))
        if now - st["o_t"] > 0.6: reason = "/odom 끊김"
        elif now - st["cv_t"] > 0.6: reason = "/cmd_vel 끊김"
        if reason or el > SEND + REST: break
except KeyboardInterrupt:
    reason = "Ctrl-C"
estop(True); pub.publish(Twist()); spin(1.0); estop(False)
with open(os.path.expanduser("~/wheel_check_last.csv"), "w", newline="", encoding="utf-8") as f:
    w = csv.writer(f); w.writerow(["시각_s", "x", "y", "yaw_rad"]); [w.writerow(["%.4f" % v for v in r]) for r in rows]
d = math.hypot(rows[-1][1] - x0, rows[-1][2] - y0); dth = rows[-1][3] - th0; dth = (dth + math.pi) % (2 * math.pi) - math.pi
left, right = d + HALF * dth, d - HALF * dth
print("종료 사유: %s" % (reason or "정상"))
print("엔코더 위치 이동 %.3f m (평균 %.3f m/s, 명령 %.2f의 %.0f%%), yaw %+.1f도" % (d, d / SEND, SPEED, 100 * d / SEND / SPEED, math.degrees(dth)))
print("좌 바퀴 %.3f m = %.2f회전, 우 바퀴 %.3f m = %.2f회전 (좌우 차이 %.1f%%)" % (left, left / REV, right, right / REV, 100 * (left - right) / d if d > 1e-6 else 0))
print("※ 명령대로라면 각 바퀴 %.2f회전. 눈으로 센 회전수와 비교하세요. 기록: ~/wheel_check_last.csv" % (SPEED * SEND / REV))
rclpy.shutdown()
