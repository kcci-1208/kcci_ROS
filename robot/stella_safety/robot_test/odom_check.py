"""지면 /odom 비교 시험: 0.1 m/s를 5초 보내면서 /odom 위치 증가와 속도 값을 비교하고, 비상정지 뒤 위치가 멈추는 시각을 잰다.
로봇 안에서 실행. 서버·rosbridge 끈 상태. 중단: 이동 0.45 m, 정면 0.5 m 미만, /odom·/cmd_vel 0.6초 끊김, Ctrl-C = 비상정지."""
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from stella_safety.core import front_min_distance
SEND_S, SPEED, MAX_TRAVEL, MIN_FRONT = 5.0, 0.1, 0.45, 0.5
rclpy.init(); n = Node("odom_check"); pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
st = {"x": None, "y": None, "ov": None, "o_t": 0.0, "cv": None, "cv_t": 0.0, "front": None}
n.create_subscription(Odometry, "/odom", lambda m: st.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, ov=m.twist.twist.linear.x, o_t=time.monotonic()), 10)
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
if pubs != 0 or time.monotonic() - st["o_t"] > 0.6 or not cli.wait_for_service(timeout_sec=2.0) or st["front"] is None or st["front"] < 0.8:
    print("시작 불가: 발행자 %d, /odom %s, 정면 %s" % (pubs, "정상" if time.monotonic() - st["o_t"] < 0.6 else "끊김", st["front"])); rclpy.shutdown(); raise SystemExit(1)
x0, y0 = st["x"], st["y"]; print("정면 %.2f m에서 시작. 5초 전진 뒤 비상정지" % st["front"])
rows = []; reason = None; t0 = time.monotonic(); nxt = 0.0; t_stop = None
try:
    while True:
        now = time.monotonic(); el = now - t0
        if t_stop is None and now >= nxt:
            t = Twist(); t.linear.x = SPEED; pub.publish(t); nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.003)
        tr = math.hypot(st["x"] - x0, st["y"] - y0); rows.append((el, tr, st["ov"], st["cv"]))
        if t_stop is None:
            if el >= SEND_S: reason = "5초 전진 끝"
            elif tr >= MAX_TRAVEL: reason = "이동 %.2f m 도달" % tr
            elif st["front"] is not None and st["front"] < MIN_FRONT: reason = "정면 %.2f m" % st["front"]
            elif now - st["o_t"] > 0.6: reason = "/odom 끊김"
            elif now - st["cv_t"] > 0.6: reason = "/cmd_vel 끊김"
            if reason: t_stop = el; estop(True); pub.publish(Twist())
        elif el - t_stop > 3.0: break
except KeyboardInterrupt:
    estop(True); pub.publish(Twist()); print("!! Ctrl-C 비상정지"); spin(1.0); estop(False); rclpy.shutdown(); raise SystemExit(0)
spin(0.3); estop(False)
print("전진 종료 사유: %s (%.2f초에 비상정지 호출)" % (reason, t_stop))
print("%6s %9s %11s %11s %9s" % ("구간", "위치증가", "위치기준속도", "/odom속도", "/cmd_vel"))
w = 0.5; k = 0
while k * w < t_stop + 3.0:
    seg = [r for r in rows if k * w <= r[0] < (k + 1) * w]
    if len(seg) > 2:
        dtr = seg[-1][1] - seg[0][1]; ov = [r[2] for r in seg if r[2] is not None]; cv = [r[3] for r in seg if r[3] is not None]
        mark = "  <- 비상정지" if k * w <= t_stop < (k + 1) * w else ""
        print("%4.1f~%.1fs %8.3fm %9.3fm/s %9.3f %9.3f%s" % (k * w, (k + 1) * w, dtr, dtr / (seg[-1][0] - seg[0][0]), sum(ov) / len(ov) if ov else -1, sum(cv) / len(cv) if cv else -1, mark))
    k += 1
mv = [r for r in rows if r[0] > t_stop and r[1] - rows[[i for i, q in enumerate(rows) if q[0] >= t_stop][0]][1] > 0.0005]
last = max([r[0] for r in rows if r[0] >= t_stop and abs(r[1] - rows[-1][1]) > 0.0005] or [t_stop])
print("비상정지 호출 뒤 위치가 마지막으로 변한 시각: %.2f초 (호출 후 %.2f초)" % (last, last - t_stop))
print("최종 이동 %.3f m, 비상정지 시 이동 %.3f m" % (rows[-1][1], [r[1] for r in rows if r[0] >= t_stop][0]))
rclpy.shutdown()
