"""지면 정지 시험 1회: python3 -u ground_short.py estop|timeout
0.2 m/s(실제 약 0.07 m/s)를 3초 보낸 뒤 비상정지 또는 명령 끊기(타임아웃)로 멈추고, /odom 위치(헤더 시각 기준)로 정지 시각과 이동량을 잰다.
정면 0.8 m 이상에서 시작, 서버·rosbridge 끔(/cmd_vel_auto 발행자 0). 바퀴가 땅에 닿음: 사람이 옆에서 전원을 끌 수 있어야 한다.
중단(비상정지): 정면 0.5 m 미만, 마지막 명령 뒤 0.10 m 넘게 이동, /odom·/cmd_vel·/scan 0.6초 끊김, Ctrl-C."""
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from stella_safety.core import front_min_distance
MODE = sys.argv[1] if len(sys.argv) > 1 else ""
if MODE not in ("estop", "timeout"): print("사용법: ground_short.py estop|timeout"); raise SystemExit(2)
SPEED, SEND, AFTER, MIN_FRONT, MAX_AFTER = 0.2, 3.0, 3.0, 0.5, 0.10
rclpy.init(); n = Node("ground_short"); pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
st = {"x": None, "y": None, "stamp": 0.0, "o_t": 0.0, "cv": None, "cv_t": 0.0, "front": None, "scan_t": 0.0}
def on_odom(m): st.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, o_t=time.monotonic())
def on_scan(m): st.update(front=front_min_distance(m.ranges, m.angle_min, m.angle_increment, 30.0, m.range_min, m.range_max), scan_t=time.monotonic())
n.create_subscription(Odometry, "/odom", on_odom, 10)
n.create_subscription(Twist, "/cmd_vel", lambda m: st.update(cv=m.linear.x, cv_t=time.monotonic()), 10)
n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
cli = n.create_client(SetBool, "/estop")
def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.005)
def estop(on):
    f = cli.call_async(SetBool.Request(data=on)); t = time.monotonic()
    while not f.done() and time.monotonic() - t < 2.0: rclpy.spin_once(n, timeout_sec=0.003)
_t = time.monotonic()
while time.monotonic() - _t < 10.0:      # 노드를 막 켰을 때 다른 노드를 찾는 시간을 최대 10초 기다린다
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.monotonic() - st["o_t"] < 0.3 and time.monotonic() - st["scan_t"] < 0.6 and st["cv"] is not None and cli.service_is_ready(): break
spin(0.5)
fr0 = st["front"]
if n.count_publishers("/cmd_vel_auto") - 1 != 0 or time.monotonic() - st["o_t"] > 0.6 or time.monotonic() - st["scan_t"] > 0.6 or not cli.wait_for_service(timeout_sec=2.0) or fr0 is None or fr0 < 0.8:
    print("시작 불가: 발행자 %d, /odom %s, /scan %s, 정면 %s (0.8 m 이상 필요)" % (n.count_publishers("/cmd_vel_auto") - 1, "정상" if time.monotonic() - st["o_t"] < 0.6 else "끊김", "정상" if time.monotonic() - st["scan_t"] < 0.6 else "끊김", fr0)); rclpy.shutdown(); raise SystemExit(1)
x0, y0 = st["x"], st["y"]; rows = []; reason = None; t_last = None; t_call = None; nxt = 0.0; t_pub = None
print("[%s] 정면 %.2f m에서 시작: %.1f m/s를 %.0f초 보낸 뒤 %s" % (MODE, fr0, SPEED, SEND, "비상정지" if MODE == "estop" else "명령 끊기"), flush=True)
t0 = time.monotonic(); phase = "send"
try:
    while True:
        now = time.monotonic(); el = now - t0
        if phase == "send":
            if el < SEND:
                if now >= nxt: t = Twist(); t.linear.x = SPEED; pub.publish(t); nxt = now + 0.05; t_pub = time.time()   # 마지막으로 보낸 시각
            else:
                t_last = t_pub; phase = "after"
                if MODE == "estop": t_call = time.time(); estop(True); pub.publish(Twist())
        rclpy.spin_once(n, timeout_sec=0.003)
        rows.append((time.time(), st["x"], st["y"], st["cv"], st["stamp"], el))
        if now - st["o_t"] > 0.6: reason = "/odom 끊김"
        elif now - st["scan_t"] > 0.6: reason = "/scan 끊김"
        elif now - st["cv_t"] > 0.6: reason = "/cmd_vel 끊김"
        elif phase in ("send", "after") and math.hypot(st["x"] - x0, st["y"] - y0) >= 0.15 and (st["front"] is None or fr0 - st["front"] < 0.5 * math.hypot(st["x"] - x0, st["y"] - y0)): reason = "지면 아님/미끄러짐/옆 물체 의심 (이동 %.2f m인데 정면은 %.2f m 변함)" % (math.hypot(st["x"] - x0, st["y"] - y0), fr0 - (st["front"] if st["front"] is not None else fr0))
        elif st["front"] is not None and st["front"] < MIN_FRONT: reason = "정면 %.2f m (< %.2f)" % (st["front"], MIN_FRONT)
        elif phase == "after" and math.hypot(st["x"] - [r for r in rows if r[5] >= SEND][0][1], st["y"] - [r for r in rows if r[5] >= SEND][0][2]) > MAX_AFTER: reason = "마지막 명령 뒤 %.2f m 넘게 이동" % MAX_AFTER
        elif phase == "after" and el > SEND + AFTER: break
        if reason: break
except KeyboardInterrupt: reason = "Ctrl-C"
if reason:
    estop(True); pub.publish(Twist()); spin(1.0); pub.publish(Twist()); estop(False); rclpy.shutdown()
    print("!! 중단: %s -> 비상정지. 무효(재시험 또는 배치 확인)" % reason); raise SystemExit(1)
pub.publish(Twist()); spin(0.2); estop(False) if MODE == "estop" else None
ref = t_call if MODE == "estop" else t_last
seg = [r for r in rows if r[4] >= ref - 0.2]; fin = seg[-1]
moved = [r for r in seg if r[4] >= ref and math.hypot(r[1] - fin[1], r[2] - fin[2]) > 0.0005]
at = min(seg, key=lambda r: abs(r[4] - ref)); dist = math.hypot(fin[1] - at[1], fin[2] - at[2])
z = [r[0] for r in rows if r[0] >= ref and r[3] is not None and abs(r[3]) < 1e-6]
total = math.hypot(fin[1] - x0, fin[2] - y0)
print("== 결과 [%s]" % MODE)
print("  명령 중단/비상정지 뒤 /cmd_vel 0까지 %.3f초, 위치 정지까지 %.3f초(/odom 헤더 기준), 그 뒤 이동 %.1f mm" % ((z[0] - ref) if z else float("nan"), (moved[-1][4] - ref) if moved else 0.0, dist * 1000))
print("  출발 정면 %.2f m, 최종 정면 %s (정면 변화 %+.2f m), 총 이동 %.3f m" % (fr0, "%.2f m" % st["front"] if st["front"] is not None else "-", (st["front"] - fr0) if st["front"] is not None else float("nan"), total))
rclpy.shutdown()
