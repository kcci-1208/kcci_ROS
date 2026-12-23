"""이동 중 타임아웃 정지 시험(/odom 기준). 로봇 안에서, 바퀴를 띄운 상태, 서버·rosbridge를 끈 상태에서 실행한다.

/cmd_vel_auto 로 0.1 m/s를 3초 내서 바퀴를 돌린 뒤 명령을 끊고(마지막 명령 시각 = t0),
/cmd_vel 이 0이 되기까지와 /odom 속도 값(명령 되돌림, 바퀴 속도 아님)이 0이 되기까지 걸린 시간을 잰다. 5번 반복한다.
명령을 끊은 뒤에는 /cmd_vel_auto 를 전혀 내지 않는다(서버가 사라진 상황).
이동 중 /scan 이 끊기면 전진이 막혀 /cmd_vel 이 일찍 0이 될 수 있어, 그 시도는 따로 표시한다.
"""
import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

TRIALS = 5
SPEED = 0.1

rclpy.init(); n = Node("bench_timeout_moving")
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
cmd = {"v": None, "t": 0.0}; odom = {"v": None, "t": 0.0}; scan = {"t": 0.0}
n.create_subscription(Twist, "/cmd_vel", lambda m: cmd.update(v=m.linear.x, t=time.monotonic()), 10)
n.create_subscription(Odometry, "/odom", lambda m: odom.update(v=m.twist.twist.linear.x, t=time.monotonic()), 10)
n.create_subscription(LaserScan, "/scan", lambda m: scan.update(t=time.monotonic()), qos_profile_sensor_data)

def spin(sec, publish=None):
    end = time.monotonic() + sec; nxt = 0.0; last = None
    while time.monotonic() < end:
        now = time.monotonic()
        if publish is not None and now >= nxt:
            t = Twist(); t.linear.x = publish; pub.publish(t); nxt = now + 0.05; last = now
        rclpy.spin_once(n, timeout_sec=0.005)
    return last

rows = []
for i in range(1, TRIALS + 1):
    spin(2.0)                                                       # 명령 없이 기다려 정지 상태로 만든다
    t_start = time.monotonic(); reached = None
    while time.monotonic() - t_start < 4.0:
        spin(0.05, publish=SPEED)
        if odom["v"] is not None and odom["v"] >= 0.08 and cmd["v"] is not None and cmd["v"] >= 0.09:
            reached = time.monotonic() - t_start; break
    if reached is None:
        print("시도 %d: 무효 (바퀴가 안 돎: /cmd_vel=%s /odom=%s)" % (i, cmd["v"], odom["v"])); continue
    spin(1.5, publish=SPEED)
    t_last = None
    end = time.monotonic() + 1.0; nxt = 0.0
    while time.monotonic() < end:                                   # 마지막으로 낸 명령 시각을 t0로 잡는다
        now = time.monotonic()
        if now >= nxt and now < end - 0.0:
            t = Twist(); t.linear.x = SPEED; pub.publish(t); t_last = now; nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.005)
        if now > end - 0.07: break
    t0 = t_last if t_last is not None else time.monotonic()
    scan_gap_before = time.monotonic() - scan["t"]
    t_cmd = t_odom = None; end = t0 + 3.0; v_before = odom["v"]; scan_lost = False
    while time.monotonic() < end:                                   # 명령을 내지 않고 지켜본다
        rclpy.spin_once(n, timeout_sec=0.002)
        if time.monotonic() - scan["t"] > 2.0: scan_lost = True
        if t_cmd is None and cmd["t"] > t0 and abs(cmd["v"]) < 1e-6:
            t_cmd = cmd["t"] - t0
        if t_odom is None and odom["t"] > t0 and odom["v"] is not None and abs(odom["v"]) < 0.01 and t_cmd is not None:
            t_odom = odom["t"] - t0
    flag = " [주의: /scan 끊김 겹침, 무효]" if scan_lost else ""
    print("시도 %d: 마지막 명령 후 /cmd_vel 0까지 %s, /odom 0까지 %s%s"
          % (i, "%.3fs" % t_cmd if t_cmd is not None else "못함", "%.3fs" % t_odom if t_odom is not None else "못함", flag))
    if not scan_lost and t_cmd is not None and t_odom is not None:
        rows.append((t_cmd, t_odom))
    spin(0.5)
print("== 요약 (유효 %d / %d회)" % (len(rows), TRIALS))
for idx, name in ((0, "/cmd_vel 0까지"), (1, "/odom 속도 값(명령 되돌림) 0까지")):
    v = [r[idx] for r in rows]
    if v: print("%s: 최소 %.3f / 평균 %.3f / 최대 %.3f 초" % (name, min(v), sum(v)/len(v), max(v)))
rclpy.shutdown()
