"""2단계 안전 정지 시험 (로봇 안에서 실행, 바퀴를 띄운 상태). /cmd_vel_auto 로 명령을 내고 /cmd_vel 반응 시간을 잰다."""
import json, math, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

rclpy.init(); n = Node("stage2_test")
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
cmd = []      # (t, lin, ang)  /cmd_vel
modes = []    # (t, mode, v)
odom = []     # (t, v)
front = [None]
def on_cmd(m): cmd.append((time.monotonic(), m.linear.x, m.angular.z))
def on_state(m):
    d = json.loads(m.data); modes.append((time.monotonic(), d["mode"], d["v"]))
def on_odom(m): odom.append((time.monotonic(), m.twist.twist.linear.x))
def on_scan(m):
    best = None
    for i, r in enumerate(m.ranges):
        a = m.angle_min + i * m.angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        if abs(a) <= math.radians(30) and r and r == r and r > 0.05 and r < 100:
            best = r if best is None else min(best, r)
    front[0] = best
n.create_subscription(Twist, "/cmd_vel", on_cmd, 10)
n.create_subscription(String, "/safety_state", on_state, 10)
n.create_subscription(Odometry, "/odom", on_odom, 10)
n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
cli = n.create_client(SetBool, "/estop")

def run(sec, lin=None, ang=0.0, at=None):
    """sec 동안 20 Hz로 명령(lin이 None이면 발행 안 함)을 내고 spin. at: (시각, 함수)를 한 번 실행"""
    end = time.monotonic() + sec; nxt = 0; done = False
    while time.monotonic() < end:
        now = time.monotonic()
        if at and not done and now >= at[0]:
            at[1](); done = True
        if lin is not None and now >= nxt:
            t = Twist(); t.linear.x = lin; t.angular.z = ang; pub.publish(t); nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.01)

def first_zero_after(t0, within=3.0):
    for t, l, a in cmd:
        if t >= t0 and abs(l) < 1e-6 and abs(a) < 1e-6: return t - t0
    return None
def max_abs(t0, t1):
    ls = [abs(l) for t, l, a in cmd if t0 <= t <= t1]; as_ = [abs(a) for t, l, a in cmd if t0 <= t <= t1]
    return (max(ls) if ls else None, max(as_) if as_ else None)
def modes_in(t0, t1):
    seq = []
    for t, m, v in modes:
        if t0 <= t <= t1 and (not seq or seq[-1] != m): seq.append(m)
    return seq
def estop(v):
    req = SetBool.Request(); req.data = v; f = cli.call_async(req); return f

assert cli.wait_for_service(timeout_sec=3), "/estop 서비스 없음"
run(1.0)
print("시작 상태: mode=%s, 전방 최소거리=%s m" % (modes[-1][1] if modes else None, "%.2f" % front[0] if front[0] else None))

# A. 타임아웃 정지
print("\n[A] 타임아웃 정지")
tA = time.monotonic(); run(3.0, lin=0.1)
l = [c for c in cmd if c[0] >= tA + 1.0]
print("  명령 0.1 m/s 중 /cmd_vel 선속도 (1~3초 구간) 최소/최대: %s/%s" % (min(c[1] for c in l), max(c[1] for c in l)))
print("  모드:", modes_in(tA, time.monotonic()), " odom 선속도 최대: %.3f" % max([abs(v) for t, v in odom if t >= tA + 1.0] or [0]))
t0 = time.monotonic(); run(1.5)
z = first_zero_after(t0)
print("  명령 끊은 뒤 /cmd_vel 이 0이 되기까지: %s 초 (목표 0.5초 이내)" % ("%.2f" % z if z is not None else "0이 되지 않음"))
print("  모드 변화:", modes_in(t0, time.monotonic()))

# B. 비상정지
print("\n[B] 비상정지")
tB = time.monotonic(); run(1.5, lin=0.1)
print("  발동 전 /cmd_vel 최대 선속도:", max_abs(tB + 0.5, time.monotonic())[0])
res = {}
def fire(): res["t"] = time.monotonic(); res["f"] = estop(True)
run(0.2, lin=0.1, at=(time.monotonic(), fire))
run(0.8, lin=0.1)
z = first_zero_after(res["t"])
print("  /estop 발동 뒤 /cmd_vel 이 0이 되기까지: %s 초" % ("%.2f" % z if z is not None else "0이 되지 않음"))
print("  서비스 응답:", res["f"].result() if res["f"].done() else "응답 없음")
tC = time.monotonic(); run(1.5, lin=0.1)
print("  비상정지 중 계속 0.1 m/s를 보낸 1.5초 동안 /cmd_vel 최대 (선, 각): %s, 모드 %s" % (max_abs(tC, time.monotonic()), modes_in(tC, time.monotonic())))
fr = estop(False); tR = time.monotonic(); run(0.5, lin=0.1)
print("  해제 응답:", fr.result() if fr.done() else "응답 없음")
tD = time.monotonic(); run(2.0, lin=0.1)
print("  해제 뒤 0.1 m/s를 보낸 2초: /cmd_vel 마지막 선속도 %s, 모드 변화 %s" % (cmd[-1][1], modes_in(tR, time.monotonic())))
run(1.0)

# C. 속도 상한
print("\n[C] 속도 상한 (선 1.0 m/s, 각 3.0 rad/s 입력)")
tE = time.monotonic(); run(2.5, lin=1.0, ang=3.0)
print("  /cmd_vel 최대 (선, 각): %s (상한 0.2, 1.5)" % (max_abs(tE + 0.5, time.monotonic()),))
run(1.5)
print("\n마지막 상태: /cmd_vel=%s 모드=%s" % (cmd[-1][1:], modes[-1][1]))
rclpy.shutdown()
