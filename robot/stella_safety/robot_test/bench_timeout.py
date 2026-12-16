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

LASTPUB=[0.0]
def run(sec, lin=None, ang=0.0, at=None):
    """sec 동안 20 Hz로 명령(lin이 None이면 발행 안 함)을 내고 spin. at: (시각, 함수)를 한 번 실행"""
    end = time.monotonic() + sec; nxt = 0; done = False
    while time.monotonic() < end:
        now = time.monotonic()
        if at and not done and now >= at[0]:
            at[1](); done = True
        if lin is not None and now >= nxt:
            t = Twist(); t.linear.x = lin; t.angular.z = ang; pub.publish(t); LASTPUB[0]=time.monotonic(); nxt = now + 0.05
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


assert cli.wait_for_service(timeout_sec=3)
run(1.0)
valid=[]; tries=0
while len(valid)<3 and tries<12:
    tries+=1
    tA=time.monotonic(); run(2.5, lin=0.1)
    tS=LASTPUB[0]
    steady=[l for t,l,a in cmd if tA+0.3<=t<=tS]
    ok=bool(steady) and min(steady)>=0.0999
    run(1.5)
    z=first_zero_after(tS+0.001)
    if ok:
        valid.append(z); print("시도 %d: 명령 유지 정상(0.1 m/s 계속), 마지막 명령 후 /cmd_vel=0까지 %.3f초, 모드 %s" % (tries, z, modes_in(tS, time.monotonic())))
    else:
        print("시도 %d: 무효(명령 중 0이 섞임: 라이다 끊김으로 전진 차단 추정), 건너뜀" % tries)
    run(1.5)
if valid: print("\n유효 %d회: 최소 %.3f / 평균 %.3f / 최대 %.3f 초" % (len(valid), min(valid), sum(valid)/len(valid), max(valid)))
rclpy.shutdown()
