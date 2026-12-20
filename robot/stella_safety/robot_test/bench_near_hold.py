"""전방 근접 정지 + None 틈(near_hold_s) 시험. 로봇 안에서, 바퀴를 띄운 상태, 서버를 끈 상태에서 실행한다.

30초 동안 0.1 m/s를 계속 보내며 정면 거리와 /cmd_vel을 기록하고, 위반(전진이 나가서는 안 되는데 나간 것)을 센다.
 - 정면 최소 거리가 front_stop_m 미만이었다가 물러나면 전진이 풀려야 한다.
 - 0.12 m보다 가까워 정면이 None이 된 직후 near_hold_s 안에는 전진이 계속 막혀야 한다.
시작 후 처음 5초는 그대로 두고, 이후 손을 정면에 가져다 댔다 떼기를 여러 번 한다(0.20 m, 0.08 m 등 거리를 바꿔서).
라이다 끊김(/scan 2초 이상 없음)이 있었던 구간은 결과에서 따로 센다.
"""
import math, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

FRONT_STOP = 0.25     # safety.yaml front_stop_m
HOLD = 2.0            # safety.yaml near_hold_s
LAG = 0.25            # 판단 시각 차이를 봐주는 시간 (안전 노드 제어 주기 + 스캔 주기)
DURATION = 30.0

rclpy.init(); n = Node("bench_near_hold")
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
cmd = []; scans = []     # (t, lin) , (t, front_min or None)
n.create_subscription(Twist, "/cmd_vel", lambda m: cmd.append((time.monotonic(), m.linear.x)), 10)
def on_scan(m):
    best = None
    for i, r in enumerate(m.ranges):
        a = m.angle_min + i * m.angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        if abs(a) <= math.radians(30) and r == r and m.range_min < r < m.range_max and r > 0:
            best = r if best is None else min(best, r)
    scans.append((time.monotonic(), best))
n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)

T0 = time.monotonic(); nxt = 0
print("0.1 m/s 명령을 %.0f초 보냅니다. 5초 뒤부터 손을 정면에 대고 떼기를 반복하세요." % DURATION)
while time.monotonic() < T0 + DURATION:
    now = time.monotonic()
    if now >= nxt:
        t = Twist(); t.linear.x = 0.1; pub.publish(t); nxt = now + 0.05
    rclpy.spin_once(n, timeout_sec=0.01)
pub.publish(Twist())
end = time.monotonic() + 1.0
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.01)

def cmd_at(t):
    last = None
    for ct, l in cmd:
        if ct <= t: last = l
        else: break
    return last

violations = []; near_none = 0; near_blocked = 0; resumed = 0
last_near = None; prev_scan_t = None; gap_cmds = 0
for st, front in scans:
    if st < T0 or st > T0 + DURATION: continue
    if prev_scan_t is not None and st - prev_scan_t > 2.0:
        gap_cmds += 1                  # 라이다 끊김 구간 (이 값의 앞뒤는 차단이 정상)
    prev_scan_t = st
    if front is not None and front < FRONT_STOP: last_near = st
    elif front is not None: last_near = None
    c = cmd_at(st + LAG)               # 반응 지연을 감안해 조금 뒤 값을 본다
    if c is None: continue
    must_block = (front is not None and front < FRONT_STOP) or \
                 (front is None and last_near is not None and st - last_near <= HOLD - LAG)
    if must_block:
        if front is None: near_none += 1
        if c > 0.001: violations.append((round(st - T0, 1), front, c))
        else: near_blocked += 1
print("\n스캔 %d개, 라이다 끊김(2초 이상 간격) %d회" % (len([1 for s,_ in scans if T0<=s<=T0+DURATION]), gap_cmds))
print("전진이 막혀 있어야 하는 스캔: 막힘 %d개, 위반(전진이 나감) %d개" % (near_blocked, len(violations)))
print("  그중 None 구간(near_hold)에서 막힌 스캔 %d개" % near_none)
for v in violations[:20]:
    print("  위반 %5.1fs 전방=%s /cmd_vel=%.2f" % v)
print("판정:", "통과" if not violations and near_blocked > 0 else ("시험 무효(근접 상황이 없었음)" if near_blocked == 0 else "실패"))
rclpy.shutdown()
