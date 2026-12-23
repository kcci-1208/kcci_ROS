"""DDS 그래프 감시(움직임 없음): 안전 노드가 그래프에서 사라지는 순간을 잡는다. 로봇 안에서 실행한다.

참가자 한 개를 계속 켜 두고 2초마다 /stella_safety 존재, 주요 토픽의 발행자·구독자 수, 최근 2초 수신 개수를 기록한다.
DURATION 초(기본 600) 동안 돌고, 뒤 절반(CHURN_AFTER 초부터)은 10초마다 짧은 rclpy 클라이언트를 띄워 본다(점검 때 하던 짓 재현).
처음 사라지면 그 순간의 상태를 ~/logs/dds_loss.log에 남기고, 60초 더 보며 스스로 돌아오는지 잰다. /cmd_vel_auto 로는 아무것도 보내지 않는다.
"""
import os, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 600.0
CHURN_AFTER = DURATION / 2
CMD = "--cmd" in sys.argv        # 켜면 /cmd_vel_auto 로 0.1 m/s를 20 Hz로 계속 보낸다(바퀴를 띄운 상태에서만)
TICK = 2.0
LOG = os.path.expanduser("~/logs/dds_loss.log")

rclpy.init(); n = Node("dds_watch")
c = {"scan": 0, "odom": 0, "cmd": 0, "state": 0}
n.create_subscription(LaserScan, "/scan", lambda m: c.__setitem__("scan", c["scan"] + 1), qos_profile_sensor_data)
n.create_subscription(Odometry, "/odom", lambda m: c.__setitem__("odom", c["odom"] + 1), qos_profile_sensor_data)
n.create_subscription(Twist, "/cmd_vel", lambda m: c.__setitem__("cmd", c["cmd"] + 1), 10)
n.create_subscription(String, "/safety_state", lambda m: c.__setitem__("state", c["state"] + 1), 10)

def sh(cmd):
    try: return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=8).stdout.strip()
    except Exception as e: return "(실패: %s)" % e

def spin(sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        now = time.monotonic()
        if pub is not None and now >= _next_cmd[0]:
            t = Twist(); t.linear.x = 0.1; pub.publish(t); _next_cmd[0] = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.01)

def snapshot(tag, el):
    with open(LOG, "a", encoding="utf-8") as f:
        f.write("==== %s (경과 %.0f초, %s) ====\n" % (tag, el, time.strftime("%H:%M:%S")))
        f.write("프로세스: " + sh("ps -eo pid,stat,pcpu,etimes,args | grep -E '[s]afety_nod[e]|[s]tella_md_nod[e]|[y]dlidar_nod[e]' | cut -c1-110") + "\n")
        f.write("부하: " + sh("uptime | sed 's/.*load/load/'") + "  /dev/shm fastrtps: " + sh("ls /dev/shm | grep -c fastrtps") + "\n")
        f.write("노드: " + str(sorted(n.get_node_names())) + "\n")
        f.write("안전 로그 끝: " + sh("tail -3 ~/logs/safety.log | cut -c1-150") + "\n")

open(LOG, "a").close()
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10) if CMD else None
_next_cmd = [0.0]
t0 = time.monotonic(); lost_at = None; recovered_at = None; zero_ticks = 0; ever_flow = False
losses = 0; last_churn = 0.0; churn_n = 0
print("시작: %.0f초 감시 (%.0f초부터 클라이언트 반복 실행)%s" % (DURATION, CHURN_AFTER, ", 0.1 m/s 명령 계속 보냄" if CMD else ""), flush=True)
while True:
    el = time.monotonic() - t0
    if el > DURATION and lost_at is None: break
    if lost_at is not None and (recovered_at is not None or el - lost_at > 60): break
    if el >= CHURN_AFTER and el - last_churn >= 10.0:
        subprocess.Popen(["python3", "/tmp/topicchk.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL); last_churn = el; churn_n += 1
    c.update(scan=0, odom=0, cmd=0, state=0); spin(TICK)
    names = n.get_node_names(); has = "stella_safety" in names
    pst = n.count_publishers("/safety_state"); sca = n.count_subscribers("/cmd_vel_auto"); pcm = n.count_publishers("/cmd_vel")
    if c["state"] > 0: ever_flow = True
    zero_ticks = zero_ticks + 1 if (ever_flow and c["state"] == 0) else 0
    gone = (not has) or zero_ticks >= 2
    print("%4.0fs 안전노드=%s /safety_state발행자=%d /cmd_vel_auto구독자=%d /cmd_vel발행자=%d | 2초수신 scan=%d odom=%d cmd_vel=%d state=%d%s"
          % (el, "있음" if has else "없음", pst, sca, pcm, c["scan"], c["odom"], c["cmd"], c["state"], " [클라이언트반복]" if el >= CHURN_AFTER else ""), flush=True)
    if gone and lost_at is None:
        lost_at = el; losses += 1
        print("!! 안전 노드가 사라짐 (경과 %.0f초, 클라이언트 반복 %d회 뒤). 상태를 기록하고 60초 더 본다" % (el, churn_n), flush=True)
        snapshot("사라짐", el)
    elif lost_at is not None and has and c["state"] > 0 and recovered_at is None:
        recovered_at = el; print("== 스스로 돌아옴: %.0f초 만에" % (el - lost_at), flush=True); snapshot("복구", el)
print("== 요약: 감시 %.0f초, 사라짐 %d회%s, 클라이언트 반복 %d회" % (time.monotonic() - t0, losses,
      (" (경과 %.0f초에 처음, %s)" % (lost_at, "스스로 복구 %.0f초 뒤" % (recovered_at - lost_at) if recovered_at else "60초 안에 복구 안 됨")) if lost_at is not None else "", churn_n), flush=True)
if pub is not None: pub.publish(Twist())
rclpy.shutdown()
