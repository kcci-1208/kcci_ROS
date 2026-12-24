"""이동 중 비상정지 시험. 로봇 안에서, 바퀴를 띄운 상태, 서버·rosbridge를 끈 상태에서 실행한다.

/cmd_vel_auto 로 0.1 m/s를 내 바퀴가 돌게 한 뒤 /estop 을 발동해서
  - 서비스 응답까지, /cmd_vel 이 0이 되기까지, /odom 속도 값(명령 되돌림, 바퀴 속도 아님)이 0이 되기까지 걸린 시간을 잰다.
  - 발동 중에도 0.1 m/s를 계속 보내서 입력이 무시되는지(/cmd_vel 최댓값)를 본다.
5번 반복하고 마지막에 요약한다. 전방이 막혀 있거나 /scan이 끊겨 있으면(/cmd_vel 이 0.1이 안 됨) 그 시도는 무효로 센다.
"""
import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool

TRIALS = 5
SPEED = 0.1

rclpy.init(); n = Node("bench_estop_moving")
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
cmd = {"v": None, "t": 0.0}; odom = {"v": None, "t": 0.0}
def on_cmd(m): cmd.update(v=m.linear.x, t=time.monotonic())
def on_odom(m): odom.update(v=m.twist.twist.linear.x, t=time.monotonic())
n.create_subscription(Twist, "/cmd_vel", on_cmd, 10)
n.create_subscription(Odometry, "/odom", on_odom, 10)
cli = n.create_client(SetBool, "/estop")
if not cli.wait_for_service(timeout_sec=5.0):
    raise SystemExit("/estop 서비스가 없다")

def spin(sec, publish=None):
    end = time.monotonic() + sec; nxt = 0.0
    while time.monotonic() < end:
        now = time.monotonic()
        if publish is not None and now >= nxt:
            t = Twist(); t.linear.x = publish; pub.publish(t); nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.01)

def call_estop(on):
    fut = cli.call_async(SetBool.Request(data=on)); t_send = time.monotonic()
    while not fut.done(): rclpy.spin_once(n, timeout_sec=0.005)
    return time.monotonic() - t_send, fut.result()

rows = []
for i in range(1, TRIALS + 1):
    call_estop(False); spin(1.0)                                   # 해제하고 잠시 기다린다
    t_start = time.monotonic(); reached = None
    while time.monotonic() - t_start < 4.0:                        # 바퀴가 돌 때까지 (최대 4초)
        spin(0.05, publish=SPEED)
        if odom["v"] is not None and odom["v"] >= 0.08 and cmd["v"] is not None and cmd["v"] >= 0.09:
            reached = time.monotonic() - t_start; break
    if reached is None:
        print("시도 %d: 무효 (바퀴가 안 돎: /cmd_vel=%s /odom=%s)" % (i, cmd["v"], odom["v"])); spin(0.2); continue
    spin(1.5, publish=SPEED)                                       # 일정 속도로 돌게 둔다
    v_before = odom["v"]; t0 = time.monotonic()
    resp_s, res = call_estop(True)                                 # 비상정지 발동
    t_cmd = t_odom = None; max_cmd = 0.0; max_odom_after = 0.0
    end = t0 + 3.0; nxt = 0.0
    while time.monotonic() < end:
        now = time.monotonic()
        if now >= nxt:
            t = Twist(); t.linear.x = SPEED; pub.publish(t); nxt = now + 0.05   # 발동 중에도 계속 보낸다
        rclpy.spin_once(n, timeout_sec=0.005)
        if t_cmd is None and cmd["v"] is not None and cmd["t"] >= t0 and abs(cmd["v"]) < 1e-6:
            t_cmd = cmd["t"] - t0
        if t_cmd is not None:
            max_cmd = max(max_cmd, abs(cmd["v"] or 0.0))
        if t_odom is None and odom["t"] >= t0 and odom["v"] is not None and abs(odom["v"]) < 0.01:
            t_odom = odom["t"] - t0
    print("시도 %d: 돌기 시작 %.2fs, 발동 전 /odom %.3f, 서비스 응답 %.3fs(%s), /cmd_vel 0까지 %s, /odom 0까지 %s, 발동 중 /cmd_vel 최대 %.3f"
          % (i, reached, v_before, resp_s, "ok" if res.success else "실패",
             "%.3fs" % t_cmd if t_cmd is not None else "못함", "%.3fs" % t_odom if t_odom is not None else "못함", max_cmd))
    rows.append((resp_s, t_cmd, t_odom, max_cmd))
    spin(0.2)
call_estop(False); pub.publish(Twist()); spin(0.3)
ok = [r for r in rows if r[1] is not None and r[2] is not None]
def stat(idx, name):
    v = [r[idx] for r in ok]
    if v: print("%s: 최소 %.3f / 평균 %.3f / 최대 %.3f 초 (%d회)" % (name, min(v), sum(v)/len(v), max(v), len(v)))
print("== 요약 (유효 %d / %d회)" % (len(ok), TRIALS))
stat(0, "서비스 응답"); stat(1, "/cmd_vel 0까지"); stat(2, "/odom 속도 값(명령 되돌림) 0까지")
if ok: print("발동 중 /cmd_vel 최대: %.3f (0이어야 함)" % max(r[3] for r in ok))
rclpy.shutdown()
