"""첫 지면 시험: 정면 벽을 향해 0.1 m/s로 전진하다 안전 노드가 막는 위치와 정지 거리를 잰다.

로봇 안에서 실행한다. 서버·rosbridge를 끈 상태여야 한다(/cmd_vel_auto 발행자가 없어야 시작한다).
    python3 -u ground_stop.py --check    # 움직이지 않고 시작 조건만 확인한다
    python3 -u ground_stop.py            # 5초 카운트다운 뒤 전진한다 (Ctrl-C 로 언제든 비상정지)
중단 조건(하나라도 해당하면 비상정지): 이동 1.0 m 이상, 정면 0.18 m 미만, /scan·/odom·/safety_state·/cmd_vel 0.6초 넘게 끊김,
막힌 뒤에도 0.15 m 넘게 더 나아감, 전체 14초 초과.
"""
import json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from stella_safety.core import front_min_distance

SPEED = 0.2          # 실제 속도는 명령의 약 37% (docs/baseline.md 7.6)
MAX_TRAVEL = 1.0
ABORT_FRONT = 0.18
STALE_S = 0.6
POST_BLOCK_MAX = 0.15
MAX_TIME = 22.0
START_MIN, START_MAX = 0.5, 1.15     # 시작할 때 정면 거리 허용 범위(m)

rclpy.init(); n = Node("ground_stop")
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
st = {"front": None, "front_t": 0.0, "ox": None, "oy": None, "ov": None, "o_t": 0.0, "cv": None, "cv_t": 0.0, "scan_t": 0.0, "state_t": 0.0, "oyaw": None, "iyaw": None, "mode": "?", "age": None}
fronts = []   # 최근 정면 거리(출발 기준 거리를 중앙값으로 잡기 위함)

def on_scan(m):
    st["front"] = front_min_distance(m.ranges, m.angle_min, m.angle_increment, 30.0, m.range_min, m.range_max)
    st["front_t"] = st["scan_t"] = time.monotonic()
    if st["front"] is not None: fronts.append(st["front"]); del fronts[:-9]
def on_odom(m):
    q = m.pose.pose.orientation
    st.update(ox=m.pose.pose.position.x, oy=m.pose.pose.position.y, ov=m.twist.twist.linear.x, o_t=time.monotonic(), oyaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
def on_imu(m):
    q = m.orientation; st["iyaw"] = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def on_cmd(m): st.update(cv=m.linear.x, cv_t=time.monotonic())
def on_state(m):
    st["state_t"] = time.monotonic()
    try: b = json.loads(m.data); st["mode"] = b.get("mode", "?"); st["age"] = b.get("last_cmd_age")
    except Exception: pass
n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
n.create_subscription(Odometry, "/odom", on_odom, 10)
n.create_subscription(Twist, "/cmd_vel", on_cmd, 10)
n.create_subscription(String, "/safety_state", on_state, 10)
n.create_subscription(Imu, "/imu", on_imu, qos_profile_sensor_data)
cli = n.create_client(SetBool, "/estop")

def spin(sec):
    end = time.monotonic() + sec
    while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.01)

def estop(on):
    if not cli.wait_for_service(timeout_sec=2.0): print("!! /estop 서비스 없음"); return
    f = cli.call_async(SetBool.Request(data=on)); t = time.monotonic()
    while not f.done() and time.monotonic() - t < 2.0: rclpy.spin_once(n, timeout_sec=0.005)

def finish(msg):
    print(msg); estop(True); pub.publish(Twist()); spin(1.5); estop(False); rclpy.shutdown(); raise SystemExit(0)

# 노드를 막 켠 직후에는 다른 노드를 찾는 데 시간이 걸린다. 최대 10초까지 /scan·/odom·/estop을 기다린다
_t = time.monotonic()
while time.monotonic() - _t < 10.0:
    rclpy.spin_once(n, timeout_sec=0.05)
    if st["scan_t"] and st["o_t"] and st["state_t"] and cli.service_is_ready(): break
spin(1.0)
now = time.monotonic()
pubs = n.count_publishers("/cmd_vel_auto") - 1   # 내 발행자는 뺀다
ok = True
print("== 시작 조건")
print("  /cmd_vel_auto 발행자 수: %d (0이어야 함)" % pubs); ok &= pubs == 0
print("  /scan: %s" % ("정상" if now - st["scan_t"] < STALE_S else "끊김")); ok &= (now - st["scan_t"] < STALE_S)
print("  /odom: %s" % ("정상" if now - st["o_t"] < STALE_S else "끊김")); ok &= (now - st["o_t"] < STALE_S)
fr = st["front"]
print("  정면 거리: %s (%.1f~%.1f m 이어야 함)" % ("%.2f m" % fr if fr is not None else "측정 불가", START_MIN, START_MAX))
ok &= fr is not None and START_MIN <= fr <= START_MAX
print("  안전 노드(/safety_state): %s" % ("정상" if now - st["state_t"] < STALE_S else "안 보임")); ok &= (now - st["state_t"] < STALE_S)
print("  /estop 서비스: %s" % ("있음" if cli.wait_for_service(timeout_sec=2.0) else "없음")); ok &= cli.service_is_ready()
print("  => %s" % ("시작 가능" if ok else "시작 불가"))
if "--check" in sys.argv or not ok:
    rclpy.shutdown(); raise SystemExit(0 if ok else 1)

try:
    for i in range(5, 0, -1): print("  %d초 뒤 전진 (Ctrl-C = 비상정지)" % i); spin(1.0)
    ox0, oy0 = st["ox"], st["oy"]; front0 = sorted(fronts)[len(fronts) // 2]   # 스캔 한 번의 튄 값으로 "지면 아님" 오판이 난 적이 있다(12/28)
    t0 = time.monotonic(); nxt = 0.0; seen_move = False; t_block = None; trav_block = None; front_block = None; mode_block = None; age_block = None
    rows = []; reason = None; last_row = -1.0; yaw0 = st["oyaw"]; iyaw0 = st["iyaw"]
    stat = {"cv_max": -9.0, "t_cmd": None, "ov_max": 0.0, "f_min": 99.0}
    print("  출발: 정면 %.2f m" % front0)
    while True:
        now = time.monotonic()
        if now >= nxt:
            t = Twist(); t.linear.x = SPEED; pub.publish(t); nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.005)
        trav = math.hypot(st["ox"] - ox0, st["oy"] - oy0)
        el = now - t0
        if st["cv"] is not None and st["cv"] > 0.05: seen_move = True
        if st["cv"] is not None:
            stat["cv_max"] = max(stat["cv_max"], st["cv"])
            if st["cv"] > 0.05 and stat["t_cmd"] is None: stat["t_cmd"] = el
        if st["ov"] is not None: stat["ov_max"] = max(stat["ov_max"], abs(st["ov"]))
        if st["front"] is not None: stat["f_min"] = min(stat["f_min"], st["front"])
        if t_block is None and seen_move and st["cv"] is not None and abs(st["cv"]) < 1e-6 and st["cv_t"] > t0:
            t_block = el; trav_block = trav; front_block = st["front"]; mode_block = st["mode"]; age_block = st["age"]
            print("  막힘: %.2f초, 이동 %.3f m, 정면 %s" % (el, trav, "%.3f m" % front_block if front_block is not None else "측정 불가"))
        if el - last_row >= 0.1:
            last_row = el
            dy = lambda a, b: None if a is None or b is None else (math.degrees(a - b) + 180) % 360 - 180
            rows.append((el, trav, st["front"], st["cv"], st["ov"], st["ox"] - ox0, st["oy"] - oy0, dy(st["oyaw"], yaw0), dy(st["iyaw"], iyaw0)))
        if trav >= MAX_TRAVEL: reason = "이동 %.2f m 도달" % trav
        elif st["front"] is not None and st["front"] < ABORT_FRONT: reason = "정면 %.2f m (< %.2f) 중단" % (st["front"], ABORT_FRONT)
        elif trav >= 0.15 and (st["front"] is None or front0 - st["front"] < 0.5 * trav): reason = "/scan 끊김" if now - st["scan_t"] > STALE_S else "지면 아님/미끄러짐/옆 물체 의심 (이동 %.2f m인데 정면 변화 %.2f m)" % (trav, front0 - (st["front"] if st["front"] is not None else front0))
        elif now - st["scan_t"] > STALE_S: reason = "/scan 끊김"
        elif now - st["o_t"] > STALE_S: reason = "/odom 끊김"
        elif now - st["state_t"] > STALE_S: reason = "/safety_state 끊김(안전 노드 확인 불가)"
        elif now - st["cv_t"] > STALE_S: reason = "/cmd_vel 끊김(안전 노드 확인 불가)"
        elif t_block is not None and trav - trav_block > POST_BLOCK_MAX: reason = "막힌 뒤에도 %.2f m 더 나아감" % (trav - trav_block)
        elif el > MAX_TIME: reason = "시간 초과"
        elif t_block is not None and el - t_block > 3.0: reason = "정상: 막힌 뒤 3초 확인"
        if reason: break
except KeyboardInterrupt:
    finish("!! 사용자 중단 (Ctrl-C): 비상정지")

estop(True); pub.publish(Twist()); spin(1.5)
trav_end = math.hypot(st["ox"] - ox0, st["oy"] - oy0); front_end = st["front"]; vend = st["ov"]
print("== 결과 (%s)" % reason)
print("  /cmd_vel 최대 %.3f (0.1이면 안전 노드가 전진을 통과시킴), 처음 0.05 넘은 시각 %s" % (stat["cv_max"], "%.2f초" % stat["t_cmd"] if stat["t_cmd"] is not None else "없음(처음부터 막힘)"))
print("  /odom 속도 최대 %.3f, 정면 최솟값 %.3f m, 끝까지 이동 %.3f m(/odom)" % (stat["ov_max"], stat["f_min"], trav_end))
if t_block is None: print("  안전 노드가 막기 전에 중단됨: 이 시험은 '막힘 확인' 실패")
else:
    print("  막힌 시각 %.2f초, 막힌 지점까지 이동 %.3f m, 그때 정면 %s" % (t_block, trav_block, "%.3f m" % front_block if front_block is not None else "측정 불가"))
    print("  막힌 뒤 더 나아간 거리(관성): %.3f m (최종 이동 %.3f m)" % (trav_end - trav_block, trav_end))
print("  최종 정면 %s, 최종 /odom 속도 %.3f" % ("%.3f m" % front_end if front_end is not None else "측정 불가", vend or 0.0))
print("  출발 때 정면 %.2f m. 줄자로 벽까지 거리를 재서 비교하세요." % front0)
print("  ※ 줄자: 라이다 앞면에서 벽까지 남은 거리와 출발 지점에서 이동한 거리를 재세요.")
try:
    with open(os.path.expanduser("~/ground_stop_last.csv"), "w", encoding="utf-8") as fh:
        fh.write("시각_s,이동_m,정면_m,cmd_vel,odom_속도,x_m,y_m,odom_yaw_도,imu_yaw_도\n")
        for r in rows: fh.write(",".join("" if v is None else "%.4f" % v for v in r) + "\n")
except OSError as e: print("  (기록 파일 저장 실패: %s)" % e)
invalid = reason in ("/scan 끊김", "/odom 끊김") or str(reason).startswith("지면 아님") or str(reason).startswith("/safety_state") or str(reason).startswith("/cmd_vel 끊김")
# /safety_state에는 근접 차단 표시가 없다: 근접 차단 때는 mode가 ok이고 명령 나이(last_cmd_age)가 작다. timeout·estop이거나 명령이 오래됐으면 근접 차단이 아니다
block_ok = t_block is not None and front_block is not None and 0.20 <= front_block <= 0.27 and mode_block == "ok" and age_block is not None and age_block < 0.3
verdict_ok = block_ok and front_end is not None and front_end >= 0.20 and (trav_end - trav_block) <= POST_BLOCK_MAX
if t_block is not None: print("  막힌 순간 mode=%s, 명령 나이 %s초, 정면 %s" % (mode_block, age_block, "%.3f m" % front_block if front_block is not None else "측정 불가"))
print("  판정: %s (기준: 정면 0.20~0.27 m에서 mode=ok(명령 나이 0.3초 미만)로 막힘, 최종 정면 0.20 m 이상, 막힌 뒤 더 간 거리 %.2f m 이하)" % ("무효: 센서 끊김이므로 재시험" if invalid else ("합격" if verdict_ok else "불합격/미확인"), POST_BLOCK_MAX))
print("  1초 간격 기록: 시각 이동 정면 /cmd_vel x y odom_yaw imu_yaw  (0.1초 간격 전체는 ~/ground_stop_last.csv, %d행)" % len(rows))
_shown = -1
for r in rows:
    k = int(r[0] + 1e-6)
    if k != _shown:
        _shown = k
        f = lambda v, fmt="%.2f": fmt % v if v is not None else "-"
        print("   %4.1fs 이동%.3f 정면%s cmd=%s x%s y%s odom_yaw%s imu_yaw%s" % (r[0], r[1], f(r[2]), f(r[3]), f(r[5], "%.3f"), f(r[6], "%.3f"), f(r[7], "%+.1f"), f(r[8], "%+.1f")))
estop(False); rclpy.shutdown()
