"""stella_safety ROS2 노드 (Humble·Foxy, Python 3.8 이상).

`/cmd_vel` 을 발행하는 유일한 노드다. 판단 로직은 core.py 에 있고 이 파일은 메시지를
넘기고 결과를 발행할 뿐이다. 토픽·서비스 이름과 형식은 docs/interfaces.md 규약 A를 따른다.

  구독  /cmd_vel_auto  geometry_msgs/Twist   서버 → 로봇 (정지 중에도 0을 계속 보냄)
        /scan          sensor_msgs/LaserScan 전방 근접 정지·/scan 끊김 감지에 사용
  서비스 /estop        std_srvs/SetBool      true 발동, false 해제
  발행  /cmd_vel       geometry_msgs/Twist   20 Hz, 정지 중에도 0을 계속 발행
        /safety_state  std_msgs/String(JSON) 10 Hz  {"mode","v","w","last_cmd_age"}
"""

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

from stella_safety.core import Params, SafetyCore, front_min_distance

CONTROL_HZ = 20.0   # /cmd_vel 발행 주기. 0 속도도 이 주기로 계속 내보낸다
STATE_HZ = 10.0     # /safety_state 발행 주기 (규약 A)


class SafetyNode(Node):
    def __init__(self):
        super().__init__('stella_safety')

        defaults = Params()
        self.declare_parameter('timeout_s', defaults.timeout_s)
        self.declare_parameter('max_linear', defaults.max_linear)
        self.declare_parameter('max_angular', defaults.max_angular)
        self.declare_parameter('proximity_enabled', defaults.proximity_enabled)
        self.declare_parameter('front_stop_m', defaults.front_stop_m)
        self.declare_parameter('front_half_angle_deg', defaults.front_half_angle_deg)
        self.declare_parameter('scan_timeout_s', defaults.scan_timeout_s)
        self.declare_parameter('near_hold_s', defaults.near_hold_s)

        self._core = SafetyCore(self._read_params())
        self._last_out = None
        self._last_blocked_log = 0.0
        self._scan_was_stale = None   # 직전 제어 주기에 /scan 이 끊겨 있었는지 (처음엔 모름)

        self._pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self._pub_state = self.create_publisher(String, '/safety_state', 10)
        self.create_subscription(Twist, '/cmd_vel_auto', self._on_cmd, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_service(SetBool, '/estop', self._on_estop)

        self.create_timer(1.0 / CONTROL_HZ, self._control)
        self.create_timer(1.0 / STATE_HZ, self._publish_state)
        self.get_logger().info(
            'stella_safety 시작: timeout=%.2fs max_linear=%.2f max_angular=%.2f '
            'proximity=%s front_stop=%.2fm scan_timeout=%.1fs near_hold=%.1fs'
            % (self._core.params.timeout_s, self._core.params.max_linear,
               self._core.params.max_angular, self._core.params.proximity_enabled,
               self._core.params.front_stop_m, self._core.params.scan_timeout_s,
               self._core.params.near_hold_s))

    # ---- 파라미터 -------------------------------------------------------

    def _read_params(self) -> Params:
        get = self.get_parameter
        return Params(
            timeout_s=get('timeout_s').value,
            max_linear=get('max_linear').value,
            max_angular=get('max_angular').value,
            proximity_enabled=get('proximity_enabled').value,
            front_stop_m=get('front_stop_m').value,
            front_half_angle_deg=get('front_half_angle_deg').value,
            scan_timeout_s=get('scan_timeout_s').value,
            near_hold_s=get('near_hold_s').value,
        )

    @staticmethod
    def _now() -> float:
        # 벽시계(NTP 보정)가 아닌 단조 시계. 시계가 뒤로 가도 타임아웃이 깨지지 않게 한다.
        return time.monotonic()

    # ---- 입력 ----------------------------------------------------------

    def _on_cmd(self, msg: Twist):
        if not self._core.on_cmd(msg.linear.x, msg.angular.z, self._now()):
            self.get_logger().warn('유효하지 않은 /cmd_vel_auto 를 무시함 (nan/inf)',
                                   throttle_duration_sec=2.0)

    def _on_scan(self, msg: LaserScan):
        front = front_min_distance(
            msg.ranges, msg.angle_min, msg.angle_increment,
            self._core.params.front_half_angle_deg, msg.range_min, msg.range_max)
        now = self._now()
        age = self._core.scan_age(now)
        if age is not None and age > self._core.params.scan_timeout_s:
            # 끊겼던 /scan 이 돌아왔다. 끊긴 시간을 남겨 라이다 끊김을 나중에 셀 수 있게 한다.
            self.get_logger().info('/scan 복구: %.1f초 끊겼다가 다시 들어옴 (전진 차단 해제)' % age)
        self._core.on_scan(front, now)

    def _on_estop(self, request: SetBool.Request, response: SetBool.Response):
        self._core.set_estop(request.data)
        # 서비스 응답 전에 0을 한 번 내보내 다음 제어 주기를 기다리지 않는다
        self._control()
        self._publish_state()
        response.success = True
        response.message = '비상정지 발동' if request.data else '비상정지 해제'
        self.get_logger().warn(response.message)
        return response

    # ---- 출력 ----------------------------------------------------------

    def _control(self):
        now = self._now()
        stale = self._core.scan_stale(now)
        if stale and self._scan_was_stale is not True:
            age = self._core.scan_age(now)
            if age is None:
                self.get_logger().warn('/scan 을 아직 받지 못함: 전진을 막음 (라이다 확인)')
            else:
                self.get_logger().warn(
                    '/scan 이 %.1f초 넘게 들어오지 않음: 전진을 막음 (라이다 끊김, '
                    'docs/robot-troubleshooting.md 참고)' % age)
        self._scan_was_stale = stale
        out = self._core.step(now)
        self._last_out = out
        cmd = Twist()
        cmd.linear.x = out.v
        cmd.angular.z = out.w
        self._pub_cmd.publish(cmd)
        if out.blocked_forward:
            self.get_logger().warn('전진을 막음 (전방 가까움 또는 /scan 끊김)',
                                   throttle_duration_sec=2.0)

    def _publish_state(self):
        out = self._last_out or self._core.step(self._now())
        body = {
            'mode': out.mode,
            'v': round(out.v, 3),
            'w': round(out.w, 3),
            'last_cmd_age': None if out.last_cmd_age is None else round(out.last_cmd_age, 3),
        }
        self._pub_state.publish(String(data=json.dumps(body)))


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 종료할 때도 마지막으로 0을 내보내 바퀴가 마지막 속도로 도는 것을 막는다
        try:
            node._pub_cmd.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
