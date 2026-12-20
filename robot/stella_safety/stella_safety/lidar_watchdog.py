"""`/scan`이 오래 끊기면 라이다 노드만 다시 켜는 감시 노드.

판단은 `watchdog_core.py`가 하고, 이 노드는 `/scan`을 받아 시각을 넘기고 결과대로 조치만 한다.
  - restart: `ydlidar_node`만 끄고 같은 설정으로 다시 켠 뒤 lifecycle `configure`, `activate`를 보낸다.
    모터·AHRS·안전 노드는 건드리지 않는다.
  - usb_reset: `usbreset`으로 라이다의 USB 변환 칩을 리셋한 뒤 restart. 권한이 있을 때만(기본 꺼짐).

한계(12/20 실측): 라이다 본체가 응답하지 않는 상태(`health code ffffffff`)에서는 노드를 다시 켜도
초기화에 실패한다. 이 감시는 그 경우를 풀지 못하고 기록만 남긴다. 부팅 때 라이다 노드가 초기화에 실패하고
종료한 경우처럼 다시 켜면 되는 경우를 덮는 보조 장치다. 새 토픽·메시지·서비스를 만들지 않는다.
"""

import os
import signal
import subprocess
import threading
import time
from typing import List

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from stella_safety.watchdog_core import (
    ACTION_NONE, ACTION_USB_RESET, LidarWatchdog, WatchdogParams,
)

CHECK_HZ = 1.0


def find_pids(exe_name: str, exclude: int) -> List[int]:
    """/proc을 직접 읽어 실행 파일 이름이 exe_name인 프로세스를 찾는다 (패턴 매칭으로 자기 자신을 잡지 않는다)."""
    pids = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit() or int(entry) == exclude:
            continue
        try:
            with open('/proc/%s/cmdline' % entry, 'rb') as fh:
                argv0 = fh.read().split(b'\0')[0].decode(errors='replace')
        except OSError:
            continue
        if os.path.basename(argv0) == exe_name:
            pids.append(int(entry))
    return pids


class LidarWatchdogNode(Node):
    def __init__(self):
        super().__init__('stella_lidar_watchdog')
        d = WatchdogParams()
        self.declare_parameter('no_scan_s', d.no_scan_s)
        self.declare_parameter('grace_s', d.grace_s)
        self.declare_parameter('retry_wait_s', d.retry_wait_s)
        self.declare_parameter('backoff_max_s', d.backoff_max_s)
        self.declare_parameter('usb_reset_after', d.usb_reset_after)
        self.declare_parameter('usb_reset', False)           # USB 리셋 권한이 있을 때만 켠다
        self.declare_parameter('usb_id', '10c4:ea60')         # CP210x (라이다 USB 변환 칩)
        self.declare_parameter('lidar_package', 'ydlidar')
        self.declare_parameter('lidar_exe', 'ydlidar_node')
        self.declare_parameter('lidar_node', '/ydlidar_node')
        self.declare_parameter('lidar_log', os.path.expanduser('~/logs/lidar_node.log'))
        get = self.get_parameter
        self._params = WatchdogParams(
            no_scan_s=get('no_scan_s').value, grace_s=get('grace_s').value,
            retry_wait_s=get('retry_wait_s').value, backoff_max_s=get('backoff_max_s').value,
            usb_reset_after=get('usb_reset_after').value,
            usb_reset_allowed=get('usb_reset').value)
        self._core = LidarWatchdog(self._params, time.monotonic())
        self._busy = False
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_timer(1.0 / CHECK_HZ, self._tick)
        self.get_logger().info(
            'lidar_watchdog 시작: %.0f초 넘게 /scan이 없으면 라이다 노드를 다시 켠다 '
            '(시작 대기 %.0f초, 재시도 %.0f초부터 두 배씩 최대 %.0f초, USB 리셋 %s)'
            % (self._params.no_scan_s, self._params.grace_s, self._params.retry_wait_s,
               self._params.backoff_max_s, '사용' if self._params.usb_reset_allowed else '안 씀'))

    def _on_scan(self, _msg):
        if self._core.on_scan(time.monotonic()):
            self.get_logger().info('/scan 이 조치 뒤 돌아옴')

    def _tick(self):
        if self._busy:
            return
        action = self._core.step(time.monotonic())
        if action == ACTION_NONE:
            return
        self.get_logger().warn(
            '/scan 이 %.1f초째 없음: %s 시도 (실패 %d회째)'
            % (self._core.silent_s(time.monotonic()), action, self._core.failed))
        self._busy = True
        threading.Thread(target=self._act, args=(action,), daemon=True).start()

    # ---- 조치 ----------------------------------------------------------

    def _act(self, action: str):
        try:
            if action == ACTION_USB_RESET:
                self._usb_reset()
            self._restart_lidar()
        except Exception as exc:                      # 감시가 죽지 않게 한다
            self.get_logger().error('조치 중 오류: %r' % (exc,))
        finally:
            self._busy = False

    def _usb_reset(self):
        usb_id = self.get_parameter('usb_id').value
        r = subprocess.run(['usbreset', usb_id], capture_output=True, text=True, timeout=15)
        self.get_logger().warn('usbreset %s: 종료코드 %d %s' % (usb_id, r.returncode, (r.stdout + r.stderr).strip()[:120]))
        time.sleep(3.0)

    def _restart_lidar(self):
        exe = self.get_parameter('lidar_exe').value
        node = self.get_parameter('lidar_node').value
        pkg = self.get_parameter('lidar_package').value
        old = find_pids(exe, os.getpid())
        for pid in old:
            os.kill(pid, signal.SIGTERM)
        for _ in range(30):                              # 최대 3초 기다린다
            if not find_pids(exe, os.getpid()):
                break
            time.sleep(0.1)
        for pid in find_pids(exe, os.getpid()):
            os.kill(pid, signal.SIGKILL)
        self.get_logger().info('라이다 노드 종료(%s)' % (old or '없었음'))

        exe_path = os.path.join(get_package_prefix(pkg), 'lib', pkg, exe)
        params = os.path.join(get_package_share_directory(pkg), 'params', 'ydlidar.yaml')
        log_path = self.get_parameter('lidar_log').value
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        with open(log_path, 'ab') as log:
            subprocess.Popen(
                [exe_path, '--ros-args', '-r', '__node:=%s' % node.lstrip('/'), '-r', '__ns:=/',
                 '--params-file', params],
                stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
        time.sleep(4.0)
        if not find_pids(exe, os.getpid()):
            self.get_logger().error('라이다 노드가 시작 직후 종료됨(초기화 실패). 로그: %s' % log_path)
            return
        for transition in ('configure', 'activate'):
            r = subprocess.run(['ros2', 'lifecycle', 'set', node, transition],
                               capture_output=True, text=True, timeout=20)
            self.get_logger().info('lifecycle %s: %s' % (transition, (r.stdout + r.stderr).strip()[-80:]))
            time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = LidarWatchdogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
