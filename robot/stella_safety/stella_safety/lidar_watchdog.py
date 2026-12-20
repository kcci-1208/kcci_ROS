"""`/scan`이 오래 끊기면 라이다 노드만 다시 켜는 감시 노드.

판단은 `watchdog_core.py`가 하고, 이 노드는 `/scan`을 받아 시각을 넘기고 결과대로 조치만 한다.
  - restart: `ydlidar_node`만 끄고 같은 설정으로 다시 켠다(켜면 바로 스캔을 시작한다. 12/20 실측으로
    lifecycle 전환은 필요하지 않았다). 모터·AHRS·안전 노드는 건드리지 않는다.
  - power_cycle: 라이다가 꽂힌 USB 허브 포트의 전원을 `sudo -n uhubctl`로 껐다 켠 뒤 restart.
    노드 재시작이 한 번 실패한 뒤부터 쓴다. 비밀번호 없는 sudo 규칙이 없으면 실패를 기록하고 restart만 한다.

12/20 실측: 라이다 본체가 응답하지 않는 상태(`health code ffffffff`)에서는 노드를 다시 켜도 초기화에 실패했고,
포트 전원을 5초 껐다 켜자 풀렸다(수동 1회). 새 토픽·메시지·서비스를 만들지 않는다.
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
    ACTION_NONE, ACTION_POWER_CYCLE, LidarWatchdog, WatchdogParams,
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
        self.declare_parameter('power_cycle_after', d.power_cycle_after)
        self.declare_parameter('power_cycle', d.power_cycle_allowed)
        self.declare_parameter('hub', '1-1')                  # uhubctl -l: 라이다(CP210x)가 꽂힌 허브 (12/20 로봇 기준)
        self.declare_parameter('hub_port', '1')               # uhubctl -p: 그 허브의 포트
        self.declare_parameter('off_s', 5)                    # 전원을 끈 채로 두는 시간
        self.declare_parameter('lidar_package', 'ydlidar')
        self.declare_parameter('lidar_exe', 'ydlidar_node')
        self.declare_parameter('lidar_node', '/ydlidar_node')
        self.declare_parameter('lidar_log', os.path.expanduser('~/logs/lidar_node.log'))
        get = self.get_parameter
        self._params = WatchdogParams(
            no_scan_s=get('no_scan_s').value, grace_s=get('grace_s').value,
            retry_wait_s=get('retry_wait_s').value, backoff_max_s=get('backoff_max_s').value,
            power_cycle_after=get('power_cycle_after').value,
            power_cycle_allowed=get('power_cycle').value)
        self._core = LidarWatchdog(self._params, time.monotonic())
        self._busy = False
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_timer(1.0 / CHECK_HZ, self._tick)
        self.get_logger().info(
            'lidar_watchdog 시작: %.0f초 넘게 /scan이 없으면 라이다 노드를 다시 켠다 '
            '(시작 대기 %.0f초, 재시도 %.0f초부터 두 배씩 최대 %.0f초, 포트 전원 껐다 켜기 %s)'
            % (self._params.no_scan_s, self._params.grace_s, self._params.retry_wait_s,
               self._params.backoff_max_s, '사용' if self._params.power_cycle_allowed else '안 씀'))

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
            if action == ACTION_POWER_CYCLE:
                self._power_cycle()
            self._restart_lidar()
        except Exception as exc:                      # 감시가 죽지 않게 한다
            self.get_logger().error('조치 중 오류: %r' % (exc,))
        finally:
            self._busy = False

    def _power_cycle(self):
        hub = self.get_parameter('hub').value
        port = self.get_parameter('hub_port').value
        off_s = str(self.get_parameter('off_s').value)
        cmd = ['sudo', '-n', '/usr/sbin/uhubctl', '-l', hub, '-p', port, '-a', 'cycle', '-d', off_s]   # sudoers 규칙과 글자까지 같아야 한다
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=40)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error('포트 전원 껐다 켜기 실패: %r' % (exc,))
            return
        if r.returncode != 0:
            self.get_logger().error('포트 전원 껐다 켜기 실패(종료코드 %d): %s. 비밀번호 없는 sudo 규칙이 필요하다'
                                    % (r.returncode, (r.stderr or r.stdout).strip()[-100:]))
            return
        self.get_logger().warn('USB 포트 %s-%s 전원을 %s초 껐다 켰음' % (hub, port, off_s))
        time.sleep(4.0)                                  # 장치가 다시 잡힐 때까지 기다린다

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
        self.get_logger().info('라이다 노드를 다시 켬(PID %s). /scan 이 돌아오는지는 위 로그로 확인한다'
                               % (find_pids(exe, os.getpid()),))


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
