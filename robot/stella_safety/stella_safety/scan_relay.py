"""`/scan`(BEST_EFFORT)을 `/scan_reliable`(RELIABLE)로 그대로 다시 발행하는 노드.

Foxy의 rosbridge(1.1.2)는 토픽을 RELIABLE로 구독해서 라이다(ydlidar)가 BEST_EFFORT로 내는
`/scan`과 QoS가 맞지 않아 받지 못한다(12/15 실측). 서버(파이1)는 이 노드가 내는
`/scan_reliable`을 rosbridge로 받는다. 메시지 내용은 바꾸지 않는다(타임스탬프·frame 그대로).
안전 노드(safety_node)는 원본 `/scan`을 그대로 구독하므로 이 노드와 무관하다.

  구독  /scan           sensor_msgs/LaserScan  (BEST_EFFORT, 라이다)
  발행  /scan_reliable  sensor_msgs/LaserScan  (RELIABLE, depth 1)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan


class ScanRelay(Node):
    def __init__(self):
        super().__init__('stella_scan_relay')
        out_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1)
        self._pub = self.create_publisher(LaserScan, '/scan_reliable', out_qos)
        self.create_subscription(LaserScan, '/scan', self._pub.publish, qos_profile_sensor_data)
        self.get_logger().info('scan_relay 시작: /scan(BEST_EFFORT) -> /scan_reliable(RELIABLE)')


def main(args=None):
    rclpy.init(args=args)
    node = ScanRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
