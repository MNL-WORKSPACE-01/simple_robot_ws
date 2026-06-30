#!/usr/bin/env python3
import math

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('camera_scan_direction_check')

    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    def cb(msg):
        vals = []
        for i, r in enumerate(msg.ranges):
            if math.isfinite(r):
                angle = msg.angle_min + i * msg.angle_increment
                vals.append((r, angle))

        if not vals:
            print('finite range 없음')
            return

        vals.sort(key=lambda x: x[0])
        print('\n가까운 depth scan 점:')
        for r, a in vals[:10]:
            deg = math.degrees(a)
            side = '왼쪽' if deg > 5 else '오른쪽' if deg < -5 else '정면'
            print(f'{side:>4}  angle={deg:+6.1f} deg  range={r:.3f} m')

    node.create_subscription(LaserScan, '/camera/scan', cb, qos)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
