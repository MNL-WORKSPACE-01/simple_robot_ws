#!/usr/bin/env python3
"""
collision_monitor (TwistStamped) → ESP32 (Twist) 변환 릴레이
/cmd_vel_stamped → /cmd_vel
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped


class TwistConverter(Node):
    def __init__(self):
        super().__init__('twist_converter')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(
            TwistStamped, '/cmd_vel_stamped', self._cb, 10)

    def _cb(self, msg: TwistStamped):
        out = Twist()
        out.linear = msg.twist.linear
        out.angular = msg.twist.angular
        self.pub.publish(out)


def main():
    rclpy.init()
    node = TwistConverter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
