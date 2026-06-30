#!/usr/bin/env python3

import copy
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class InitialPoseRelay(Node):
    def __init__(self):
        super().__init__('initialpose_relay')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose_amcl', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._relay, 10)
        self.get_logger().info('Relaying /initialpose to /initialpose_amcl with stamp=0 for AMCL.')

    def _relay(self, msg):
        relayed = copy.deepcopy(msg)
        relayed.header.stamp.sec = 0
        relayed.header.stamp.nanosec = 0
        if not relayed.header.frame_id:
            relayed.header.frame_id = 'map'
        self.pub.publish(relayed)
        self.get_logger().info(
            'Relayed initial pose to AMCL: '
            f'x={relayed.pose.pose.position.x:.3f}, '
            f'y={relayed.pose.pose.position.y:.3f}'
        )


def main():
    rclpy.init()
    node = InitialPoseRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
