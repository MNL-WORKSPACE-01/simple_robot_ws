#!/usr/bin/env python3

import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformBroadcaster


class MapFrameSeed(Node):
    def __init__(self):
        super().__init__('map_frame_seed')
        self.initialpose_seen = False
        self.amcl_pose_seen = False
        self.br = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._initialpose_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_pose_cb, 10)
        self.timer = self.create_timer(0.1, self._publish_seed_tf)
        self.get_logger().info('Publishing temporary map -> odom identity TF until AMCL publishes a pose.')

    def _initialpose_cb(self, _msg):
        self.initialpose_seen = True
        self.get_logger().info('/initialpose received. Keeping seed TF until /amcl_pose is available.')

    def _amcl_pose_cb(self, _msg):
        self.amcl_pose_seen = True
        self.get_logger().info('/amcl_pose received. Stopping temporary map frame seed.')

    def _publish_seed_tf(self):
        if self.amcl_pose_seen:
            raise SystemExit

        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = 'odom'
        msg.transform.translation.x = 0.0
        msg.transform.translation.y = 0.0
        msg.transform.translation.z = 0.0
        msg.transform.rotation.x = 0.0
        msg.transform.rotation.y = 0.0
        msg.transform.rotation.z = 0.0
        msg.transform.rotation.w = 1.0
        self.br.sendTransform(msg)


def main():
    rclpy.init()
    node = MapFrameSeed()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
