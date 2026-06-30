#!/usr/bin/env python3

import copy
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class GoalPoseRelay(Node):
    def __init__(self):
        super().__init__('goal_pose_relay')
        self._client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(PoseStamped, '/move_base_simple/goal', self._on_goal, qos)
        self._active_goal_handle = None
        self.get_logger().info('Relaying /move_base_simple/goal to /navigate_to_pose action.')

    def _on_goal(self, msg):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = copy.deepcopy(msg)
        if not goal_msg.pose.header.frame_id:
            goal_msg.pose.header.frame_id = 'map'
        # Use "now" so Nav2 does not reject old/stale transient-local Foxglove goals.
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        if not self._client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warning('/navigate_to_pose action server is not available yet.')
            return

        if self._active_goal_handle is not None:
            self.get_logger().info('Canceling previous navigation goal before sending a new one.')
            self._active_goal_handle.cancel_goal_async()

        self.get_logger().info(
            'Sending navigation goal: '
            f'x={goal_msg.pose.pose.position.x:.3f}, '
            f'y={goal_msg.pose.pose.position.y:.3f}'
        )
        future = self._client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning('Navigation goal was rejected.')
            return
        self._active_goal_handle = goal_handle
        self.get_logger().info('Navigation goal accepted.')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        result = future.result()
        self._active_goal_handle = None
        self.get_logger().info(f'Navigation goal finished with status={result.status}.')


def main():
    rclpy.init()
    node = GoalPoseRelay()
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
