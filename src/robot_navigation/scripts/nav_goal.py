#!/usr/bin/env python3
"""
CLI 자율주행 툴
사용법:
  python3 nav_goal.py init x y yaw     # 초기 위치 설정
  python3 nav_goal.py goal x y yaw     # 목표 지점 전송
  python3 nav_goal.py cancel           # 주행 취소

예시:
  python3 nav_goal.py init 1.0 0.5 0.0
  python3 nav_goal.py goal 3.0 2.0 1.57
"""
import sys
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


class NavTool(Node):
    def __init__(self):
        super().__init__('nav_goal_tool')
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self._action  = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._goal_handle = None

    def set_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        _, _, qz, qw = yaw_to_quaternion(yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0]  = 0.25   # x ±0.5m
        cov[7]  = 0.25   # y ±0.5m
        cov[35] = 0.07   # yaw ±0.26rad
        msg.pose.covariance = cov
        time.sleep(0.5)
        self.init_pub.publish(msg)
        self.get_logger().info(f'초기 위치 설정: x={x}, y={y}, yaw={yaw:.2f}rad')

    def send_goal(self, x, y, yaw):
        if not self._action.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/navigate_to_pose 액션 서버 미응답 — Nav2 실행 여부 확인')
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        _, _, qz, qw = yaw_to_quaternion(yaw)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.get_logger().info(f'목표 전송: x={x}, y={y}, yaw={yaw:.2f}rad')
        future = self._action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        self._goal_handle = future.result()
        if not self._goal_handle or not self._goal_handle.accepted:
            self.get_logger().error('목표 거부됨')
            return

        self.get_logger().info('목표 수락 — 주행 중... (Ctrl+C 로 취소)')
        result_future = self._goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        self.get_logger().info('목표 도달 완료!')

    def cancel_goal(self):
        if not self._action.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('액션 서버 미응답')
            return
        self.get_logger().info('주행 취소 요청...')
        future = self._action._cancel_goal_async(None)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        self.get_logger().info('취소 완료')


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return

    cmd = sys.argv[1].lower()
    rclpy.init()
    node = NavTool()

    try:
        if cmd == 'init':
            if len(sys.argv) < 5:
                print('사용법: nav_goal.py init x y yaw')
                return
            x, y, yaw = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
            node.set_initial_pose(x, y, yaw)
            time.sleep(0.5)

        elif cmd == 'goal':
            if len(sys.argv) < 5:
                print('사용법: nav_goal.py goal x y yaw')
                return
            x, y, yaw = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
            node.send_goal(x, y, yaw)

        elif cmd == 'cancel':
            node.cancel_goal()

        else:
            print(__doc__)

    except KeyboardInterrupt:
        node.get_logger().info('사용자 취소')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
