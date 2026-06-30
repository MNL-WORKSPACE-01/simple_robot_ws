#!/usr/bin/env python3
"""
커버리지 네비게이션 — 드리미 스타일 직선 왕복 청소
직사각형 영역을 일직선으로 이동 후 유턴, 반복하여 완전 커버

사용법:
  python3 coverage_nav.py <x_min> <y_min> <x_max> <y_max> [lane_width]

예시:
  python3 coverage_nav.py 0.0 0.0 3.0 2.0 0.28
  python3 coverage_nav.py -1.0 -1.0 4.0 3.0       (lane_width 기본값 0.28m)

인수:
  x_min, y_min  : 커버리지 영역 좌하단 좌표 (맵 기준 미터)
  x_max, y_max  : 커버리지 영역 우상단 좌표
  lane_width    : 레인 간격 (기본값 0.28m, 로봇 폭보다 약간 크게)
"""

import sys
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses


def make_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def generate_coverage_waypoints(x_min, y_min, x_max, y_max, lane_width):
    """
    지그재그 웨이포인트 생성
    각 레인의 시작점 → 끝점을 번갈아 좌우로 생성
    """
    waypoints = []
    y = y_min
    go_right = True

    while y <= y_max + 1e-6:
        if go_right:
            wx_start, wx_end = x_min, x_max
            yaw_travel = 0.0          # → 동쪽
        else:
            wx_start, wx_end = x_max, x_min
            yaw_travel = math.pi      # ← 서쪽

        # 레인 시작점 (이전 끝점과 동일 x이면 방향 전환점)
        waypoints.append((wx_start, round(y, 4), yaw_travel))
        # 레인 끝점
        waypoints.append((wx_end,   round(y, 4), yaw_travel))

        y += lane_width
        go_right = not go_right

    return waypoints


class CoverageNavigator(Node):
    def __init__(self):
        super().__init__('coverage_navigator')
        self._client = ActionClient(
            self, NavigateThroughPoses, '/navigate_through_poses')
        self._total = 0
        self._done  = False

    def run(self, waypoints):
        self.get_logger().info('navigate_through_poses 서버 대기 중...')
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error(
                'navigate_through_poses 액션 서버 없음 — Nav2가 active 상태인지 확인')
            return

        goal = NavigateThroughPoses.Goal()
        now  = self.get_clock().now().to_msg()
        for x, y, yaw in waypoints:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.header.stamp    = now
            p.pose.position.x = x
            p.pose.position.y = y
            _, _, qz, qw = make_quat(yaw)
            p.pose.orientation.z = qz
            p.pose.orientation.w = qw
            goal.poses.append(p)

        self._total = len(waypoints)
        self.get_logger().info(
            f'커버리지 시작: 총 {self._total}개 웨이포인트')

        send_future = self._client.send_goal_async(
            goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_future)

        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('목표 거부됨')
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        self.get_logger().info('★ 커버리지 완료!')

    def _on_feedback(self, msg):
        remaining = msg.feedback.number_of_poses_remaining
        done = self._total - remaining
        self.get_logger().info(
            f'진행: {done}/{self._total} 웨이포인트 완료 (남은 {remaining}개)')


def main():
    if len(sys.argv) < 5:
        print(__doc__)
        sys.exit(1)

    x_min      = float(sys.argv[1])
    y_min      = float(sys.argv[2])
    x_max      = float(sys.argv[3])
    y_max      = float(sys.argv[4])
    lane_width = float(sys.argv[5]) if len(sys.argv) > 5 else 0.28

    waypoints = generate_coverage_waypoints(
        x_min, y_min, x_max, y_max, lane_width)

    # 경로 미리보기 출력
    print(f'\n커버리지 영역  : ({x_min}, {y_min}) → ({x_max}, {y_max})')
    print(f'레인 간격      : {lane_width} m')
    print(f'예상 레인 수   : {len(waypoints)//2} 개')
    print(f'총 웨이포인트  : {len(waypoints)} 개\n')
    for i, (x, y, yaw) in enumerate(waypoints):
        arrow = '→' if abs(yaw) < 0.1 else '←'
        label = '시작' if i % 2 == 0 else '끝  '
        print(f'  [{i+1:2d}] {label} ({x:6.2f}, {y:6.2f})  {arrow}')
    print()

    rclpy.init()
    node = CoverageNavigator()
    try:
        node.run(waypoints)
    except KeyboardInterrupt:
        print('\n사용자 취소')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()