#!/usr/bin/env python3
"""
사각형 순찰 네비게이션
지정한 사각형 영역의 테두리를 반시계/시계 방향으로 N바퀴 순찰

사용법:
  python3 patrol_nav.py <x_min> <y_min> <x_max> <y_max> [laps] [direction]

인수:
  x_min, y_min  : 사각형 좌하단 좌표 (맵 기준 미터)
  x_max, y_max  : 사각형 우상단 좌표
  laps          : 순찰 바퀴 수 (기본값 3)
  direction     : cw(시계) 또는 ccw(반시계, 기본값)

예시:
  python3 patrol_nav.py 0.0 0.0 3.0 2.0
  python3 patrol_nav.py 0.0 0.0 3.0 2.0 5 cw
"""

import sys
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


def make_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def generate_patrol_waypoints(x_min, y_min, x_max, y_max, laps, clockwise):
    """
    사각형 테두리 순찰 웨이포인트 생성
    각 코너에서 다음 방향을 향하도록 yaw 설정
    """
    if clockwise:
        # 시계방향: 좌하단 → 좌상단 → 우상단 → 우하단 → 반복
        corners = [
            (x_min, y_min, math.pi / 2),    # 좌하단 → 위쪽
            (x_min, y_max, 0.0),             # 좌상단 → 오른쪽
            (x_max, y_max, -math.pi / 2),    # 우상단 → 아래쪽
            (x_max, y_min, math.pi),         # 우하단 → 왼쪽
        ]
    else:
        # 반시계방향: 좌하단 → 우하단 → 우상단 → 좌상단 → 반복
        corners = [
            (x_min, y_min, 0.0),             # 좌하단 → 오른쪽
            (x_max, y_min, math.pi / 2),     # 우하단 → 위쪽
            (x_max, y_max, math.pi),         # 우상단 → 왼쪽
            (x_min, y_max, -math.pi / 2),    # 좌상단 → 아래쪽
        ]

    waypoints = corners * laps
    return waypoints


class PatrolNavigator(Node):
    def __init__(self):
        super().__init__('patrol_navigator')
        self._client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._lap    = 0
        self._laps   = 0

    def run(self, waypoints, laps):
        self._laps = laps
        self.get_logger().info('navigate_to_pose 서버 대기 중...')
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('Nav2 서버 없음 — nav2가 active인지 확인')
            return

        total = len(waypoints)
        for i, (x, y, yaw) in enumerate(waypoints):
            current_lap  = i // 4 + 1
            corner_index = i %  4 + 1
            corner_name  = ['좌하단','우하단 또는 좌상단','우상단 또는 우하단','좌상단 또는 우하단'][i % 4]

            self.get_logger().info(
                f'[{current_lap}바퀴 / {laps}바퀴] 코너 {corner_index}/4 → ({x:.2f}, {y:.2f})')

            if not self._go_to(x, y, yaw):
                self.get_logger().error('목표 실패 — 순찰 중단')
                return

        self.get_logger().info(f'★ 순찰 {laps}바퀴 완료!')

    def _go_to(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp    = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        _, _, qz, qw = make_quat(yaw)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f'목표 거부: ({x:.2f}, {y:.2f})')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)
        result = result_future.result()
        if result is None:
            self.get_logger().error(f'목표 결과 타임아웃: ({x:.2f}, {y:.2f})')
            return False

        if result.status != GoalStatus.STATUS_SUCCEEDED:
            nav_result = result.result
            error_code = getattr(nav_result, 'error_code', 'unknown')
            error_msg = getattr(nav_result, 'error_msg', '')
            self.get_logger().error(
                f'목표 실패: ({x:.2f}, {y:.2f}), status={result.status}, '
                f'error_code={error_code}, error_msg="{error_msg}"')
            return False

        self.get_logger().info(f'목표 도착: ({x:.2f}, {y:.2f})')
        return True


def main():
    if len(sys.argv) < 5:
        print(__doc__)
        sys.exit(1)

    x_min     = float(sys.argv[1])
    y_min     = float(sys.argv[2])
    x_max     = float(sys.argv[3])
    y_max     = float(sys.argv[4])
    laps      = int(sys.argv[5])   if len(sys.argv) > 5 else 3
    direction = sys.argv[6].lower() if len(sys.argv) > 6 else 'ccw'
    clockwise = (direction == 'cw')

    waypoints = generate_patrol_waypoints(
        x_min, y_min, x_max, y_max, laps, clockwise)

    dir_str = '시계방향 (cw)' if clockwise else '반시계방향 (ccw)'
    print(f'\n순찰 영역   : ({x_min}, {y_min}) ~ ({x_max}, {y_max})')
    print(f'순찰 방향   : {dir_str}')
    print(f'순찰 바퀴   : {laps} 바퀴')
    print(f'총 웨이포인트: {len(waypoints)} 개\n')

    corner_labels_ccw = ['좌하단→', '우하단↑', '우상단←', '좌상단↓']
    corner_labels_cw  = ['좌하단↑', '좌상단→', '우상단↓', '우하단←']
    labels = corner_labels_cw if clockwise else corner_labels_ccw

    for i, (x, y, _) in enumerate(waypoints):
        lap    = i // 4 + 1
        corner = i %  4
        print(f'  [{lap}바퀴 코너{corner+1}] {labels[corner]}  ({x:.2f}, {y:.2f})')
    print()

    rclpy.init()
    node = PatrolNavigator()
    try:
        node.run(waypoints, laps)
    except KeyboardInterrupt:
        print('\n사용자 취소')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()