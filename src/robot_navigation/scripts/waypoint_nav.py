#!/usr/bin/env python3
"""
웨이포인트 자율주행 스크립트
사용법: python3 waypoint_nav.py
       python3 waypoint_nav.py --loop   (반복 순환)
"""
import argparse
import sys

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.duration import Duration

# ─── 웨이포인트 정의 (맵 좌표 기준, SLAM 시작점이 0,0) ───────────────────────
# x, y: 미터 단위 위치 / yaw: 방향(라디안, 0=동쪽, 1.57=북쪽, 3.14=서쪽)
WAYPOINTS = [
    {'x': 1.0,  'y': 0.0,  'yaw': 0.0},
    {'x': 1.0,  'y': 1.0,  'yaw': 1.57},
    {'x': 0.0,  'y': 1.0,  'yaw': 3.14},
    {'x': 0.0,  'y': 0.0,  'yaw': -1.57},
]
# ──────────────────────────────────────────────────────────────────────────────


def make_pose(nav, x, y, yaw):
    import math
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def run(loop: bool):
    rclpy.init()
    nav = BasicNavigator()

    # localizer='' : amcl_pose 대기 생략, 네비게이션 액션 서버만 확인
    nav.waitUntilNav2Active(localizer='')
    print('Nav2 준비 완료')

    round_num = 0
    while True:
        round_num += 1
        print(f'\n=== 라운드 {round_num} 시작 ===')

        for i, wp in enumerate(WAYPOINTS):
            print(f'  [{i+1}/{len(WAYPOINTS)}] ({wp["x"]:.1f}, {wp["y"]:.1f}) 으로 이동 중...')
            goal = make_pose(nav, wp['x'], wp['y'], wp['yaw'])
            nav.goToPose(goal)

            while not nav.isTaskComplete():
                feedback = nav.getFeedback()
                if feedback:
                    remaining = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
                    print(f'    남은 시간: {remaining:.1f}s', end='\r')

            result = nav.getResult()
            if result == TaskResult.SUCCEEDED:
                print(f'  [{i+1}] 도착 완료!')
            elif result == TaskResult.CANCELED:
                print(f'  [{i+1}] 취소됨. 종료합니다.')
                nav.lifecycleShutdown()
                rclpy.shutdown()
                return
            else:
                print(f'  [{i+1}] 실패. 다음 웨이포인트로 넘어갑니다.')

        print(f'=== 라운드 {round_num} 완료 ===')
        if not loop:
            break

    nav.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--loop', action='store_true', help='웨이포인트 반복 순환')
    args = parser.parse_args()
    run(args.loop)
