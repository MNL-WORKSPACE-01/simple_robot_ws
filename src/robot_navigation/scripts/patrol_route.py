#!/usr/bin/env python3
"""
Patrol route recorder/runner.

Examples:
  python3 patrol_route.py add school
  python3 patrol_route.py list school
  python3 patrol_route.py smooth school school_smooth
  python3 patrol_route.py run school --loop
  python3 patrol_route.py clear school
"""

import argparse
import math
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from typing import Any

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Goals
from rcl_interfaces.msg import Parameter as ParameterMsg
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from std_srvs.srv import Empty

import yaml

try:
    from patrol_arm.action import ArmTask
except ImportError:
    ArmTask = None


DEFAULT_ROUTE_DIR = Path.home() / 'simple_robot_ws' / 'patrol_routes'
DEFAULT_THROUGH_POSES_BT = (
    '/home/tesla/simple_robot_ws/install/robot_navigation/share/robot_navigation/'
    'behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml'
)
MIN_PATROL_START_DISTANCE = 1.0
THROUGH_ROUTE_RETRIES = 4
START_OCCUPIED_ESCAPE_ATTEMPTS = 2
START_OCCUPIED_ESCAPE_SPEED = 0.08
START_OCCUPIED_ESCAPE_DURATION = 1.6
DEFAULT_AUDIO_DIR = Path(__file__).resolve().parents[1] / 'audio'


VOICE_FILES = {
    'patrol_start': 'patrol_start.wav',
    'moving': 'moving.wav',
    'obstacle': 'obstacle_detected.wav',
    'person_stop': 'person_stop.wav',
    'replanning': 'replanning.wav',
    'patrol_end': 'patrol_end.wav',
    'hot_zone': 'hot_zone.wav',
    'emergency_location': 'emergency_location.wav',
    'progress': 'progress.wav',
    'progress_end': 'progress_end.wav',
    'report': 'report.wav',
}


class EmergencyHandled(Exception):
    """Raised internally to stop patrol after an emergency sequence completes."""


@dataclass
class MockEmergencyConfig:
    zone_x: float | None
    zone_y: float | None
    zone_radius: float
    zone_waypoint_index: int | None
    valve_route_path: Path
    accept_radius: float
    accept_yaw: float
    goal_timeout: float
    backup_distance: float
    backup_speed: float
    arm_task_type: str


def yaw_from_quat(z: float, w: float) -> float:
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def quat_from_yaw(yaw: float) -> tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def heading(a: dict[str, Any], b: dict[str, Any]) -> float:
    return math.atan2(float(b['y']) - float(a['y']), float(b['x']) - float(a['x']))


def route_path(route_dir: Path, name: str) -> Path:
    safe_name = name.replace('/', '_')
    return route_dir / f'{safe_name}.yaml'


def load_route(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {'frame_id': 'map', 'waypoints': []}
    with path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    data.setdefault('frame_id', 'map')
    data.setdefault('waypoints', [])
    return data


def save_route(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)


class VoicePlayer:
    def __init__(self, audio_dir: Path, enabled: bool = True) -> None:
        self.audio_dir = audio_dir
        self.enabled = enabled
        self._last_played: dict[str, float] = {}
        self._player = self._find_player()
        self._queue: queue.Queue[Path | None] = queue.Queue(maxsize=8)
        self._worker = None
        if self.enabled and self._player is not None:
            self._worker = threading.Thread(target=self._run, daemon=True)
            self._worker.start()

    def _find_player(self) -> list[str] | None:
        candidates = (
            ('aplay', []),
            ('paplay', []),
            ('pw-play', []),
            ('ffplay', ['-nodisp', '-autoexit', '-loglevel', 'quiet']),
            ('play', ['-q']),
        )
        for binary, args in candidates:
            path = shutil.which(binary)
            if path:
                return [path, *args]
        return None

    def play(self, key: str, min_interval_sec: float = 0.0) -> None:
        if not self.enabled:
            return
        now = time.monotonic()
        if now - self._last_played.get(key, 0.0) < min_interval_sec:
            return
        self._last_played[key] = now

        filename = VOICE_FILES.get(key)
        if not filename:
            return
        audio_path = self.audio_dir / filename
        if not audio_path.exists() or self._player is None:
            return

        try:
            self._queue.put_nowait(audio_path)
        except queue.Full:
            return

    def close(self) -> None:
        if self._worker is None:
            return
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        self._worker.join(timeout=1.0)

    def _run(self) -> None:
        while True:
            audio_path = self._queue.get()
            if audio_path is None:
                return
            try:
                subprocess.run(
                    [*self._player, str(audio_path)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )
            except OSError:
                continue


def _unit(dx: float, dy: float) -> tuple[float, float, float]:
    length = math.hypot(dx, dy)
    if length <= 1.0e-6:
        return 0.0, 0.0, 0.0
    return dx / length, dy / length, length


def rounded_route(data: dict[str, Any], offset: float, max_fraction: float) -> dict[str, Any]:
    waypoints = data.get('waypoints', [])
    if len(waypoints) < 3:
        raise ValueError('smooth에는 최소 3개 waypoint가 필요합니다.')

    raw_points: list[dict[str, Any]] = []
    count = len(waypoints)
    for i, wp in enumerate(waypoints):
        prev_wp = waypoints[(i - 1) % count]
        next_wp = waypoints[(i + 1) % count]

        in_x, in_y, in_len = _unit(float(wp['x']) - float(prev_wp['x']), float(wp['y']) - float(prev_wp['y']))
        out_x, out_y, out_len = _unit(float(next_wp['x']) - float(wp['x']), float(next_wp['y']) - float(wp['y']))
        if in_len <= 1.0e-6 or out_len <= 1.0e-6:
            continue

        corner_offset = min(offset, in_len * max_fraction, out_len * max_fraction)
        before = {
            'x': round(float(wp['x']) - in_x * corner_offset, 4),
            'y': round(float(wp['y']) - in_y * corner_offset, 4),
        }
        after = {
            'x': round(float(wp['x']) + out_x * corner_offset, 4),
            'y': round(float(wp['y']) + out_y * corner_offset, 4),
        }
        raw_points.extend([before, after])

    for i, wp in enumerate(raw_points):
        nxt = raw_points[(i + 1) % len(raw_points)]
        wp['yaw'] = round(heading(wp, nxt), 4)

    return {
        'frame_id': data.get('frame_id', 'map'),
        'source': 'rounded_patrol_route',
        'source_waypoints': waypoints,
        'rounding_offset': round(offset, 4),
        'waypoints': raw_points,
    }


class RouteTool(Node):
    def __init__(self, voice: VoicePlayer | None = None) -> None:
        super().__init__('patrol_route_tool')
        self._voice = voice or VoicePlayer(DEFAULT_AUDIO_DIR, enabled=False)
        self._pose: PoseWithCovarianceStamped | None = None
        amcl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._pose_cb, amcl_qos)
        self._client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._through_client = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self._clear_local = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self._clear_global = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self._clear_stuck_obstacles = self.create_client(Empty, '/stuck_obstacle_marker_node/clear')
        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self._controller_params = AsyncParameterClient(self, '/controller_server')
        self._planner_params = AsyncParameterClient(self, '/planner_server')
        self._saved_nav_params: dict[str, list[ParameterMsg]] = {}
        self._arm_task_client = None
        self._mock_emergency: MockEmergencyConfig | None = None
        self._mock_hot_zone_triggered = False
        self._handling_emergency = False
        if self._voice.enabled and self._voice._player is None:
            self.get_logger().warning(
                '음성 재생 도구를 찾지 못했습니다. aplay/paplay/pw-play/ffplay/play 중 하나가 필요합니다.'
            )

    def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        self._pose = msg

    def wait_current_pose(self, timeout_sec: float) -> PoseWithCovarianceStamped | None:
        deadline = self.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
        while rclpy.ok() and self._pose is None and self.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self._pose

    def run_route(
        self,
        data: dict[str, Any],
        loop: bool,
        pause_sec: float,
        accept_radius: float,
        accept_yaw: float,
        goal_timeout: float,
        forward_only: bool,
        through_poses: bool,
        keep_stuck_obstacles: bool,
        mock_emergency: MockEmergencyConfig | None = None,
    ) -> bool:
        waypoints = data.get('waypoints', [])
        if not waypoints:
            self.get_logger().error('저장된 waypoint가 없습니다.')
            return False
        self._mock_emergency = mock_emergency
        self._mock_hot_zone_triggered = False
        if self._mock_emergency is not None and through_poses:
            self.get_logger().info('Mock 비상 이벤트 감시를 위해 단일 waypoint goal 방식으로 전환합니다.')
            through_poses = False
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('/navigate_to_pose 서버 없음. Nav2 active 상태를 확인하세요.')
            return False
        if through_poses and not self._through_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warning('/navigate_through_poses 서버 없음 - 기존 단일 goal 방식으로 실행')
            through_poses = False
        if self._pose is None:
            self.wait_current_pose(2.0)
        if self._pose is None:
            self.get_logger().warning('/amcl_pose를 아직 받지 못했습니다. 가까운 시작 waypoint 자동 통과가 제한됩니다.')

        if not keep_stuck_obstacles:
            self._clear_stuck_obstacle_marks()
            self._clear_costmaps()

        if forward_only:
            self._enter_forward_only_patrol_mode()

        completed = False
        try:
            self._voice.play('patrol_start')
            lap = 0
            while rclpy.ok():
                lap += 1
                self.get_logger().info(f'순찰 라운드 {lap} 시작: {len(waypoints)}개 waypoint')
                self._voice.play('moving', min_interval_sec=20.0)
                if through_poses:
                    if not self._go_through_route(
                        waypoints,
                        data.get('frame_id', 'map'),
                        accept_radius,
                        accept_yaw,
                        goal_timeout,
                    ):
                        return False
                else:
                    try:
                        for i, wp in enumerate(waypoints, start=1):
                            if self._mock_emergency is not None:
                                self._arm_mock_zone_from_waypoint(i, wp)
                            if not self._go_to(
                                i,
                                len(waypoints),
                                wp,
                                data.get('frame_id', 'map'),
                                accept_radius,
                                accept_yaw,
                                goal_timeout,
                            ):
                                return False
                            if pause_sec > 0.0:
                                end = self.get_clock().now().nanoseconds + int(pause_sec * 1e9)
                                while rclpy.ok() and self.get_clock().now().nanoseconds < end:
                                    if self._check_and_handle_mock_emergency():
                                        raise EmergencyHandled()
                                    rclpy.spin_once(self, timeout_sec=0.1)
                    except EmergencyHandled:
                        completed = True
                        return True
                if not loop:
                    break
            completed = True
            return True
        finally:
            if completed:
                self._voice.play('patrol_end')
            if forward_only:
                self._restore_nav_params()

    def _near_waypoint(self, wp: dict[str, Any], accept_radius: float, accept_yaw: float) -> bool:
        if self._pose is None:
            return False
        p = self._pose.pose.pose.position
        q = self._pose.pose.pose.orientation
        dx = float(wp['x']) - float(p.x)
        dy = float(wp['y']) - float(p.y)
        yaw_err = math.atan2(
            math.sin(float(wp['yaw']) - yaw_from_quat(q.z, q.w)),
            math.cos(float(wp['yaw']) - yaw_from_quat(q.z, q.w)),
        )
        return math.hypot(dx, dy) <= accept_radius and abs(yaw_err) <= accept_yaw

    def _pose_from_waypoint(self, wp: dict[str, Any], frame_id: str) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(wp['x'])
        pose.pose.position.y = float(wp['y'])
        qz, qw = quat_from_yaw(float(wp['yaw']))
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def _go_through_route(
        self,
        waypoints: list[dict[str, Any]],
        frame_id: str,
        accept_radius: float,
        accept_yaw: float,
        goal_timeout: float,
    ) -> bool:
        for attempt in range(1, THROUGH_ROUTE_RETRIES + 1):
            if self._go_through_route_once(
                waypoints,
                frame_id,
                accept_radius,
                accept_yaw,
                goal_timeout,
                attempt,
            ):
                return True

            if attempt < THROUGH_ROUTE_RETRIES:
                self.get_logger().warning(
                    f'연속 순찰 실패 - 장애물/막힘 반영 후 재계획 재시도 '
                    f'({attempt}/{THROUGH_ROUTE_RETRIES})')
                self._voice.play('obstacle', min_interval_sec=8.0)
                self._voice.play('replanning', min_interval_sec=8.0)
                if attempt <= START_OCCUPIED_ESCAPE_ATTEMPTS:
                    self._drive_forward_escape()
                self._clear_costmaps()
                self._clear_stuck_obstacle_marks()
                end = self.get_clock().now().nanoseconds + int(0.5 * 1e9)
                while rclpy.ok() and self.get_clock().now().nanoseconds < end:
                    rclpy.spin_once(self, timeout_sec=0.1)

        return False

    def _go_through_route_once(
        self,
        waypoints: list[dict[str, Any]],
        frame_id: str,
        accept_radius: float,
        accept_yaw: float,
        goal_timeout: float,
        attempt: int,
    ) -> bool:
        route_points = self._rotate_route_to_nearest_start(list(waypoints))
        while route_points and self._near_waypoint(route_points[0], accept_radius, accept_yaw):
            skipped = route_points.pop(0)
            self.get_logger().info(
                f'시작점과 가까운 waypoint 통과: x={skipped["x"]:.3f}, y={skipped["y"]:.3f}')
        if not route_points:
            self.get_logger().info('모든 waypoint가 현재 위치 반경 안에 있어 순찰 완료로 처리')
            return True
        route_points = self._compact_route_points(route_points, min_spacing=0.18)

        goal = NavigateThroughPoses.Goal()
        goal.poses = Goals()
        goal.poses.header.frame_id = frame_id
        goal.poses.header.stamp = self.get_clock().now().to_msg()
        goal.poses.goals = [self._pose_from_waypoint(wp, frame_id) for wp in route_points]
        goal.behavior_tree = DEFAULT_THROUGH_POSES_BT

        self.get_logger().info(
            f'한 바퀴 연속 순찰 goal 전송'
            f'{f" (retry {attempt})" if attempt > 1 else ""}: '
            f'{len(route_points)}개 경유점')
        send_future = self._through_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if not handle or not handle.accepted:
            self.get_logger().error('연속 순찰 goal 거부')
            return False

        result_future = handle.get_result_async()
        deadline = self.get_clock().now().nanoseconds + int(goal_timeout * 1e9)
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now().nanoseconds >= deadline:
                self.get_logger().error('연속 순찰 goal 시간 초과')
                return False

        result = result_future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            status = None if result is None else result.status
            self.get_logger().error(f'연속 순찰 goal 실패: status={status}')
            self._voice.play('obstacle', min_interval_sec=8.0)
            return False

        self.get_logger().info('한 바퀴 연속 순찰 완료')
        return True

    def _rotate_route_to_nearest_start(
        self,
        waypoints: list[dict[str, Any]],
    ) -> list[dict[str, Any]]:
        if self._pose is None or len(waypoints) < 2:
            return waypoints

        p = self._pose.pose.pose.position
        nearest_idx = min(
            range(len(waypoints)),
            key=lambda i: math.hypot(float(waypoints[i]['x']) - float(p.x), float(waypoints[i]['y']) - float(p.y)),
        )
        nearest_order = waypoints[nearest_idx:] + waypoints[:nearest_idx]
        start_idx = nearest_idx
        rotated = nearest_order
        for offset, wp in enumerate(nearest_order):
            dist = math.hypot(float(wp['x']) - float(p.x), float(wp['y']) - float(p.y))
            if dist >= MIN_PATROL_START_DISTANCE:
                start_idx = (nearest_idx + offset) % len(waypoints)
                rotated = nearest_order[offset:] + nearest_order[:offset]
                break

        start = rotated[0]
        start_dist = math.hypot(float(start['x']) - float(p.x), float(start['y']) - float(p.y))
        # 한 바퀴 순찰은 시작점 근처로 되돌아와야 하므로 시작점을 마지막에 한 번 더 붙인다.
        rotated.append(start)
        if start_idx != 0:
            self.get_logger().info(
                f'현재 위치 기준 순찰 시작점 선택: '
                f'#{start_idx + 1}/{len(waypoints)} '
                f'x={start["x"]:.3f}, y={start["y"]:.3f}, dist={start_dist:.2f}m '
                f'(min_start_distance={MIN_PATROL_START_DISTANCE:.2f}m)')
        return rotated

    def _compact_route_points(
        self,
        waypoints: list[dict[str, Any]],
        min_spacing: float,
    ) -> list[dict[str, Any]]:
        if len(waypoints) <= 2:
            return waypoints
        compacted = [waypoints[0]]
        dropped = 0
        for wp in waypoints[1:-1]:
            dx = float(wp['x']) - float(compacted[-1]['x'])
            dy = float(wp['y']) - float(compacted[-1]['y'])
            if math.hypot(dx, dy) < min_spacing:
                dropped += 1
                continue
            compacted.append(wp)
        compacted.append(waypoints[-1])
        if dropped:
            self.get_logger().info(
                f'너무 가까운 순찰 경유점 {dropped}개 생략 '
                f'(min_spacing={min_spacing:.2f}m)')
        return compacted

    def _go_to(
        self,
        index: int,
        total: int,
        wp: dict[str, Any],
        frame_id: str,
        accept_radius: float,
        accept_yaw: float,
        goal_timeout: float,
    ) -> bool:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp['x'])
        goal.pose.pose.position.y = float(wp['y'])
        qz, qw = quat_from_yaw(float(wp['yaw']))
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        if self._near_waypoint(wp, accept_radius, accept_yaw):
            self.get_logger().info(
                f'[{index}/{total}] 이미 waypoint 반경 안이라 통과 '
                f'(radius={accept_radius:.2f}m)')
            return True

        for attempt in range(1, 3):
            if self._send_goal_and_wait(
                index, total, wp, goal, accept_radius, accept_yaw, goal_timeout, attempt
            ):
                return True

            if attempt == 1:
                self.get_logger().warning(
                    f'[{index}/{total}] 목표 실패 - costmap clear 후 같은 waypoint 재시도')
                self._voice.play('obstacle', min_interval_sec=8.0)
                self._voice.play('replanning', min_interval_sec=8.0)
                self._clear_costmaps()

        return False

    def _send_goal_and_wait(
        self,
        index: int,
        total: int,
        wp: dict[str, Any],
        goal: NavigateToPose.Goal,
        accept_radius: float,
        accept_yaw: float,
        goal_timeout: float,
        attempt: int,
    ) -> bool:
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.get_logger().info(
            f'[{index}/{total}] 목표 전송'
            f'{f" (retry {attempt})" if attempt > 1 else ""}: '
            f'x={wp["x"]:.3f}, y={wp["y"]:.3f}, yaw={wp["yaw"]:.3f}')
        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if not handle or not handle.accepted:
            self.get_logger().error(f'[{index}/{total}] 목표 거부')
            return False

        result_future = handle.get_result_async()
        deadline = self.get_clock().now().nanoseconds + int(goal_timeout * 1e9)
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._near_waypoint(wp, accept_radius, accept_yaw):
                self.get_logger().info(
                    f'[{index}/{total}] waypoint 반경 안 도착으로 처리 '
                    f'(radius={accept_radius:.2f}m)')
                cancel_future = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=2.0)
                return True
            if self._check_and_handle_mock_emergency():
                cancel_future = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=2.0)
                raise EmergencyHandled()
            if self.get_clock().now().nanoseconds >= deadline:
                self.get_logger().error(f'[{index}/{total}] 목표 시간 초과')
                return False

        result = result_future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            if self._near_waypoint(wp, accept_radius, accept_yaw):
                self.get_logger().info(f'[{index}/{total}] action 결과는 성공이 아니지만 waypoint 반경 안이라 통과')
                return True
            status = None if result is None else result.status
            self.get_logger().error(f'[{index}/{total}] 목표 실패: status={status}')
            self._voice.play('obstacle', min_interval_sec=8.0)
            return False

        self.get_logger().info(f'[{index}/{total}] 도착')
        return True

    def _arm_mock_zone_from_waypoint(self, index: int, wp: dict[str, Any]) -> None:
        cfg = self._mock_emergency
        if cfg is None or cfg.zone_waypoint_index is None:
            return
        if index != cfg.zone_waypoint_index:
            return
        cfg.zone_x = float(wp['x'])
        cfg.zone_y = float(wp['y'])

    def _check_and_handle_mock_emergency(self) -> bool:
        cfg = self._mock_emergency
        if cfg is None or self._mock_hot_zone_triggered or self._handling_emergency:
            return False
        if cfg.zone_x is None or cfg.zone_y is None or self._pose is None:
            return False

        p = self._pose.pose.pose.position
        dist = math.hypot(float(p.x) - cfg.zone_x, float(p.y) - cfg.zone_y)
        if dist > cfg.zone_radius:
            return False

        self._mock_hot_zone_triggered = True
        self.get_logger().warning(
            f'Mock 고온 이벤트 발생: zone=({cfg.zone_x:.3f}, {cfg.zone_y:.3f}), '
            f'radius={cfg.zone_radius:.2f}m, dist={dist:.2f}m')
        self._voice.play('hot_zone')
        if not self._run_mock_emergency_sequence(cfg):
            self.get_logger().error('비상 시퀀스 실패 - 순찰을 중단합니다.')
        return True

    def _run_mock_emergency_sequence(self, cfg: MockEmergencyConfig) -> bool:
        self._handling_emergency = True
        try:
            self._cmd_pub.publish(Twist())
            self._voice.play('emergency_location')
            valve_data = load_route(cfg.valve_route_path)
            valve_points = valve_data.get('waypoints', [])
            if not valve_points:
                self.get_logger().error(f'저장된 밸브 위치가 없습니다: {cfg.valve_route_path}')
                return False

            valve_wp = valve_points[0]
            self.get_logger().warning(
                f'비상 모드: 저장된 밸브 위치로 이동 '
                f'x={valve_wp["x"]:.3f}, y={valve_wp["y"]:.3f}, yaw={valve_wp["yaw"]:.3f}')
            self._clear_costmaps()
            if not self._go_to(
                1,
                1,
                valve_wp,
                valve_data.get('frame_id', 'map'),
                cfg.accept_radius,
                cfg.accept_yaw,
                cfg.goal_timeout,
            ):
                return False

            self._reverse_park(cfg.backup_distance, cfg.backup_speed)
            return self._send_arm_task(cfg.arm_task_type)
        finally:
            self._cmd_pub.publish(Twist())
            self._handling_emergency = False

    def _reverse_park(self, distance: float, speed: float) -> None:
        speed = abs(speed)
        if distance <= 0.0 or speed <= 0.0:
            return
        duration = distance / speed
        self.get_logger().warning(
            f'후진 주차: distance={distance:.2f}m, speed={speed:.2f}m/s, duration={duration:.1f}s')
        cmd = Twist()
        cmd.linear.x = -speed
        end = self.get_clock().now().nanoseconds + int(duration * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            self._cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)
        self._cmd_pub.publish(Twist())

    def _send_arm_task(self, task_type: str) -> bool:
        if ArmTask is None:
            self.get_logger().error('patrol_arm/action/ArmTask를 import할 수 없습니다. patrol_arm 빌드/source 상태를 확인하세요.')
            return False
        if self._arm_task_client is None:
            self._arm_task_client = ActionClient(self, ArmTask, '/arm_task')
        if not self._arm_task_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('/arm_task action 서버 없음. patrol_arm bringup을 확인하세요.')
            return False

        goal = ArmTask.Goal()
        goal.task_type = task_type
        self.get_logger().warning(f'arm task 실행: task_type={task_type}')
        send_future = self._arm_task_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if not handle or not handle.accepted:
            self.get_logger().error('/arm_task goal 거부')
            return False

        result_future = handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        result = result_future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            status = None if result is None else result.status
            self.get_logger().error(f'/arm_task 실패: status={status}')
            return False
        self.get_logger().info('/arm_task 완료')
        return True

    def _clear_costmaps(self) -> None:
        for name, client in (
            ('local', self._clear_local),
            ('global', self._clear_global),
        ):
            if not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().warning(f'{name} costmap clear service 없음')
                continue
            future = client.call_async(ClearEntireCostmap.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            if future.done() and future.result() is not None:
                self.get_logger().info(f'{name} costmap clear 완료')
            else:
                self.get_logger().warning(f'{name} costmap clear 응답 없음')

    def _drive_forward_escape(self) -> None:
        self.get_logger().warning(
            '시작 위치가 costmap 점유 영역일 수 있어 짧게 전진해 탈출 시도 '
            f'({START_OCCUPIED_ESCAPE_SPEED:.2f}m/s, {START_OCCUPIED_ESCAPE_DURATION:.1f}s)'
        )
        cmd = Twist()
        cmd.linear.x = START_OCCUPIED_ESCAPE_SPEED
        end = self.get_clock().now().nanoseconds + int(START_OCCUPIED_ESCAPE_DURATION * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            self._cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)
        self._cmd_pub.publish(Twist())

    def _clear_stuck_obstacle_marks(self) -> None:
        if not self._clear_stuck_obstacles.wait_for_service(timeout_sec=0.5):
            return
        future = self._clear_stuck_obstacles.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if future.done() and future.result() is not None:
            self.get_logger().info('stuck virtual obstacles clear 완료')

    def _enter_forward_only_patrol_mode(self) -> None:
        self.get_logger().info('순찰 전용 전진 우선 모드 적용: controller reverse off, planner DUBIN')
        self._saved_nav_params.clear()
        self._save_and_set_params(
            'controller',
            self._controller_params,
            ['FollowPath.allow_reversing'],
            [Parameter('FollowPath.allow_reversing', Parameter.Type.BOOL, False)],
        )
        self._save_and_set_params(
            'planner',
            self._planner_params,
            ['GridBased.motion_model_for_search', 'GridBased.reverse_penalty'],
            [
                Parameter('GridBased.motion_model_for_search', Parameter.Type.STRING, 'DUBIN'),
                Parameter('GridBased.reverse_penalty', Parameter.Type.DOUBLE, 999.0),
            ],
        )

    def _save_and_set_params(
        self,
        label: str,
        client: AsyncParameterClient,
        names: list[str],
        new_params: list[Parameter],
    ) -> None:
        if not client.wait_for_services(timeout_sec=4.0):
            self.get_logger().warning(f'{label} parameter service 없음 - 순찰 전용 파라미터 적용 건너뜀')
            return

        get_future = client.get_parameters(names)
        rclpy.spin_until_future_complete(self, get_future, timeout_sec=4.0)
        if not get_future.done() or get_future.result() is None:
            self.get_logger().warning(f'{label} 기존 파라미터 읽기 실패 - 복구값 없이 적용 시도')
        else:
            saved_params = []
            for name, value in zip(names, get_future.result().values):
                param_msg = ParameterMsg()
                param_msg.name = name
                param_msg.value = value
                saved_params.append(param_msg)
            self._saved_nav_params[label] = saved_params

        set_future = client.set_parameters(new_params)
        rclpy.spin_until_future_complete(self, set_future, timeout_sec=4.0)
        if not set_future.done() or set_future.result() is None:
            self.get_logger().warning(f'{label} 순찰 전용 파라미터 적용 실패')
            return
        failed = [r.reason for r in set_future.result().results if not r.successful]
        if failed:
            self.get_logger().warning(f'{label} 순찰 전용 파라미터 일부 거부: {failed}')

    def _restore_nav_params(self) -> None:
        if not self._saved_nav_params:
            return
        self.get_logger().info('순찰 전용 Nav2 파라미터를 원래 값으로 복구')
        for label, client in (
            ('controller', self._controller_params),
            ('planner', self._planner_params),
        ):
            params = self._saved_nav_params.get(label)
            if not params:
                continue
            if not client.wait_for_services(timeout_sec=4.0):
                self.get_logger().warning(f'{label} parameter service 없음 - 복구 실패')
                continue
            future = client.set_parameters(params)
            rclpy.spin_until_future_complete(self, future, timeout_sec=4.0)
            if not future.done() or future.result() is None:
                self.get_logger().warning(f'{label} 파라미터 복구 응답 없음')
                continue
            failed = [r.reason for r in future.result().results if not r.successful]
            if failed:
                self.get_logger().warning(f'{label} 파라미터 일부 복구 실패: {failed}')
        self._saved_nav_params.clear()


def cmd_add(args: argparse.Namespace) -> int:
    rclpy.init()
    node = RouteTool()
    try:
        pose = node.wait_current_pose(args.timeout)
        if pose is None:
            node.get_logger().error('/amcl_pose를 받지 못했습니다. Nav2 localization active 상태를 확인하세요.')
            return 1

        p = pose.pose.pose.position
        q = pose.pose.pose.orientation
        yaw = yaw_from_quat(q.z, q.w)
        path = route_path(args.route_dir, args.name)
        data = load_route(path)
        data['waypoints'].append({
            'x': round(float(p.x), 4),
            'y': round(float(p.y), 4),
            'yaw': round(float(yaw), 4),
        })
        save_route(path, data)
        count = len(data['waypoints'])
        print(f'저장 완료: {path} [{count}] x={p.x:.3f}, y={p.y:.3f}, yaw={yaw:.3f}')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def cmd_list(args: argparse.Namespace) -> int:
    path = route_path(args.route_dir, args.name)
    data = load_route(path)
    print(f'route: {path}')
    for i, wp in enumerate(data.get('waypoints', []), start=1):
        print(f'  [{i}] x={wp["x"]:.3f}, y={wp["y"]:.3f}, yaw={wp["yaw"]:.3f}')
    if not data.get('waypoints'):
        print('  waypoint 없음')
    return 0


def cmd_clear(args: argparse.Namespace) -> int:
    path = route_path(args.route_dir, args.name)
    save_route(path, {'frame_id': 'map', 'waypoints': []})
    print(f'초기화 완료: {path}')
    return 0


def cmd_smooth(args: argparse.Namespace) -> int:
    src_path = route_path(args.route_dir, args.source)
    dst_path = route_path(args.route_dir, args.dest)
    data = load_route(src_path)
    try:
        smoothed = rounded_route(data, args.offset, args.max_fraction)
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 1
    save_route(dst_path, smoothed)
    print(f'생성 완료: {dst_path}')
    print(f'원본 waypoint: {len(data.get("waypoints", []))}개 -> 둥근 순찰 waypoint: {len(smoothed["waypoints"])}개')
    for i, wp in enumerate(smoothed['waypoints'], start=1):
        print(f'  [{i}] x={wp["x"]:.3f}, y={wp["y"]:.3f}, yaw={wp["yaw"]:.3f}')
    return 0


def cmd_run(args: argparse.Namespace) -> int:
    path = route_path(args.route_dir, args.name)
    data = load_route(path)
    mock_emergency = None
    if args.mock_hot_zone is not None or args.mock_hot_zone_waypoint is not None:
        zone_x = zone_y = None
        zone_radius = args.mock_hot_zone_radius
        if args.mock_hot_zone is not None:
            zone_x, zone_y, zone_radius = args.mock_hot_zone
        mock_emergency = MockEmergencyConfig(
            zone_x=zone_x,
            zone_y=zone_y,
            zone_radius=zone_radius,
            zone_waypoint_index=args.mock_hot_zone_waypoint,
            valve_route_path=route_path(args.route_dir, args.valve_route),
            accept_radius=args.valve_accept_radius,
            accept_yaw=args.valve_accept_yaw,
            goal_timeout=args.valve_goal_timeout,
            backup_distance=args.backup_distance,
            backup_speed=args.backup_speed,
            arm_task_type=args.arm_task_type,
        )
    rclpy.init()
    voice = VoicePlayer(args.audio_dir, enabled=not args.no_audio)
    node = RouteTool(voice)
    try:
        return 0 if node.run_route(
            data,
            args.loop,
            args.pause,
            args.accept_radius,
            args.accept_yaw,
            args.goal_timeout,
            args.forward_only and not args.allow_reverse,
            not args.single_goals,
            args.keep_stuck_obstacles,
            mock_emergency,
        ) else 1
    finally:
        voice.close()
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description='Record and run patrol routes from /amcl_pose.')
    parser.add_argument('--route-dir', type=Path, default=DEFAULT_ROUTE_DIR)
    sub = parser.add_subparsers(dest='cmd', required=True)

    add = sub.add_parser('add', help='현재 /amcl_pose를 waypoint로 저장')
    add.add_argument('name')
    add.add_argument('--timeout', type=float, default=5.0)
    add.set_defaults(func=cmd_add)

    ls = sub.add_parser('list', help='저장된 waypoint 출력')
    ls.add_argument('name')
    ls.set_defaults(func=cmd_list)

    clear = sub.add_parser('clear', help='route waypoint 전체 삭제')
    clear.add_argument('name')
    clear.set_defaults(func=cmd_clear)

    smooth = sub.add_parser('smooth', help='직각 route를 Ackermann용 둥근 route로 변환')
    smooth.add_argument('source')
    smooth.add_argument('dest')
    smooth.add_argument('--offset', type=float, default=0.65)
    smooth.add_argument('--max-fraction', type=float, default=0.38)
    smooth.set_defaults(func=cmd_smooth)

    run = sub.add_parser('run', help='저장된 route 실행')
    run.add_argument('name')
    run.add_argument('--loop', action='store_true')
    run.add_argument('--pause', type=float, default=0.2)
    run.add_argument('--accept-radius', type=float, default=0.25)
    run.add_argument('--accept-yaw', type=float, default=0.9)
    run.add_argument('--goal-timeout', type=float, default=180.0)
    run.add_argument('--audio-dir', type=Path, default=DEFAULT_AUDIO_DIR)
    run.add_argument('--no-audio', action='store_true')
    run.add_argument(
        '--single-goals',
        action='store_true',
        help='waypoint를 하나씩 NavigateToPose로 보내는 기존 방식 사용',
    )
    run.add_argument(
        '--allow-reverse',
        action='store_true',
        help='순찰 실행 중 후진 가능한 일반 Nav2 동작을 유지',
    )
    run.add_argument(
        '--forward-only',
        action='store_true',
        help='순찰 실행 중에만 전진 전용 DUBIN planner를 사용',
    )
    run.add_argument(
        '--keep-stuck-obstacles',
        action='store_true',
        help='순찰 시작 시 stuck virtual obstacle 누적 마킹을 유지',
    )
    run.add_argument(
        '--mock-hot-zone',
        nargs=3,
        type=float,
        metavar=('X', 'Y', 'RADIUS'),
        help='현재 위치가 지정 map 좌표 반경 안에 들어오면 Mock 고온 이벤트 발생',
    )
    run.add_argument(
        '--mock-hot-zone-waypoint',
        type=int,
        help='지정한 순찰 waypoint 번호를 Mock 고온 이벤트 구역 중심으로 사용',
    )
    run.add_argument(
        '--mock-hot-zone-radius',
        type=float,
        default=0.45,
        help='--mock-hot-zone-waypoint 사용 시 hot zone 반경',
    )
    run.add_argument(
        '--valve-route',
        default='valve',
        help='비상 시 이동할 저장된 밸브 위치 route 이름. 첫 waypoint를 사용',
    )
    run.add_argument('--valve-accept-radius', type=float, default=0.35)
    run.add_argument('--valve-accept-yaw', type=float, default=0.9)
    run.add_argument('--valve-goal-timeout', type=float, default=120.0)
    run.add_argument('--backup-distance', type=float, default=0.35)
    run.add_argument('--backup-speed', type=float, default=0.10)
    run.add_argument('--arm-task-type', default='button', choices=('button', 'valve'))
    run.set_defaults(func=cmd_run)

    args = parser.parse_args()
    sys.exit(args.func(args))


if __name__ == '__main__':
    main()
