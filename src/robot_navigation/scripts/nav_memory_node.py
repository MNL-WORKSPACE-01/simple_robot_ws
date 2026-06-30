#!/usr/bin/env python3
import json
import math
import hashlib
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from rcl_interfaces.msg import Log
from rclpy.node import Node
from std_msgs.msg import String


class NavMemoryNode(Node):
    def __init__(self):
        super().__init__('nav_memory_node')

        self.declare_parameter(
            'memory_dir',
            '/home/tesla/simple_robot_ws/nav_memory',
        )
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('hotspot_resolution', 0.25)
        self.declare_parameter('stuck_cmd_threshold', 0.08)
        self.declare_parameter('stuck_distance_threshold', 0.05)
        self.declare_parameter('stuck_time_sec', 3.0)

        base_memory_dir = Path(
            self.get_parameter('memory_dir').get_parameter_value().string_value
        )
        self.map_yaml = self.get_parameter('map_yaml').get_parameter_value().string_value
        self.map_info = self._make_map_info(self.map_yaml)
        self.memory_dir = base_memory_dir / self.map_info['id']
        self.memory_dir.mkdir(parents=True, exist_ok=True)
        self.events_path = self.memory_dir / 'events.jsonl'
        self.hotspots_path = self.memory_dir / 'hotspots.json'
        self.map_info_path = self.memory_dir / 'map_info.json'
        self.map_info_path.write_text(
            json.dumps(self.map_info, ensure_ascii=False, indent=2)
        )

        self.hotspot_resolution = self.get_parameter(
            'hotspot_resolution'
        ).get_parameter_value().double_value
        self.stuck_cmd_threshold = self.get_parameter(
            'stuck_cmd_threshold'
        ).get_parameter_value().double_value
        self.stuck_distance_threshold = self.get_parameter(
            'stuck_distance_threshold'
        ).get_parameter_value().double_value
        self.stuck_time_sec = self.get_parameter(
            'stuck_time_sec'
        ).get_parameter_value().double_value

        self.pose = None
        self.last_goal = None
        self.last_cmd = Twist()
        self.cmd_active_since = None
        self.cmd_active_pose = None
        self.hotspots = self._load_hotspots()

        self.status_pub = self.create_publisher(String, 'nav_memory/status', 10)
        self.hotspots_pub = self.create_publisher(String, 'nav_memory/hotspots', 10)

        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_pose, 10)
        self.create_subscription(PoseStamped, '/move_base_simple/goal', self._on_goal, 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(Log, 'rosout', self._on_rosout, 50)

        self.create_timer(1.0, self._tick)
        self.get_logger().info(f"nav_memory_node recording to {self.memory_dir} for map {self.map_info['id']}")
        self._record('node_started', {'map': self.map_info})

    def _make_map_info(self, map_yaml):
        yaml_path = Path(map_yaml).expanduser() if map_yaml else None
        hasher = hashlib.sha256()
        files = []

        if yaml_path and yaml_path.exists():
            yaml_bytes = yaml_path.read_bytes()
            hasher.update(yaml_bytes)
            files.append(str(yaml_path))
            image_path = self._extract_map_image_path(
                yaml_path, yaml_bytes.decode(errors='ignore')
            )
            if image_path and image_path.exists():
                hasher.update(image_path.read_bytes())
                files.append(str(image_path))
            digest = hasher.hexdigest()[:12]
            return {
                'id': f'{yaml_path.stem}_{digest}',
                'yaml': str(yaml_path),
                'files': files,
                'hash': digest,
            }

        hasher.update((map_yaml or 'unknown_map').encode())
        digest = hasher.hexdigest()[:12]
        return {
            'id': f'unknown_{digest}',
            'yaml': map_yaml,
            'files': files,
            'hash': digest,
        }
    @staticmethod
    def _extract_map_image_path(yaml_path, yaml_text):
        for line in yaml_text.splitlines():
            stripped = line.strip()
            if not stripped.startswith('image:'):
                continue
            image_value = stripped.split(':', 1)[1].strip().strip('"').strip("'")
            image_path = Path(image_value).expanduser()
            if not image_path.is_absolute():
                image_path = yaml_path.parent / image_path
            return image_path
        return None

    def _load_hotspots(self):
        if not self.hotspots_path.exists():
            return {}
        try:
            return json.loads(self.hotspots_path.read_text())
        except Exception:
            return {}

    def _save_hotspots(self):
        self.hotspots_path.write_text(
            json.dumps(self.hotspots, ensure_ascii=False, indent=2)
        )

    def _stamp_sec(self):
        now = self.get_clock().now().to_msg()
        return now.sec + now.nanosec * 1e-9

    def _pose_dict(self):
        if self.pose is None:
            return None
        return {
            'x': self.pose.pose.pose.position.x,
            'y': self.pose.pose.pose.position.y,
            'yaw': self._yaw_from_pose(self.pose.pose.pose.orientation),
        }

    def _record(self, event_type, data):
        event = {
            'stamp': self._stamp_sec(),
            'type': event_type,
            'map_id': self.map_info['id'],
            'pose': self._pose_dict(),
            'goal': self.last_goal,
            'data': data,
        }
        with self.events_path.open('a') as f:
            f.write(json.dumps(event, ensure_ascii=False) + '\n')

    def _hotspot_key(self):
        if self.pose is None:
            return None
        x = self.pose.pose.pose.position.x
        y = self.pose.pose.pose.position.y
        qx = round(x / self.hotspot_resolution) * self.hotspot_resolution
        qy = round(y / self.hotspot_resolution) * self.hotspot_resolution
        return f'{qx:.2f},{qy:.2f}'

    def _add_hotspot(self, reason):
        key = self._hotspot_key()
        if key is None:
            return
        item = self.hotspots.setdefault(
            key,
            {'x': float(key.split(',')[0]), 'y': float(key.split(',')[1]), 'count': 0, 'reasons': {}},
        )
        item['count'] += 1
        item['reasons'][reason] = item['reasons'].get(reason, 0) + 1
        self._save_hotspots()

    def _on_pose(self, msg):
        self.pose = msg

    def _on_goal(self, msg):
        yaw = self._yaw_from_pose(msg.pose.orientation)
        self.last_goal = {
            'x': msg.pose.position.x,
            'y': msg.pose.position.y,
            'yaw': yaw,
        }
        self._record('goal_received', self.last_goal)

    def _on_cmd_vel(self, msg):
        self.last_cmd = msg
        active = abs(msg.linear.x) > self.stuck_cmd_threshold

        if active and self.cmd_active_since is None:
            self.cmd_active_since = self._stamp_sec()
            self.cmd_active_pose = self._pose_dict()
        elif not active:
            self.cmd_active_since = None
            self.cmd_active_pose = None

    def _on_rosout(self, msg):
        if msg.name not in ('controller_server', 'bt_navigator', 'planner_server'):
            return

        text = msg.msg
        patterns = {
            'collision_ahead': 'detected collision ahead',
            'failed_progress': 'Failed to make progress',
            'controller_patience': 'Controller patience exceeded',
            'start_occupied': 'Start occupied',
            'goal_failed': 'Goal failed',
        }
        for reason, pattern in patterns.items():
            if pattern in text:
                self._add_hotspot(reason)
                self._record('nav_warning', {'node': msg.name, 'reason': reason, 'message': text})
                return

    def _tick(self):
        self._detect_stuck()
        summary = {
            'map': self.map_info,
            'pose': self._pose_dict(),
            'goal': self.last_goal,
            'cmd_linear_x': self.last_cmd.linear.x,
            'cmd_angular_z': self.last_cmd.angular.z,
            'hotspot_count': len(self.hotspots),
            'top_hotspots': sorted(
                self.hotspots.values(),
                key=lambda x: x['count'],
                reverse=True,
            )[:5],
        }
        self.status_pub.publish(String(data=json.dumps(summary, ensure_ascii=False)))
        self.hotspots_pub.publish(String(data=json.dumps(self.hotspots, ensure_ascii=False)))

    def _detect_stuck(self):
        if self.cmd_active_since is None or self.cmd_active_pose is None:
            return
        if self.pose is None:
            return
        elapsed = self._stamp_sec() - self.cmd_active_since
        if elapsed < self.stuck_time_sec:
            return

        current = self._pose_dict()
        moved = math.hypot(
            current['x'] - self.cmd_active_pose['x'],
            current['y'] - self.cmd_active_pose['y'],
        )
        if moved < self.stuck_distance_threshold:
            self._add_hotspot('stuck')
            self._record(
                'stuck_detected',
                {
                    'elapsed_sec': elapsed,
                    'moved_m': moved,
                    'cmd_linear_x': self.last_cmd.linear.x,
                    'cmd_angular_z': self.last_cmd.angular.z,
                },
            )
            self.cmd_active_since = self._stamp_sec()
            self.cmd_active_pose = current

    @staticmethod
    def _yaw_from_pose(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = NavMemoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
