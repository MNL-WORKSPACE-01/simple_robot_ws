#!/usr/bin/env python3
import hashlib
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Empty


class AutoLocalizerNode(Node):
    def __init__(self):
        super().__init__('auto_localizer_node')

        self.declare_parameter('map_yaml', '')
        self.declare_parameter('memory_dir', '/home/tesla/simple_robot_ws/nav_memory')
        self.declare_parameter('startup_delay_sec', 4.0)
        self.declare_parameter('republish_count', 5)
        self.declare_parameter('republish_period_sec', 0.5)
        self.declare_parameter('save_period_sec', 2.0)
        self.declare_parameter('restore_saved_pose', True)
        self.declare_parameter('save_last_pose', True)
        self.declare_parameter('xy_covariance_ok', 0.20)
        self.declare_parameter('yaw_covariance_ok', 0.15)
        self.declare_parameter('call_global_localization_if_no_pose', True)
        self.declare_parameter('enable_discovery_motion', False)
        self.declare_parameter('discovery_speed', 0.18)
        self.declare_parameter('discovery_angular_z', 0.45)
        self.declare_parameter('discovery_duration_sec', 6.0)

        self.map_info = self._make_map_info(
            self.get_parameter('map_yaml').get_parameter_value().string_value
        )
        base_dir = Path(
            self.get_parameter('memory_dir').get_parameter_value().string_value
        )
        self.memory_dir = base_dir / self.map_info['id']
        self.memory_dir.mkdir(parents=True, exist_ok=True)
        self.last_pose_path = self.memory_dir / 'last_pose.json'

        self.startup_delay_sec = self.get_parameter(
            'startup_delay_sec'
        ).get_parameter_value().double_value
        self.republish_count = self.get_parameter(
            'republish_count'
        ).get_parameter_value().integer_value
        self.republish_period_sec = self.get_parameter(
            'republish_period_sec'
        ).get_parameter_value().double_value
        self.save_period_sec = self.get_parameter(
            'save_period_sec'
        ).get_parameter_value().double_value
        self.restore_saved_pose = self.get_parameter(
            'restore_saved_pose'
        ).get_parameter_value().bool_value
        self.save_last_pose = self.get_parameter(
            'save_last_pose'
        ).get_parameter_value().bool_value
        self.xy_covariance_ok = self.get_parameter(
            'xy_covariance_ok'
        ).get_parameter_value().double_value
        self.yaw_covariance_ok = self.get_parameter(
            'yaw_covariance_ok'
        ).get_parameter_value().double_value
        self.call_global_if_no_pose = self.get_parameter(
            'call_global_localization_if_no_pose'
        ).get_parameter_value().bool_value
        self.enable_discovery_motion = self.get_parameter(
            'enable_discovery_motion'
        ).get_parameter_value().bool_value
        self.discovery_speed = self.get_parameter(
            'discovery_speed'
        ).get_parameter_value().double_value
        self.discovery_angular_z = self.get_parameter(
            'discovery_angular_z'
        ).get_parameter_value().double_value
        self.discovery_duration_sec = self.get_parameter(
            'discovery_duration_sec'
        ).get_parameter_value().double_value

        self.pose = None
        self.restored = False
        self.global_localization_called = False
        self.discovery_until = None

        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10
        )
        self.cmd_pub = (
            self.create_publisher(Twist, 'cmd_vel', 10)
            if self.enable_discovery_motion
            else None
        )
        self.status_pub = self.create_publisher(String, 'auto_localizer/status', 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_pose, 10)

        self.global_localization_client = self.create_client(
            Empty, 'reinitialize_global_localization'
        )

        self.start_time = self._stamp_sec()
        self.last_save_time = 0.0
        self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f"auto_localizer_node using map {self.map_info['id']} and {self.last_pose_path}"
        )

    def _tick(self):
        now = self._stamp_sec()
        if now - self.start_time < self.startup_delay_sec:
            self._publish_status('waiting_startup_delay')
            return

        if not self.restored:
            saved = self._load_last_pose() if self.restore_saved_pose else None
            if saved:
                self._publish_saved_initial_pose(saved)
                self.restored = True
                self._publish_status('restored_saved_pose')
            elif self.call_global_if_no_pose and not self.global_localization_called:
                self._call_global_localization()
                self.global_localization_called = True
                if self.enable_discovery_motion:
                    self.discovery_until = now + self.discovery_duration_sec
                self._publish_status('global_localization_started')
            else:
                self._publish_status('no_saved_pose')

        if self.discovery_until is not None:
            if now < self.discovery_until:
                cmd = Twist()
                cmd.linear.x = self.discovery_speed
                cmd.angular.z = self.discovery_angular_z
                self.cmd_pub.publish(cmd)
            else:
                self.cmd_pub.publish(Twist())
                self.discovery_until = None

        if self.save_last_pose and self.pose and now - self.last_save_time >= self.save_period_sec:
            self.last_save_time = now
            if self._pose_covariance_ok(self.pose):
                self._save_last_pose(self.pose)

        self._publish_status('localized' if self._localized() else 'localizing')

    def _on_pose(self, msg):
        self.pose = msg

    def _publish_saved_initial_pose(self, saved):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = saved['x']
        msg.pose.pose.position.y = saved['y']
        msg.pose.pose.position.z = 0.0
        qz, qw = self._yaw_to_quat(saved['yaw'])
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        cov = [0.0] * 36
        cov[0] = max(saved.get('cov_x', 0.10), 0.05)
        cov[7] = max(saved.get('cov_y', 0.10), 0.05)
        cov[35] = max(saved.get('cov_yaw', 0.10), 0.05)
        msg.pose.covariance = cov

        for _ in range(max(1, self.republish_count)):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initial_pose_pub.publish(msg)
            time.sleep(self.republish_period_sec)

        self.get_logger().info(
            f"Published saved initial pose x={saved['x']:.2f}, y={saved['y']:.2f}, yaw={saved['yaw']:.2f}"
        )

    def _call_global_localization(self):
        if not self.global_localization_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('/reinitialize_global_localization service not available')
            return
        self.global_localization_client.call_async(Empty.Request())
        self.get_logger().warn(
            'No saved pose for this map. Called AMCL global localization.'
        )

    def _load_last_pose(self):
        if not self.last_pose_path.exists():
            return None
        try:
            data = json.loads(self.last_pose_path.read_text())
        except Exception:
            return None
        if data.get('map_id') != self.map_info['id']:
            return None
        return data

    def _save_last_pose(self, msg):
        q = msg.pose.pose.orientation
        data = {
            'map_id': self.map_info['id'],
            'stamp': self._stamp_sec(),
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'yaw': self._yaw_from_quat(q),
            'cov_x': msg.pose.covariance[0],
            'cov_y': msg.pose.covariance[7],
            'cov_yaw': msg.pose.covariance[35],
        }
        self.last_pose_path.write_text(json.dumps(data, ensure_ascii=False, indent=2))

    def _localized(self):
        return self.pose is not None and self._pose_covariance_ok(self.pose)

    def _pose_covariance_ok(self, msg):
        return bool(
            msg.pose.covariance[0] <= self.xy_covariance_ok
            and msg.pose.covariance[7] <= self.xy_covariance_ok
            and msg.pose.covariance[35] <= self.yaw_covariance_ok
        )

    def _publish_status(self, state):
        payload = {
            'state': state,
            'map': self.map_info,
            'last_pose_file': str(self.last_pose_path),
            'has_saved_pose': self.last_pose_path.exists(),
            'localized': self._localized(),
            'pose': self._pose_to_dict(self.pose) if self.pose else None,
        }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _pose_to_dict(self, msg):
        return {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'yaw': self._yaw_from_quat(msg.pose.pose.orientation),
            'cov_x': msg.pose.covariance[0],
            'cov_y': msg.pose.covariance[7],
            'cov_yaw': msg.pose.covariance[35],
        }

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
            return {'id': f'{yaml_path.stem}_{digest}', 'yaml': str(yaml_path), 'files': files, 'hash': digest}
        hasher.update((map_yaml or 'unknown_map').encode())
        digest = hasher.hexdigest()[:12]
        return {'id': f'unknown_{digest}', 'yaml': map_yaml, 'files': files, 'hash': digest}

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

    def _stamp_sec(self):
        now = self.get_clock().now().to_msg()
        return now.sec + now.nanosec * 1e-9

    @staticmethod
    def _yaw_to_quat(yaw):
        return math.sin(yaw / 2.0), math.cos(yaw / 2.0)

    @staticmethod
    def _yaw_from_quat(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = AutoLocalizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
