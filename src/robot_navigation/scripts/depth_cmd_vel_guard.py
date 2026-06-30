#!/usr/bin/env python3

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class DepthCmdVelGuard(Node):
    def __init__(self):
        super().__init__('depth_cmd_vel_guard')
        self.declare_parameter('cmd_vel_in_topic', '/cmd_vel_guard_in')
        self.declare_parameter('cmd_vel_out_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/camera/scan')
        self.declare_parameter('virtual_obstacles_topic', '/virtual_obstacles')
        self.declare_parameter('front_angle_deg', 28.0)
        self.declare_parameter('stop_distance_m', 0.10)
        self.declare_parameter('slow_distance_m', 0.70)
        self.declare_parameter('clear_after_sec', 0.6)
        self.declare_parameter('min_valid_range_m', 0.45)
        self.declare_parameter('max_mark_range_m', 0.75)
        self.declare_parameter('max_virtual_points', 16)
        self.declare_parameter('linear_accel_limit_mps2', 0.35)
        self.declare_parameter('linear_decel_limit_mps2', 0.45)
        self.declare_parameter('angular_accel_limit_radps2', 1.4)

        self.front_angle = math.radians(self.get_parameter('front_angle_deg').value)
        self.stop_distance = float(self.get_parameter('stop_distance_m').value)
        self.slow_distance = float(self.get_parameter('slow_distance_m').value)
        self.clear_after = Duration(seconds=float(self.get_parameter('clear_after_sec').value))
        self.min_valid_range = float(self.get_parameter('min_valid_range_m').value)
        self.max_mark_range = float(self.get_parameter('max_mark_range_m').value)
        self.max_virtual_points = int(self.get_parameter('max_virtual_points').value)
        self.linear_accel_limit = float(self.get_parameter('linear_accel_limit_mps2').value)
        self.linear_decel_limit = float(self.get_parameter('linear_decel_limit_mps2').value)
        self.angular_accel_limit = float(self.get_parameter('angular_accel_limit_radps2').value)

        cmd_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        scan_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.pub_cmd = self.create_publisher(Twist, self.get_parameter('cmd_vel_out_topic').value, cmd_qos)
        cloud_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub_cloud = self.create_publisher(
            PointCloud2, self.get_parameter('virtual_obstacles_topic').value, cloud_qos
        )
        self.create_subscription(Twist, self.get_parameter('cmd_vel_in_topic').value, self._cmd_cb, cmd_qos)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value, self._scan_cb, scan_qos)

        self.closest_front = math.inf
        self.last_obstacle_time = None
        self.last_scan_stamp = None
        self.last_block_log = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.last_linear_x = 0.0
        self.last_angular_z = 0.0
        self.get_logger().info(
            f'Depth cmd_vel guard active: stop<={self.stop_distance:.2f}m, '
            f'slow<={self.slow_distance:.2f}m, front=+/-{math.degrees(self.front_angle):.1f}deg'
        )

    def _scan_cb(self, msg: LaserScan):
        closest = math.inf
        points = []
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and self.min_valid_range <= r <= self.max_mark_range:
                if abs(angle) <= self.front_angle:
                    closest = min(closest, r)
                    if r <= self.slow_distance:
                        points.append((r * math.cos(angle), r * math.sin(angle), 0.0))
            angle += msg.angle_increment

        self.closest_front = closest
        self.last_scan_stamp = self.get_clock().now()
        if math.isfinite(closest) and closest <= self.slow_distance:
            self.last_obstacle_time = self.last_scan_stamp

        if points:
            if len(points) > self.max_virtual_points:
                step = max(1, len(points) // self.max_virtual_points)
                points = points[::step][: self.max_virtual_points]
            cloud = point_cloud2.create_cloud_xyz32(msg.header, points)
            self.pub_cloud.publish(cloud)

    def _has_recent_front_obstacle(self):
        now = self.get_clock().now()
        if self.last_obstacle_time is None:
            return False
        if now - self.last_obstacle_time > self.clear_after:
            return False
        return math.isfinite(self.closest_front)

    def _cmd_cb(self, msg: Twist):
        out = Twist()
        out.linear.x = msg.linear.x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = msg.angular.z

        if msg.linear.x > 0.0 and self._has_recent_front_obstacle():
            if self.closest_front <= self.stop_distance:
                out.linear.x = 0.0
                out.angular.z = 0.0
                self._log_block('stop')
            elif self.closest_front <= self.slow_distance:
                scale = max(0.25, (self.closest_front - self.stop_distance) /
                            max(0.01, self.slow_distance - self.stop_distance))
                out.linear.x = min(out.linear.x, msg.linear.x * scale)
                self._log_block('slow')

        out.linear.x = self._limit_axis(
            current=self.last_linear_x,
            target=out.linear.x,
            accel_limit=self.linear_accel_limit,
            decel_limit=self.linear_decel_limit,
            dt=self._dt_sec(),
        )
        out.angular.z = self._limit_axis(
            current=self.last_angular_z,
            target=out.angular.z,
            accel_limit=self.angular_accel_limit,
            decel_limit=self.angular_accel_limit,
            dt=self._last_dt,
        )
        self.last_linear_x = out.linear.x
        self.last_angular_z = out.angular.z
        self.pub_cmd.publish(out)

    def _dt_sec(self):
        now = self.get_clock().now()
        dt = (now - self.last_cmd_time).nanoseconds * 1e-9
        self.last_cmd_time = now
        self._last_dt = max(0.001, min(0.25, dt))
        return self._last_dt

    @staticmethod
    def _limit_axis(current, target, accel_limit, decel_limit, dt):
        if target > current:
            max_step = abs(accel_limit) * dt
            return min(target, current + max_step)
        max_step = abs(decel_limit) * dt
        return max(target, current - max_step)

    def _log_block(self, mode):
        now = time.monotonic()
        if now - self.last_block_log < 1.0:
            return
        self.last_block_log = now
        self.get_logger().warning(
            f'depth {mode}: front obstacle at {self.closest_front:.2f}m, limiting forward cmd'
        )


def main():
    rclpy.init()
    node = DepthCmdVelGuard()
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
