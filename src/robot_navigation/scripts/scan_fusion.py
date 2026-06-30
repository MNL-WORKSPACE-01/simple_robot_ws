#!/usr/bin/env python3

import copy
import math
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


CAMERA_SCAN_MAX_AGE = 0.5

def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class ScanFusion(Node):
    def __init__(self):
        super().__init__('scan_fusion')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_scan = None
        self.last_tf_warn_time = self.get_clock().now()

        reliable_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        best_effort_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.pub = self.create_publisher(LaserScan, '/scan_localization_fused', reliable_qos)
        self.create_subscription(LaserScan, '/scan_localization', self._lidar_cb, reliable_qos)
        self.create_subscription(LaserScan, '/camera/scan', self._camera_cb, best_effort_qos)
        self.get_logger().info(
            'scan_fusion ready: /scan_localization + /camera/scan -> /scan_localization_fused'
        )

    def _camera_cb(self, msg):
        self.camera_scan = msg

    def _lidar_cb(self, lidar):
        fused = copy.deepcopy(lidar)
        fused.ranges = [
            r if math.isfinite(r) and fused.range_min <= r <= fused.range_max else math.inf
            for r in fused.ranges
        ]

        camera = self.camera_scan
        if camera is None or not camera.header.frame_id:
            self.pub.publish(fused)
            return

        now = self.get_clock().now()
        camera_stamp = rclpy.time.Time.from_msg(camera.header.stamp)
        if (now - camera_stamp).nanoseconds * 1e-9 > CAMERA_SCAN_MAX_AGE:
            self.pub.publish(fused)
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                fused.header.frame_id,
                camera.header.frame_id,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.02),
            )
        except TransformException as exc:
            if (now - self.last_tf_warn_time).nanoseconds * 1e-9 > 5.0:
                self.get_logger().warning(
                    f'Using lidar-only localization scan; cannot transform camera scan: {exc}'
                )
                self.last_tf_warn_time = now
            self.pub.publish(fused)
            return

        self._merge_camera_scan(fused, camera, transform)
        self.pub.publish(fused)

    def _merge_camera_scan(self, fused, camera, transform):
        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        yaw = yaw_from_quaternion(transform.transform.rotation)
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        fused_size = len(fused.ranges)

        for i, r in enumerate(camera.ranges):
            if not math.isfinite(r) or r < camera.range_min or r > camera.range_max:
                continue

            angle = camera.angle_min + i * camera.angle_increment
            sx = r * math.cos(angle)
            sy = r * math.sin(angle)

            txp = cos_yaw * sx - sin_yaw * sy + tx
            typ = sin_yaw * sx + cos_yaw * sy + ty
            tr = math.hypot(txp, typ)
            if tr < fused.range_min or tr > fused.range_max:
                continue

            ta = math.atan2(typ, txp)
            index = int(round((ta - fused.angle_min) / fused.angle_increment))
            if 0 <= index < fused_size and tr < fused.ranges[index]:
                fused.ranges[index] = tr


def main():
    rclpy.init()
    node = ScanFusion()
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
