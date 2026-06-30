#!/usr/bin/env python3

import math
from typing import Optional

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan


class DepthToScanRoi(Node):
    def __init__(self) -> None:
        super().__init__('depth_to_scan_roi')

        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/depth/camera_info')
        self.declare_parameter('scan_topic', '/camera/scan')
        self.declare_parameter('scan_frame_id', 'camera_link')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('range_min', 0.35)
        self.declare_parameter('range_max', 2.5)
        self.declare_parameter('roi_top_ratio', 0.35)
        self.declare_parameter('roi_bottom_ratio', 0.80)
        self.declare_parameter('column_step', 6)
        self.declare_parameter('row_step', 4)
        self.declare_parameter('min_valid_pixels', 3)
        self.declare_parameter('range_percentile', 25.0)
        self.declare_parameter('stamp_offset_sec', 0.0)

        self._fx: Optional[float] = None
        self._cx: Optional[float] = None
        self._last_publish_time = self.get_clock().now()
        self._last_camera_info_time = None
        self._last_depth_rx_time = None
        self._reported_encoding = False
        self._last_empty_scan_report_time = self.get_clock().now()

        scan_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )
        camera_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        self._pub = self.create_publisher(
            LaserScan,
            self.get_parameter('scan_topic').value,
            scan_qos,
        )
        self.create_subscription(
            CameraInfo,
            self.get_parameter('camera_info_topic').value,
            self._camera_info_cb,
            camera_qos,
        )
        self.create_subscription(
            Image,
            self.get_parameter('depth_topic').value,
            self._depth_cb,
            camera_qos,
        )
        self.create_timer(2.0, self._watchdog_cb)

    def _watchdog_cb(self) -> None:
        now = self.get_clock().now()
        if self._last_camera_info_time is None:
            self.get_logger().warning('Waiting for camera_info; /camera/scan cannot be published yet', throttle_duration_sec=10.0)
        if self._last_depth_rx_time is None:
            self.get_logger().warning('Waiting for depth image; /camera/scan cannot be published yet', throttle_duration_sec=10.0)
            return
        age = (now - self._last_depth_rx_time).nanoseconds / 1e9
        if age > 2.0:
            self.get_logger().warning(f'Depth image stale for {age:.1f}s; /camera/scan is not being updated', throttle_duration_sec=5.0)

    def _camera_info_cb(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0.0:
            self._fx = float(msg.k[0])
            self._cx = float(msg.k[2])
            self._last_camera_info_time = self.get_clock().now()

    def _depth_view_and_scale(self, msg: Image) -> Optional[tuple[np.ndarray, float]]:
        if msg.encoding in ('16UC1', 'mono16', 'Y11', 'Y10'):
            dtype = np.dtype('<u2' if not msg.is_bigendian else '>u2')
            scale = 0.001
        elif msg.encoding == '32FC1':
            dtype = np.dtype('<f4' if not msg.is_bigendian else '>f4')
            scale = 1.0
        else:
            self.get_logger().warning(f'Unsupported depth encoding: {msg.encoding}', throttle_duration_sec=5.0)
            return None

        if msg.step < msg.width * dtype.itemsize:
            return None

        raw = np.frombuffer(msg.data, dtype=dtype)
        if msg.step == msg.width * dtype.itemsize:
            depth = raw.reshape(msg.height, msg.width)
        else:
            row_items = msg.step // dtype.itemsize
            depth = raw.reshape(msg.height, row_items)[:, :msg.width]

        return depth, scale

    def _depth_cb(self, msg: Image) -> None:
        self._last_depth_rx_time = self.get_clock().now()
        if self._fx is None or self._cx is None:
            return

        now = self._last_depth_rx_time
        publish_rate = float(self.get_parameter('publish_rate').value)
        if publish_rate > 0.0 and (now - self._last_publish_time).nanoseconds < (1e9 / publish_rate):
            return
        self._last_publish_time = now

        if not self._reported_encoding:
            self.get_logger().info(f'Depth input: {msg.width}x{msg.height} {msg.encoding} step={msg.step}')
            self._reported_encoding = True

        depth_info = self._depth_view_and_scale(msg)
        if depth_info is None:
            return
        depth, scale = depth_info

        range_min = float(self.get_parameter('range_min').value)
        range_max = float(self.get_parameter('range_max').value)
        raw_min = range_min / scale
        raw_max = range_max / scale
        top = max(0, min(msg.height - 1, int(msg.height * float(self.get_parameter('roi_top_ratio').value))))
        bottom = max(top + 1, min(msg.height, int(msg.height * float(self.get_parameter('roi_bottom_ratio').value))))
        col_step = max(1, int(self.get_parameter('column_step').value))
        row_step = max(1, int(self.get_parameter('row_step').value))
        min_valid = max(1, int(self.get_parameter('min_valid_pixels').value))
        percentile = float(self.get_parameter('range_percentile').value)

        columns = list(range(0, msg.width, col_step))
        if columns[-1] != msg.width - 1:
            columns.append(msg.width - 1)

        ranges = []
        angles = []
        roi = depth[top:bottom:row_step, :]
        for col in columns:
            samples = roi[:, col]
            if np.issubdtype(samples.dtype, np.floating):
                valid = samples[np.isfinite(samples) & (samples >= raw_min) & (samples <= raw_max)]
            else:
                valid = samples[(samples >= raw_min) & (samples <= raw_max)]
            if valid.size < min_valid:
                ranges.append(math.inf)
            else:
                ranges.append(float(np.percentile(valid, percentile)) * scale)

            # Optical frame x is right, z is forward. Publish as camera_link LaserScan:
            # x forward, y left, so left angle is positive.
            x_right = (col - self._cx) / self._fx
            angles.append(math.atan2(-x_right, 1.0))

        order = np.argsort(angles)
        sorted_angles = [angles[i] for i in order]
        sorted_ranges = [ranges[i] for i in order]
        finite_ranges = [r for r in sorted_ranges if math.isfinite(r)]
        if not finite_ranges:
            report_age = (now - self._last_empty_scan_report_time).nanoseconds / 1e9
            if report_age >= 5.0:
                roi_nonzero = roi[roi > 0]
                if roi_nonzero.size:
                    roi_m = roi_nonzero.astype(np.float32) * scale
                    self.get_logger().warning(
                        'Depth ROI produced no finite scan ranges: '
                        f'nonzero={roi_nonzero.size}, min={float(np.min(roi_m)):.2f}m, '
                        f'p50={float(np.percentile(roi_m, 50)):.2f}m, '
                        f'p95={float(np.percentile(roi_m, 95)):.2f}m, '
                        f'filter=[{range_min:.2f},{range_max:.2f}]m'
                    )
                else:
                    self.get_logger().warning('Depth ROI produced no finite scan ranges: ROI has no nonzero depth pixels')
                self._last_empty_scan_report_time = now

        scan = LaserScan()
        stamp_offset = float(self.get_parameter('stamp_offset_sec').value)
        scan.header.stamp = (now + Duration(seconds=stamp_offset)).to_msg()
        scan.header.frame_id = str(self.get_parameter('scan_frame_id').value)
        scan.angle_min = float(sorted_angles[0])
        scan.angle_max = float(sorted_angles[-1])
        scan.angle_increment = (
            (scan.angle_max - scan.angle_min) / max(1, len(sorted_angles) - 1)
        )
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / publish_rate if publish_rate > 0.0 else 0.1
        scan.range_min = range_min
        scan.range_max = range_max
        scan.ranges = sorted_ranges
        scan.intensities = []
        self._pub.publish(scan)


def main() -> None:
    rclpy.init()
    node = DepthToScanRoi()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
