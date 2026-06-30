#!/usr/bin/env python3
import rclpy
import math
import copy
from collections import deque
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

RING_ARTIFACT_MIN_RANGE = 0.55
RING_ARTIFACT_MAX_RANGE = 1.45
RING_ARTIFACT_WINDOW = 5
RING_ARTIFACT_MIN_NEIGHBORS = 6
RING_ARTIFACT_MAX_SPREAD = 0.060
RING_ARTIFACT_GLOBAL_BIN_SIZE = 0.04
RING_ARTIFACT_GLOBAL_MIN_POINTS = 24
RING_ARTIFACT_GLOBAL_SECTORS = 16
RING_ARTIFACT_GLOBAL_MIN_SECTORS = 7

# 유리/반사면 등에서 스캔마다 거리값이 들쭉날쭉 튀는 것을 잡기 위한
# 빔(각도 인덱스)별 시간축 median 필터. 정지 장애물은 그대로 통과하고,
# 1~2회성 flicker만 가운데값으로 눌러준다.
TEMPORAL_FILTER_WINDOW = 5

# 라이다 마운트/케이블에 의한 자기반사 사각지대 (실측 확인: 해당 방향엔 실제 물체 없음)
DEAD_ZONE_DEG_RANGES = [(-113.0, -68.0)]

class ScanRelay(Node):
    def __init__(self):
        super().__init__('scan_relay')
        sub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        # SLAM/rf2o는 센서 스트림 성격상 BEST_EFFORT가 맞고, AMCL은 RELIABLE을
        # 요구할 수 있으므로 토픽을 분리한다.
        localization_reliable_pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.localization_pub = self.create_publisher(LaserScan, '/scan_localization', pub_qos)
        self.localization_reliable_pub = self.create_publisher(
            LaserScan, '/scan_localization_reliable', localization_reliable_pub_qos)
        self.pub = self.create_publisher(LaserScan, '/scan_reliable', pub_qos)
        self.filtered_pub = self.create_publisher(LaserScan, '/scan_filtered', pub_qos)
        self.create_subscription(LaserScan, '/scan', self.cb, sub_qos)
        self.history = None
        self.get_logger().info(
            'scan_relay ready: /scan(BE) -> /scan_localization(BE), '
            '/scan_localization_reliable(RELIABLE), /scan_reliable(BE), /scan_filtered(BE)'
        )

    def cb(self, msg):
        ranges = self.sanitize_ranges(msg.ranges, msg.range_min, msg.range_max)
        ranges = self.apply_temporal_filter(ranges)
        ranges = self.remove_ring_artifacts(ranges)
        ranges = self.mask_dead_zones(ranges, msg.angle_min, msg.angle_increment)

        localization_msg = copy.deepcopy(msg)
        localization_msg.ranges = ranges
        self.localization_pub.publish(localization_msg)
        self.localization_reliable_pub.publish(copy.deepcopy(localization_msg))

        msg.ranges = ranges
        filtered_msg = copy.deepcopy(msg)
        self.pub.publish(msg)
        self.filtered_pub.publish(filtered_msg)

    def apply_temporal_filter(self, ranges):
        n = len(ranges)
        if self.history is None or len(self.history) != n:
            self.history = [deque(maxlen=TEMPORAL_FILTER_WINDOW) for _ in range(n)]

        out = list(ranges)
        for i, r in enumerate(ranges):
            hist = self.history[i]
            hist.append(r)
            if len(hist) < TEMPORAL_FILTER_WINDOW:
                continue
            out[i] = sorted(hist)[len(hist) // 2]
        return out

    def mask_dead_zones(self, ranges, angle_min, angle_increment):
        if not DEAD_ZONE_DEG_RANGES or angle_increment == 0:
            return ranges
        masked = list(ranges)
        for i in range(len(masked)):
            angle_deg = math.degrees(angle_min + i * angle_increment)
            for lo, hi in DEAD_ZONE_DEG_RANGES:
                if lo <= angle_deg <= hi:
                    masked[i] = math.inf
                    break
        return masked

    def sanitize_ranges(self, ranges, range_min, range_max):
        return [
            math.inf
            if (not math.isfinite(r) or r <= 0.0 or r < range_min or r > range_max)
            else r
            for r in ranges
        ]

    def remove_ring_artifacts(self, ranges):
        locally_filtered = self.remove_local_ring_artifacts(ranges)
        return self.remove_global_ring_artifacts(locally_filtered)

    def remove_local_ring_artifacts(self, ranges):
        filtered = list(ranges)
        size = len(ranges)
        if size == 0:
            return filtered

        for i, r in enumerate(ranges):
            if not (RING_ARTIFACT_MIN_RANGE <= r <= RING_ARTIFACT_MAX_RANGE):
                continue

            neighbors = []
            for offset in range(-RING_ARTIFACT_WINDOW, RING_ARTIFACT_WINDOW + 1):
                if offset == 0:
                    continue
                neighbor = ranges[(i + offset) % size]
                if RING_ARTIFACT_MIN_RANGE <= neighbor <= RING_ARTIFACT_MAX_RANGE:
                    neighbors.append(neighbor)

            if len(neighbors) < RING_ARTIFACT_MIN_NEIGHBORS:
                continue

            local_ranges = neighbors + [r]
            if max(local_ranges) - min(local_ranges) <= RING_ARTIFACT_MAX_SPREAD:
                filtered[i] = math.inf

        return filtered

    def remove_global_ring_artifacts(self, ranges):
        filtered = list(ranges)
        size = len(ranges)
        if size == 0:
            return filtered

        bins = {}
        for i, r in enumerate(ranges):
            if not (RING_ARTIFACT_MIN_RANGE <= r <= RING_ARTIFACT_MAX_RANGE):
                continue

            key = int(round(r / RING_ARTIFACT_GLOBAL_BIN_SIZE))
            sector = min(
                RING_ARTIFACT_GLOBAL_SECTORS - 1,
                int(i * RING_ARTIFACT_GLOBAL_SECTORS / size),
            )
            bucket = bins.setdefault(key, {"indices": [], "sectors": set()})
            bucket["indices"].append(i)
            bucket["sectors"].add(sector)

        for bucket in bins.values():
            if (
                len(bucket["indices"]) >= RING_ARTIFACT_GLOBAL_MIN_POINTS
                and len(bucket["sectors"]) >= RING_ARTIFACT_GLOBAL_MIN_SECTORS
            ):
                for i in bucket["indices"]:
                    filtered[i] = math.inf

        return filtered

def main():
    rclpy.init()
    rclpy.spin(ScanRelay())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
