#!/usr/bin/env python3

import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener


class WaitForLocalization(Node):
    def __init__(self):
        super().__init__('wait_for_localization')

        # auto_localizer_node의 수렴 판정 기준과 동일하게 맞춤. 전역 위치추정이
        # 막 시작돼서 파티클이 지도 전체에 흩어진 상태이거나, 저장된 이전
        # 위치가 실제와 달라서 틀린 곳에 확신해버린 상태에서는 amcl_pose가
        # 받아지긴 했어도 covariance가 크거나(혹은 틀린 곳에서 낮게 잡힘) -
        # 후자는 막을 수 없지만 전자(미수렴)는 covariance로 걸러낼 수 있음.
        self.declare_parameter('xy_covariance_ok', 0.20)
        self.declare_parameter('yaw_covariance_ok', 0.15)
        # 한 번의 낮은 covariance 표본만으로 통과시키지 않고, 연속으로
        # 이 횟수만큼 수렴 기준을 만족해야 진짜로 안정된 것으로 판단.
        self.declare_parameter('consecutive_required', 3)

        self.xy_covariance_ok = self.get_parameter('xy_covariance_ok').get_parameter_value().double_value
        self.yaw_covariance_ok = self.get_parameter('yaw_covariance_ok').get_parameter_value().double_value
        self.consecutive_required = self.get_parameter('consecutive_required').get_parameter_value().integer_value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.initialpose_seen = False
        self.consecutive_converged = 0
        self.last_pose = None
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._initialpose_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_pose_cb, 10)

    def _initialpose_cb(self, _msg):
        self.initialpose_seen = True

    def _amcl_pose_cb(self, msg):
        self.last_pose = msg
        cov_x = msg.pose.covariance[0]
        cov_y = msg.pose.covariance[7]
        cov_yaw = msg.pose.covariance[35]
        if cov_x <= self.xy_covariance_ok and cov_y <= self.xy_covariance_ok and cov_yaw <= self.yaw_covariance_ok:
            self.consecutive_converged += 1
        else:
            self.consecutive_converged = 0

    def is_converged(self):
        return self.consecutive_converged >= self.consecutive_required


def main():
    rclpy.init()
    node = WaitForLocalization()
    node.get_logger().info(
        'Waiting for /initialpose and converged AMCL localization '
        '(amcl_pose covariance below threshold for several consecutive samples) '
        'before starting Nav2 navigation servers.'
    )

    last_log_time = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            ready = (
                node.initialpose_seen
                and node.is_converged()
                and node.tf_buffer.can_transform(
                    'map',
                    'base_footprint',
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.2),
                )
            )
            if ready:
                node.get_logger().info(
                    'AMCL localization converged and map -> base_footprint TF is available. '
                    'Starting Nav2 navigation servers.'
                )
                return 0

            now = time.monotonic()
            if node.last_pose is not None and now - last_log_time > 3.0:
                last_log_time = now
                cov_x = node.last_pose.pose.covariance[0]
                cov_y = node.last_pose.pose.covariance[7]
                cov_yaw = node.last_pose.pose.covariance[35]
                node.get_logger().info(
                    f'Still waiting for localization to converge: '
                    f'cov_x={cov_x:.3f} cov_y={cov_y:.3f} cov_yaw={cov_yaw:.3f} '
                    f'(need <= {node.xy_covariance_ok:.2f}/{node.xy_covariance_ok:.2f}/{node.yaw_covariance_ok:.2f}, '
                    f'{node.consecutive_converged}/{node.consecutive_required} consecutive)'
                )
            time.sleep(0.3)
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 1


if __name__ == '__main__':
    sys.exit(main())
