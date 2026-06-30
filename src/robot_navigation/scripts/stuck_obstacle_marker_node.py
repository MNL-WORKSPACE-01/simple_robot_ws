#!/usr/bin/env python3
"""stuck_obstacle_marker_node.py
================================
라이다에 안 잡히는 장애물(낮은 턱, 바퀴에 걸리는 케이블 등)에 바퀴가
막혀서 명령은 내려가는데 실제로는 못 움직이는 상태를 감지하고, 그 위치를
코스트맵에 "보이는" 장애물로 임시 주입한다.

왜 필요한가
-----------
코스트맵은 라이다 스캔(/scan_filtered)에서만 장애물을 채우기 때문에,
라이다가 못 보는 장애물은 코스트맵에 영원히 나타나지 않는다. 그러면
Nav2의 progress_checker가 "헛돌고 있음"을 감지해 코스트맵을 클리어하고
재계획해도, 플래너는 "여전히 똑같이 최적"이라고 판단해서 같은 경로를
또 고를 수 있다 (코스트맵엔 막혔다는 증거가 전혀 없으므로).

"실제로 움직였는가"는 /wheel_odom(엔코더) 하나만으로는 부족하다 - 바퀴가
장애물에 걸려 헛돌면(슬립) 엔코더 틱은 계속 찍히므로 /wheel_odom은
"움직이고 있다"고 잘못 보고할 수 있다. 그래서 라이다 스캔매칭 기반
/odom_rf2o(실제 이동량, rf2o_laser_odometry)를 우선 신뢰하고, 그게
오래돼서(stale) 못 쓸 때만 /wheel_odom으로 대체한다.

발행된 가상 장애물은 이 노드가 살아있는 동안(=한 번의 Nav2 주행 세션)
계속 유지된다 - 한 번 찍고 끝내는 게 아니라, 감지된 위치들을 리스트로
쌓아두고 매 tick마다 전부 다시 발행한다. observation_persistence는
짧게(republish 주기보다 살짝 길게)만 잡아도 충분하고, 세션 내내 유지되는
건 이 "계속 재발행" 쪽이 책임진다. 같은 자리 근처(dedupe_radius_m
이내)는 중복으로 안 쌓는다.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


class StuckObstacleMarkerNode(Node):
    def __init__(self):
        super().__init__('stuck_obstacle_marker_node')

        self.declare_parameter('cmd_speed_threshold', 0.03)     # m/s, 이 이상 명령해야 "움직이려 한다"로 간주
        self.declare_parameter('reverse_cmd_speed_threshold', 0.015)
        self.declare_parameter('odom_speed_threshold', 0.035)   # m/s, 이 미만이면 "실제로 안 움직임"
        self.declare_parameter('rf2o_stale_sec', 0.5)           # /odom_rf2o가 이보다 오래되면 못 믿고 /wheel_odom으로 대체
        # 후진 복구 뒤 전진을 다시 시도했는데도 눈에 띄게 오래 못 움직일 때만
        # 마킹한다. 짧은 가속 램프업/방향 전환 지연은 장애물로 보지 않는다.
        self.declare_parameter('stuck_time_sec', 1.8)
        self.declare_parameter('reverse_context_timeout_sec', 4.0)
        # 로봇 중심(base_footprint)에서 진행방향으로 띄워서 찍을 거리.
        # footprint가 중심에서 ±0.17m이고, inflation_radius가 0.30m라서,
        # 오프셋이 footprint_반장축 + inflation_radius(0.17+0.30=0.47m)보다
        # 작으면 마킹한 장애물의 inflation 비용이 로봇 자기 발까지 닿아서
        # BackUp 자체 충돌검사("Collision Ahead")와 재계획("Start occupied")이
        # 자기 자신 때문에 막히는 자기충돌 버그가 됨 (0.35m로는 부족했음).
        # 현재 footprint 반장축(0.21m) + inflation_radius(0.35m) + 여유.
        self.declare_parameter('mark_offset_m', 0.65)
        self.declare_parameter('publish_rate_hz', 15.0)         # 마킹 리스트 재발행 주기
        self.declare_parameter('mark_cooldown_sec', 0.4)        # 새 지점 추가 후 다음 판정까지 쉬는 시간
        self.declare_parameter('dedupe_radius_m', 0.3)          # 이 거리 이내 기존 마킹이 있으면 중복 추가 안 함
        self.declare_parameter('max_marked_obstacles', 30)      # 세션 중 누적 가능한 최대 마킹 수
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.cmd_speed_threshold = self.get_parameter('cmd_speed_threshold').get_parameter_value().double_value
        self.reverse_cmd_speed_threshold = self.get_parameter('reverse_cmd_speed_threshold').get_parameter_value().double_value
        self.odom_speed_threshold = self.get_parameter('odom_speed_threshold').get_parameter_value().double_value
        self.rf2o_stale_sec = self.get_parameter('rf2o_stale_sec').get_parameter_value().double_value
        self.stuck_time_sec = self.get_parameter('stuck_time_sec').get_parameter_value().double_value
        self.reverse_context_timeout_sec = self.get_parameter('reverse_context_timeout_sec').get_parameter_value().double_value
        self.mark_offset_m = self.get_parameter('mark_offset_m').get_parameter_value().double_value
        self.publish_rate_hz = self.get_parameter('publish_rate_hz').get_parameter_value().double_value
        self.mark_cooldown_sec = self.get_parameter('mark_cooldown_sec').get_parameter_value().double_value
        self.dedupe_radius_m = self.get_parameter('dedupe_radius_m').get_parameter_value().double_value
        self.max_marked_obstacles = self.get_parameter('max_marked_obstacles').get_parameter_value().integer_value
        self.map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.last_cmd_linear_x = 0.0
        self.last_wheel_odom_linear_x = 0.0
        self.last_rf2o_linear_x = 0.0
        self.last_rf2o_time = None        # rclpy.time.Time or None
        self.last_reverse_cmd_time = None # rclpy.time.Time or None
        self.stuck_since = None           # rclpy.time.Time or None
        self.cooldown_until = None        # rclpy.time.Time or None
        self.marked_obstacles = []        # [(x, y), ...] - 세션 내내 누적, 매 tick 재발행

        self.create_subscription(Twist, '/cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(Odometry, '/wheel_odom', self._wheel_odom_cb, 10)
        self.create_subscription(Odometry, '/odom_rf2o', self._rf2o_cb, 5)
        self.marker_pub = self.create_publisher(PointCloud2, '/stuck_virtual_obstacles', 10)
        self.create_service(Empty, '~/clear', self._clear_cb)

        publish_period = 1.0 / max(self.publish_rate_hz, 0.1)
        self.create_timer(publish_period, self._tick)

        self.get_logger().info(
            'stuck_obstacle_marker_node started: watching /cmd_vel vs /odom_rf2o '
            '(/wheel_odom fallback) for unseen-obstacle stalls'
        )

    def _clear_cb(self, request, response):
        del request
        count = len(self.marked_obstacles)
        self.marked_obstacles.clear()
        self.stuck_since = None
        self.cooldown_until = None
        self.get_logger().info(f'Cleared {count} stuck virtual obstacle centers')
        self._publish_points([])
        return response

    def _cmd_vel_cb(self, msg: Twist):
        self.last_cmd_linear_x = msg.linear.x
        if msg.linear.x < -self.reverse_cmd_speed_threshold:
            self.last_reverse_cmd_time = self.get_clock().now()

    def _wheel_odom_cb(self, msg: Odometry):
        self.last_wheel_odom_linear_x = msg.twist.twist.linear.x

    def _rf2o_cb(self, msg: Odometry):
        self.last_rf2o_linear_x = msg.twist.twist.linear.x
        self.last_rf2o_time = self.get_clock().now()

    def _actual_linear_x(self, now):
        """라이다 기반 실제 이동량(/odom_rf2o)을 우선 신뢰하고, 오래돼서
        못 믿을 때만 엔코더(/wheel_odom)로 대체한다. 바퀴가 헛돌 때
        엔코더만 보면 "움직인다"고 잘못 판단할 수 있어서 이 우선순위가 중요.
        """
        if self.last_rf2o_time is not None and (now - self.last_rf2o_time) < Duration(seconds=self.rf2o_stale_sec):
            return self.last_rf2o_linear_x, 'rf2o'
        return self.last_wheel_odom_linear_x, 'wheel_odom'

    def _tick(self):
        now = self.get_clock().now()

        # 누적된 마킹은 쿨다운/판정 상태와 무관하게 항상 다시 발행한다.
        # (이게 "세션 내내 유지"를 책임지는 부분 - costmap의
        # observation_persistence는 이 발행 주기보다 살짝 긴 정도면 충분)
        if self.marked_obstacles:
            self._publish_points(self.marked_obstacles)

        if self.cooldown_until is not None and now < self.cooldown_until:
            return
        self.cooldown_until = None

        if len(self.marked_obstacles) >= self.max_marked_obstacles:
            return

        actual_linear_x, source = self._actual_linear_x(now)
        commanding_forward = self.last_cmd_linear_x > self.cmd_speed_threshold
        recently_reversed = (
            self.last_reverse_cmd_time is not None
            and (now - self.last_reverse_cmd_time) < Duration(seconds=self.reverse_context_timeout_sec)
        )
        not_moving = abs(actual_linear_x) < self.odom_speed_threshold

        if not (recently_reversed and commanding_forward and not_moving):
            self.stuck_since = None
            return

        if self.stuck_since is None:
            self.stuck_since = now
            return

        if (now - self.stuck_since) < Duration(seconds=self.stuck_time_sec):
            return

        self.stuck_since = None

        pose = self._lookup_robot_pose()
        if pose is None:
            self.get_logger().warning(
                f'{self.map_frame} -> {self.base_frame} TF 조회 실패 - 막힘은 감지했지만 마킹 불가'
            )
            return

        x, y, yaw = pose
        mark_x = x + self.mark_offset_m * math.cos(yaw)
        mark_y = y + self.mark_offset_m * math.sin(yaw)

        if self._near_existing_mark(mark_x, mark_y):
            # 이미 마킹된 자리 근처 - 굳이 새로 추가하지 않고 쿨다운만 줌
            self.cooldown_until = now + Duration(seconds=self.mark_cooldown_sec)
            return

        self.marked_obstacles.append((mark_x, mark_y))
        self.cooldown_until = now + Duration(seconds=self.mark_cooldown_sec)

        self.get_logger().warning(
            f'Unseen-obstacle forward stall after backup detected at '
            f'~({mark_x:.2f}, {mark_y:.2f}) in {self.map_frame} '
            f'(cmd={self.last_cmd_linear_x:.3f}, actual={actual_linear_x:.3f} [{source}]) '
            f'- marking permanently for this session (total marked: {len(self.marked_obstacles)})'
        )
        self._publish_points(self.marked_obstacles)

    def _near_existing_mark(self, x, y):
        for ex, ey in self.marked_obstacles:
            if math.hypot(x - ex, y - ey) < self.dedupe_radius_m:
                return True
        return False

    def _lookup_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time(),
                timeout=Duration(seconds=0.2),
            )
        except Exception:
            return None

        t = tf.transform.translation
        q = tf.transform.rotation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return t.x, t.y, yaw

    def _publish_points(self, centers):
        # 각 마킹 지점마다 작은 십자 클러스터 - 점 하나만 찍으면 raytrace
        # 각도에 따라 셀 하나만 마킹되어 너무 좁게 막힐 수 있어 퍼뜨림
        offsets = [
            (0.0, 0.0), (0.05, 0.0), (-0.05, 0.0), (0.0, 0.05), (0.0, -0.05),
        ]
        points = [
            (cx + dx, cy + dy, 0.05)
            for cx, cy in centers
            for dx, dy in offsets
        ] if centers else []

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.map_frame
        cloud = point_cloud2.create_cloud_xyz32(header=header, points=points)
        self.marker_pub.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = StuckObstacleMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
