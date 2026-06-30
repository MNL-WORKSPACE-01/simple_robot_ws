"""
odom_bridge.py
==============
ESP32에서 받은 raw_odom [v_enc, gz_r, speed_l, speed_r] 을 구독해서
x, y, theta를 적분하고 nav_msgs/Odometry로 발행

구독: /raw_odom  (std_msgs/Float32MultiArray)
       data[0] = 선속도  v_enc (m/s, 좌우 휠 평균)
       data[1] = yaw rate (rad/s), serial_bridge_node에서 ROS ENU 부호로 통일
       data[2] = 좌측 휠 속도 (m/s, 선택)
       data[3] = 우측 휠 속도 (m/s, 선택)

발행: /wheel_odom     (nav_msgs/Odometry)
      /tf             (odom -> base_footprint, publish_tf=true일 때만)

슬립 인지 covariance
--------------------
이 차량은 Ackermann 후륜구동인데, ESP32 펌웨어가 조향각과 무관하게 항상
좌/우 후륜에 같은 PWM을 보낸다(move_forward/move_reverse). 회전 중에는
안쪽/바깥쪽 바퀴가 실제로는 다른 속도로 굴러야 하므로, 회전이 급할수록
엔코더 기반 v(평균 속도)가 슬립으로 틀어질 가능성이 커진다. 또한 자이로
기준 직진 중인데 좌우 휠 속도가 크게 벌어지면 한쪽 바퀴가 멈췄거나
미끄러지고 있다는 뜻이다.

위 두 신호는 둘 다 "엔코더/자이로 자체 신호끼리"의 비교라서, 양쪽 바퀴가
동시에 헛돌거나(가속/제동 시 흔함) 회전 중에 슬립이 나는 경우는 잡지
못한다. 6축 IMU(가속도 적분)는 노이즈/바이어스 때문에 신뢰도가 낮으므로,
대신 /odom_rf2o(라이다 스캔매칭 기반 odometry, rf2o_laser_odometry)의
실측 선속도와 엔코더 v를 직접 비교해 이 빈틈을 메운다 — 라이다가 보는
실제 이동량과 엔코더가 말하는 이동량이 어긋나면 슬립으로 간주한다.

이 신호들로 covariance를 동적으로 키워서, SLAM이 이 odom을 과신해 지도가
틀어지는 것을 줄인다.
"""

import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomBridge(Node):
    def __init__(self):
        super().__init__('odom_bridge')

        # 오도메트리 적분 상태
        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0
        self.prev_time = None   # 첫 메시지에서 초기화

        # 디버그용: 센서/펌웨어의 전진/회전 부호가 반대일 때 토글
        self.declare_parameter('invert_linear', False)
        self.declare_parameter('invert_angular', False)
        self.declare_parameter('publish_tf', True)
        self.invert_linear = self.get_parameter('invert_linear').get_parameter_value().bool_value
        self.invert_angular = self.get_parameter('invert_angular').get_parameter_value().bool_value
        self.publish_tf = self.get_parameter('publish_tf').get_parameter_value().bool_value

        # ── 슬립 인지 covariance 파라미터 (실차 주행으로 튜닝 필요한 값들) ──
        # 회전이 급할수록(|yaw_rate| 클수록) vx/위치 covariance를 키운다.
        self.declare_parameter('slip_yaw_gain', 1.5)
        # 이 이하 yaw_rate는 "직진 중"으로 간주.
        self.declare_parameter('straight_yaw_threshold', 0.05)
        # 직진 중인데 좌우 휠 속도 차이가 이 이상이면 한쪽 슬립/정지로 간주.
        self.declare_parameter('wheel_diff_stall_threshold', 0.03)
        # 슬립 의심 시 covariance에 곱하는 배수.
        self.declare_parameter('stall_cov_multiplier', 25.0)

        # ── 라이다(rf2o) 기반 슬립 교차검증 파라미터 ──
        # 엔코더 v와 /odom_rf2o v가 이 이상 벌어지면 슬립으로 간주.
        self.declare_parameter('lidar_speed_diff_threshold', 0.04)
        # /odom_rf2o 메시지가 이 시간(초)보다 오래되면(라이다/노드 끊김 등)
        # 신뢰하지 않고 무시한다.
        self.declare_parameter('lidar_odom_stale_sec', 0.5)
        # 라이다 기반 슬립 의심 시 covariance에 곱하는 배수.
        self.declare_parameter('lidar_slip_cov_multiplier', 30.0)
        # 두 슬립 신호가 동시에 곱해질 때 covariance가 폭증하지 않도록 상한.
        self.declare_parameter('slip_scale_max', 200.0)

        self.slip_yaw_gain = self.get_parameter('slip_yaw_gain').get_parameter_value().double_value
        self.straight_yaw_threshold = self.get_parameter('straight_yaw_threshold').get_parameter_value().double_value
        self.wheel_diff_stall_threshold = self.get_parameter('wheel_diff_stall_threshold').get_parameter_value().double_value
        self.stall_cov_multiplier = self.get_parameter('stall_cov_multiplier').get_parameter_value().double_value
        self.lidar_speed_diff_threshold = self.get_parameter('lidar_speed_diff_threshold').get_parameter_value().double_value
        self.lidar_odom_stale_sec = self.get_parameter('lidar_odom_stale_sec').get_parameter_value().double_value
        self.lidar_slip_cov_multiplier = self.get_parameter('lidar_slip_cov_multiplier').get_parameter_value().double_value
        self.slip_scale_max = self.get_parameter('slip_scale_max').get_parameter_value().double_value

        self.last_rf2o_v = None
        self.last_rf2o_time = None

        # serial_bridge_node가 RELIABLE로 publish → 동일하게 RELIABLE 사용
        self.subscription = self.create_subscription(
            Float32MultiArray, 'raw_odom', self.listener_callback, 10)

        # rf2o_laser_odometry_node가 기본 depth 5, RELIABLE로 publish
        self.rf2o_subscription = self.create_subscription(
            Odometry, '/odom_rf2o', self.rf2o_callback, 5)

        self.publisher = self.create_publisher(Odometry, 'wheel_odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        tf_status = 'enabled' if self.publish_tf else 'disabled'
        self.get_logger().info(
            f'odom_bridge started — subscribing /raw_odom, publishing /wheel_odom, odom TF {tf_status}'
        )

    # ----------------------------------------------------------
    def rf2o_callback(self, msg):
        self.last_rf2o_v = float(msg.twist.twist.linear.x)
        self.last_rf2o_time = self.get_clock().now()

    # ----------------------------------------------------------
    def listener_callback(self, msg):
        if len(msg.data) < 2:
            return

        v = float(msg.data[0])   # 선속도 (m/s)  ← 엔코더 기반
        w = float(msg.data[1])   # yaw rate (rad/s), ROS ENU 기준
        speed_l = float(msg.data[2]) if len(msg.data) >= 4 else None
        speed_r = float(msg.data[3]) if len(msg.data) >= 4 else None

        if self.invert_linear:
            v = -v
            if speed_l is not None:
                speed_l = -speed_l
                speed_r = -speed_r
        if self.invert_angular:
            w = -w

        # 엔코더 노이즈 데드밴드
        V_DEADBAND = 0.005  # m/s
        if abs(v) < V_DEADBAND:
            v = 0.0

        # serial_bridge_node에서 이미 0.02 rad/s 데드밴드가 적용되어 들어오므로
        # 동일 기준으로 한 번만 적용한다.
        W_DEADBAND = 0.02  # rad/s
        if abs(w) < W_DEADBAND:
            w = 0.0

        # ── dt 계산 ──
        now = self.get_clock().now()
        if self.prev_time is None:
            self.prev_time = now
            return
        dt = (now - self.prev_time).nanoseconds * 1e-9
        self.prev_time = now

        if dt <= 0.0 or dt > 0.5:   # 비정상 dt 무시
            return

        # ── 위치 적분 ──
        self.theta += w * dt
        self.x     += v * math.cos(self.theta) * dt
        self.y     += v * math.sin(self.theta) * dt

        # ── Odometry 메시지 조립 ──
        odom = Odometry()
        odom.header.stamp    = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_footprint'  # EKF (robot_localization) 기대값

        # 위치
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        # yaw → 쿼터니언 (roll=0, pitch=0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)

        # 속도
        odom.twist.twist.linear.x  = v
        odom.twist.twist.linear.y  = 0.0
        odom.twist.twist.angular.z = w

        # ── 슬립 인지 covariance 스케일 ──
        # 1) 회전이 급할수록(|w| 클수록) 후륜 비차동 PWM 때문에 슬립 가능성이
        #    커지므로 vx/위치 covariance를 선형으로 키운다.
        # 2) 자이로 기준 직진 중(|w| 작음)인데 좌우 휠 속도가 크게 벌어지면
        #    한쪽이 슬립/정지 중이라는 강한 신호이므로 크게 더 키운다.
        #    (yaw는 자이로 기반이라 이 신호로 영향받지 않음 — 그대로 둠)
        slip_scale = 1.0 + self.slip_yaw_gain * abs(w)
        stall_detected = False
        if speed_l is not None and speed_r is not None:
            wheel_diff = abs(speed_l - speed_r)
            if abs(w) < self.straight_yaw_threshold and wheel_diff > self.wheel_diff_stall_threshold:
                slip_scale *= self.stall_cov_multiplier
                stall_detected = True

        if stall_detected:
            self.get_logger().warning(
                f'Wheel slip/stall suspected: going straight (w={w:.3f}) but '
                f'speed_l={speed_l:.3f} speed_r={speed_r:.3f} differ — '
                f'inflating odom covariance x{slip_scale:.1f}',
                throttle_duration_sec=2.0,
            )

        # 3) 라이다(rf2o) 기반 슬립 교차검증: 엔코더 v와 스캔매칭 v가
        #    어긋나면 (turning 여부와 무관하게) 슬립으로 간주한다.
        lidar_slip_detected = False
        if self.last_rf2o_time is not None:
            rf2o_age = (now - self.last_rf2o_time).nanoseconds * 1e-9
            if 0.0 <= rf2o_age < self.lidar_odom_stale_sec:
                lidar_speed_diff = abs(v - self.last_rf2o_v)
                if lidar_speed_diff > self.lidar_speed_diff_threshold:
                    slip_scale *= self.lidar_slip_cov_multiplier
                    lidar_slip_detected = True

        if lidar_slip_detected:
            self.get_logger().warning(
                f'LiDAR-based slip suspected: encoder v={v:.3f} vs rf2o v='
                f'{self.last_rf2o_v:.3f} differ — inflating odom covariance x{slip_scale:.1f}',
                throttle_duration_sec=2.0,
            )

        slip_scale = min(slip_scale, self.slip_scale_max)

        # 공분산: 쓰지 않는 축도 0으로 방치하지 않는다.
        for i in range(6):
            odom.pose.covariance[i * 6 + i] = 1e3
            odom.twist.covariance[i * 6 + i] = 1e3

        odom.pose.covariance[0]   = 0.05 * slip_scale   # x
        odom.pose.covariance[7]   = 0.05 * slip_scale   # y
        odom.pose.covariance[35]  = 0.20                # yaw (자이로 기반, 슬립과 무관)
        odom.twist.covariance[0]  = 0.02 * slip_scale   # vx
        odom.twist.covariance[7]  = 0.05   # vy = 0 non-holonomic hint, not fused by default
        odom.twist.covariance[35] = 0.05   # vyaw (자이로 기반, 슬립과 무관)

        self.publisher.publish(odom)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = odom.header.stamp
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_footprint'
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation = odom.pose.pose.orientation
        if self.publish_tf:
            self.tf_broadcaster.sendTransform(tf_msg)


# ----------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = OdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
