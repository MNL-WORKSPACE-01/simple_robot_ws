#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, Float32MultiArray
import serial
import threading
import time

from esp32_bridge.ackermann import (
    cmd_vel_to_steer_norm, WHEELBASE_M,
    MIN_SPEED_FOR_BICYCLE_MPS, ANGULAR_Z_STRAIGHT_EPS,
)

# ── IMU 변환 상수 (MPU6050 설정값과 일치) ──
G_TO_MS2      = 9.80665          # 1g = 9.80665 m/s^2
DEG_TO_RAD    = 0.017453293      # pi/180
ACCEL_SCALE   = G_TO_MS2 / 8192.0   # ±4g 기준: 8192 LSB/g
GYRO_SCALE    = DEG_TO_RAD / 65.5   # ±500°/s 기준: 65.5 LSB/°/s

FIRMWARE_SENDS_SI_UNITS = True


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        # 1. 파라미터 선언 및 설정
        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('yaw_rate_sign', 1.0)
        self.declare_parameter('cmd_linear_sign', 1.0)
        self.declare_parameter('imu_accel_z_sign', -1.0)
        self.declare_parameter('yaw_rate_deadband', 0.02)
        self.declare_parameter('log_serial_rx', False)
        self.declare_parameter('log_cmd_tx', False)
        self.declare_parameter('wheelbase_m', WHEELBASE_M)
        # Nav2/teleop 둘 다 이 노드를 거쳐 ESP32로 나가므로, 여기서 후진(음수
        # linear_x)에만 배율을 곱해 전진과 별개로 후진 속도를 조절한다.
        # 1.0이면 변화 없음, 1.3이면 후진을 30% 더 빠르게.
        self.declare_parameter('reverse_speed_scale', 1.0)
        # 후진 때 전진과 같은 조향 부호를 쓰면 같은 곡선을 그대로 되감아
        # 다시 같은 루트로 들어가기 쉽다. 후진 중에는 마지막 전진 조향의
        # 반대쪽으로 작게 꺾어 다른 자리로 빠지게 한다. 0.0이면 이 기능 끔.
        self.declare_parameter('backup_avoid_steer_magnitude', 0.6)
        # 아커만 구조상 큰 조향각으로 후진하면 바퀴가 끌리며 못 움직일 수 있다.
        # 후진 중에는 Nav2/RPP가 어떤 angular.z를 내더라도 이 조향 상한으로 제한한다.
        self.declare_parameter('reverse_steer_limit_norm', 0.25)
        # 전진 중 |steer_norm|이 이 값을 넘어야 "의미있게 꺾었다"로 기억함.
        self.declare_parameter('steer_active_threshold', 0.15)

        # ── 후진 스톨(헛돌이) 감지 후 임시 부스트 ──
        # 후진 명령이 들어가는데 실제 엔코더 속도가 거의 0이면(장애물에 막혀
        # 못 움직이는 상태) reverse_stall_detect_time 동안 지속됐을 때, 잠깐
        # (reverse_stall_boost_duration) 속도를 reverse_stall_boost_scale배로
        # 올려서 정지마찰을 깨고 빠져나가게 한다. 실제로 움직이기 시작하면
        # 바로 원래(천천히) 속도로 복귀.
        self.declare_parameter('reverse_stall_speed_threshold', 0.02)   # m/s, 이 미만이면 "안 움직임"
        self.declare_parameter('reverse_stall_detect_time', 0.25)       # s, 이 시간 동안 안 움직이면 스톨로 판단
        self.declare_parameter('reverse_stall_boost_scale', 1.2)        # 막혔을 때 과하게 밀지 않음
        self.declare_parameter('reverse_stall_boost_duration', 0.3)     # s, 짧게만 유지
        self.declare_parameter('reverse_stall_boost_max_mps', 0.14)     # 부스트 후 속도 안전 상한
        self.declare_parameter('nav_cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('teleop_cmd_vel_topic', '/cmd_vel_teleop')
        self.declare_parameter('teleop_priority_hold_sec', 0.8)
        # teleop/SLAM 부하 등으로 cmd_vel 스트림이 끊기면 ESP32가 마지막 명령을
        # 계속 유지할 수 있다. 일정 시간 새 명령이 없으면 정지 명령을 보낸다.
        self.declare_parameter('cmd_timeout_sec', 0.4)
        # 최종 UART 출력 직전 rate limit. teleop/nav 모두 이 노드를 거치므로
        # 일반 주행에서 전진/후진/정지가 튀지 않게 중앙에서 완만하게 만든다.
        self.declare_parameter('motor_linear_accel_limit_mps2', 0.22)
        self.declare_parameter('motor_linear_decel_limit_mps2', 0.28)
        self.declare_parameter('motor_steer_rate_limit_normps', 1.2)
        self.declare_parameter('motor_output_hz', 20.0)

        port = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.yaw_rate_sign = self.get_parameter('yaw_rate_sign').get_parameter_value().double_value
        self.cmd_linear_sign = self.get_parameter('cmd_linear_sign').get_parameter_value().double_value
        self.imu_accel_z_sign = self.get_parameter('imu_accel_z_sign').get_parameter_value().double_value
        self.yaw_rate_deadband = self.get_parameter('yaw_rate_deadband').get_parameter_value().double_value
        self.log_serial_rx = self.get_parameter('log_serial_rx').get_parameter_value().bool_value
        self.log_cmd_tx = self.get_parameter('log_cmd_tx').get_parameter_value().bool_value
        self.wheelbase_m = self.get_parameter('wheelbase_m').get_parameter_value().double_value
        self.reverse_speed_scale = self.get_parameter('reverse_speed_scale').get_parameter_value().double_value
        self.backup_avoid_steer_magnitude = self.get_parameter('backup_avoid_steer_magnitude').get_parameter_value().double_value
        self.reverse_steer_limit_norm = self.get_parameter('reverse_steer_limit_norm').get_parameter_value().double_value
        self.steer_active_threshold = self.get_parameter('steer_active_threshold').get_parameter_value().double_value
        self.reverse_stall_speed_threshold = self.get_parameter('reverse_stall_speed_threshold').get_parameter_value().double_value
        self.reverse_stall_detect_time = self.get_parameter('reverse_stall_detect_time').get_parameter_value().double_value
        self.reverse_stall_boost_scale = self.get_parameter('reverse_stall_boost_scale').get_parameter_value().double_value
        self.reverse_stall_boost_duration = self.get_parameter('reverse_stall_boost_duration').get_parameter_value().double_value
        self.reverse_stall_boost_max_mps = self.get_parameter('reverse_stall_boost_max_mps').get_parameter_value().double_value
        self.teleop_priority_hold_sec = self.get_parameter('teleop_priority_hold_sec').get_parameter_value().double_value
        self.cmd_timeout_sec = self.get_parameter('cmd_timeout_sec').get_parameter_value().double_value
        self.motor_linear_accel_limit = self.get_parameter('motor_linear_accel_limit_mps2').get_parameter_value().double_value
        self.motor_linear_decel_limit = self.get_parameter('motor_linear_decel_limit_mps2').get_parameter_value().double_value
        self.motor_steer_rate_limit = self.get_parameter('motor_steer_rate_limit_normps').get_parameter_value().double_value
        self.motor_output_hz = self.get_parameter('motor_output_hz').get_parameter_value().double_value
        self.add_on_set_parameters_callback(self._on_parameter_update)

        self.get_logger().info(f"Connecting to ESP32 on {port} at {baudrate} baud...")

        # 2. 시리얼 포트 오픈
        try:
            self.ser = serial.Serial(port=port, baudrate=baudrate, timeout=1.0)
            time.sleep(2.0)
            self.get_logger().info("Serial port opened successfully!")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            raise e

        # 3. 퍼블리셔 설정
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.raw_odom_pub = self.create_publisher(Float32MultiArray, 'raw_odom', 10)
        self.tof_front_pub = self.create_publisher(Range, 'tof/front', 10)
        self.tof_front_blocked_pub = self.create_publisher(Bool, 'tof/front_blocked', 10)

        nav_cmd_vel_topic = self.get_parameter('nav_cmd_vel_topic').get_parameter_value().string_value
        teleop_cmd_vel_topic = self.get_parameter('teleop_cmd_vel_topic').get_parameter_value().string_value

        # 4. cmd_vel 구독 → UART 송신
        # Nav2 명령에는 후진 복구 bias를 적용하고, teleop 명령에는 사용자가 준
        # 조향만 그대로 적용한다.
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            nav_cmd_vel_topic,
            self.nav_cmd_vel_callback,
            10
        )
        teleop_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.teleop_cmd_vel_sub = self.create_subscription(
            Twist,
            teleop_cmd_vel_topic,
            self.teleop_cmd_vel_callback,
            teleop_qos
        )

        self.last_cmd = None
        self.last_cmd_rx_monotonic = 0.0
        self.last_nav_cmd_rx_monotonic = 0.0
        self.last_teleop_cmd_rx_monotonic = 0.0
        self.last_sent_motion = False
        self.last_sent_linear_smoothed = 0.0
        self.last_sent_steer_smoothed = 0.0
        self.nav_target_linear_x = 0.0
        self.nav_target_steer_norm = 0.0
        self.teleop_target_linear_x = 0.0
        self.teleop_target_steer_norm = 0.0
        self.last_smooth_monotonic = time.monotonic()
        self.last_linear_cmd = 0.0
        self.last_linear_cmd_time = self.get_clock().now()

        # 방금 전진 중 마지막으로 "의미있게" 꺾었던 방향 (+1=좌, -1=우, 0=모름).
        # 직진 중에는 갱신하지 않고 마지막 값을 그대로 들고 있다가, 후진-회피
        # 로직에서 그 반대 방향을 계산하는 데 쓴다.
        self.last_active_steer_sign = 0.0
        # last_active_steer_sign이 0(아직 한 번도 의미있게 꺾은 적 없음)일 때
        # 쓰는 대체값. 매번 반대로 뒤집어서 시도마다 다른 쪽으로 빠지게 함.
        self.backup_fallback_toggle = 1.0

        # 후진 스톨 감지/부스트 상태
        self.reverse_stall_since = None    # 안 움직이는 상태가 시작된 시각(monotonic) or None
        self.reverse_boost_until = None    # 부스트가 끝나는 시각(monotonic) or None

        # DBG,TICKS 라인에서 받은 좌/우 개별 휠 속도 (지금까지 파싱 안 하고
        # 버려지던 값). 후륜이 조향각과 무관하게 항상 동일 PWM으로 구동되어
        # (firmware move_forward/move_reverse) 회전 중 좌우 슬립이 생길 수
        # 있는데, odom_bridge가 이 값으로 슬립 가능성을 감지해 covariance를
        # 동적으로 키운다.
        self.last_speed_l_mps = 0.0
        self.last_speed_r_mps = 0.0

        # 5. UART 수신 스레드
        self.running = True
        self.read_thread = threading.Thread(target=self.read_from_serial)
        self.read_thread.daemon = True
        self.read_thread.start()
        self.create_timer(0.1, self._cmd_timeout_watchdog)
        output_period = 1.0 / max(1.0, self.motor_output_hz)
        self.create_timer(output_period, self._publish_smoothed_motor_command)

    def _on_parameter_update(self, params):
        for param in params:
            if param.name == 'log_serial_rx':
                self.log_serial_rx = bool(param.value)
                self.get_logger().info(f'log_serial_rx set to {self.log_serial_rx}')
            elif param.name == 'log_cmd_tx':
                self.log_cmd_tx = bool(param.value)
                self.get_logger().info(f'log_cmd_tx set to {self.log_cmd_tx}')
            elif param.name == 'backup_avoid_steer_magnitude':
                self.backup_avoid_steer_magnitude = float(param.value)
                self.get_logger().info(
                    f'backup_avoid_steer_magnitude set to {self.backup_avoid_steer_magnitude:.3f}'
                )
            elif param.name == 'reverse_steer_limit_norm':
                self.reverse_steer_limit_norm = float(param.value)
                self.get_logger().info(f'reverse_steer_limit_norm set to {self.reverse_steer_limit_norm:.3f}')
            elif param.name == 'reverse_speed_scale':
                self.reverse_speed_scale = float(param.value)
                self.get_logger().info(f'reverse_speed_scale set to {self.reverse_speed_scale:.3f}')
            elif param.name == 'wheelbase_m':
                self.wheelbase_m = float(param.value)
                self.get_logger().info(f'wheelbase_m set to {self.wheelbase_m:.3f}')
            elif param.name == 'cmd_timeout_sec':
                self.cmd_timeout_sec = float(param.value)
                self.get_logger().info(f'cmd_timeout_sec set to {self.cmd_timeout_sec:.3f}')
            elif param.name == 'motor_linear_accel_limit_mps2':
                self.motor_linear_accel_limit = float(param.value)
                self.get_logger().info(
                    f'motor_linear_accel_limit_mps2 set to {self.motor_linear_accel_limit:.3f}'
                )
            elif param.name == 'motor_linear_decel_limit_mps2':
                self.motor_linear_decel_limit = float(param.value)
                self.get_logger().info(
                    f'motor_linear_decel_limit_mps2 set to {self.motor_linear_decel_limit:.3f}'
                )
            elif param.name == 'motor_steer_rate_limit_normps':
                self.motor_steer_rate_limit = float(param.value)
                self.get_logger().info(
                    f'motor_steer_rate_limit_normps set to {self.motor_steer_rate_limit:.3f}'
                )
            elif param.name == 'motor_output_hz':
                self.motor_output_hz = float(param.value)
                self.get_logger().info(
                    'motor_output_hz updated; restart robot_bringup to change timer period'
                )
        return SetParametersResult(successful=True)

    def _rate_limit_axis(self, current: float, target: float, accel_limit: float,
                         decel_limit: float, dt: float) -> float:
        if target > current:
            return min(target, current + abs(accel_limit) * dt)
        return max(target, current - abs(decel_limit) * dt)

    def _smooth_motor_command(self, linear_x: float, steer_norm: float):
        now = time.monotonic()
        dt = max(0.001, min(0.25, now - self.last_smooth_monotonic))
        self.last_smooth_monotonic = now

        linear = self._rate_limit_axis(
            self.last_sent_linear_smoothed,
            linear_x,
            self.motor_linear_accel_limit,
            self.motor_linear_decel_limit,
            dt,
        )
        steer = self._rate_limit_axis(
            self.last_sent_steer_smoothed,
            steer_norm,
            self.motor_steer_rate_limit,
            self.motor_steer_rate_limit,
            dt,
        )

        self.last_sent_linear_smoothed = linear
        self.last_sent_steer_smoothed = steer
        return linear, steer

    def _write_cmd_packet(self, linear_x: float, steer_norm: float) -> None:
        packet = f"CMD,{linear_x:.4f},{steer_norm:.4f}\n"
        if self.ser.is_open:
            self.ser.write(packet.encode('utf-8'))
            self.last_sent_motion = abs(linear_x) > 0.01 or abs(steer_norm) > 0.01
            if self.log_cmd_tx and self.last_sent_motion and packet != self.last_cmd:
                self.get_logger().info(f"Serial TX: {packet.strip()}")
                self.last_cmd = packet

    def _set_motor_target(self, linear_x: float, steer_norm: float) -> None:
        self.nav_target_linear_x = linear_x
        self.nav_target_steer_norm = steer_norm

    def _set_teleop_target(self, linear_x: float, steer_norm: float) -> None:
        self.teleop_target_linear_x = linear_x
        self.teleop_target_steer_norm = steer_norm

    def _select_active_target(self):
        now = time.monotonic()
        teleop_recent = (now - self.last_teleop_cmd_rx_monotonic) <= self.teleop_priority_hold_sec
        nav_recent = (now - self.last_nav_cmd_rx_monotonic) <= self.cmd_timeout_sec
        if teleop_recent:
            return self.teleop_target_linear_x, self.teleop_target_steer_norm
        if nav_recent:
            return self.nav_target_linear_x, self.nav_target_steer_norm
        return 0.0, 0.0

    def _publish_smoothed_motor_command(self) -> None:
        target_linear_x, target_steer_norm = self._select_active_target()
        linear, steer = self._smooth_motor_command(target_linear_x, target_steer_norm)
        if (abs(linear) <= 0.002 and abs(steer) <= 0.002
                and abs(target_linear_x) <= 0.002 and abs(target_steer_norm) <= 0.002
                and not self.last_sent_motion):
            return
        try:
            self._write_cmd_packet(linear, steer)
        except Exception as e:
            self.get_logger().error(f"Error writing smoothed command to serial: {e}")

    def _cmd_timeout_watchdog(self):
        if self.cmd_timeout_sec <= 0.0 or not self.last_sent_motion:
            return
        newest_rx = max(self.last_nav_cmd_rx_monotonic, self.last_teleop_cmd_rx_monotonic)
        if newest_rx > 0.0 and time.monotonic() - newest_rx < self.cmd_timeout_sec:
            return
        try:
            self._set_motor_target(0.0, 0.0)
            self._set_teleop_target(0.0, 0.0)
            self.get_logger().warning(
                f'cmd_vel timeout ({self.cmd_timeout_sec:.2f}s) - ramping to stop',
                throttle_duration_sec=2.0,
            )
        except Exception as e:
            self.get_logger().error(f"Error setting timeout stop target: {e}")

    def _apply_reverse_stall_boost(self, linear_x, sent_linear_x):
        """후진 명령 중 실제 엔코더 속도가 거의 0이면(장애물에 막혀 헛도는
        상태) 일정 시간 지속됐을 때 잠깐 속도를 올려 정지마찰을 깨고
        빠져나가게 한다. 실제로 움직이는 게 확인되면 바로 원래 속도로 복귀.
        """
        commanding_reverse = linear_x < -MIN_SPEED_FOR_BICYCLE_MPS
        now = time.monotonic()

        if not commanding_reverse:
            self.reverse_stall_since = None
            self.reverse_boost_until = None
            return sent_linear_x

        actual_speed = (self.last_speed_l_mps + self.last_speed_r_mps) / 2.0
        not_moving = abs(actual_speed) < self.reverse_stall_speed_threshold

        if not_moving:
            if self.reverse_stall_since is None:
                self.reverse_stall_since = now
            elif (self.reverse_boost_until is None
                    and now - self.reverse_stall_since >= self.reverse_stall_detect_time):
                self.reverse_boost_until = now + self.reverse_stall_boost_duration
                self.get_logger().warning(
                    f'Reverse stall detected (commanded v={linear_x:.3f}, actual v={actual_speed:.3f}) '
                    f'- boosting reverse speed x{self.reverse_stall_boost_scale:.1f} for '
                    f'{self.reverse_stall_boost_duration:.1f}s'
                )
        else:
            # 움직이는 게 확인됨 -> 더 부스트할 필요 없음, 바로 정상 속도로 복귀
            self.reverse_stall_since = None
            self.reverse_boost_until = None

        boosting = self.reverse_boost_until is not None and now < self.reverse_boost_until
        if self.reverse_boost_until is not None and not boosting:
            self.reverse_boost_until = None   # 부스트 시간 만료

        if not boosting:
            return sent_linear_x

        boosted = sent_linear_x * self.reverse_stall_boost_scale
        if boosted < -self.reverse_stall_boost_max_mps:
            boosted = -self.reverse_stall_boost_max_mps
        return boosted

    def nav_cmd_vel_callback(self, msg: Twist):
        self.last_nav_cmd_rx_monotonic = time.monotonic()
        self._handle_cmd_vel(msg, apply_backup_bias=True, is_teleop=False)

    def teleop_cmd_vel_callback(self, msg: Twist):
        self.last_teleop_cmd_rx_monotonic = time.monotonic()
        self._handle_cmd_vel(msg, apply_backup_bias=False, is_teleop=True)

    def _handle_cmd_vel(self, msg: Twist, apply_backup_bias: bool, is_teleop: bool):
        """CMD,<linear_mps>,<steer_norm>\n 형식으로 ESP32에 송신.

        ESP32 펌웨어는 두 번째 필드를 steer_norm(-1..1, servo 캘리브레이션
        기준 정규화 값)으로 해석한다 ("This is NOT ROS angular.z" — 펌웨어
        주석). angular_z(rad/s)를 그대로 보내면 단위가 다른 값을 그냥
        clamp(-1,1)해서 조향각으로 쓰게 되므로, bicycle model 역기구학
        (delta = atan2(angular_z * wheelbase, linear_x))으로 실제 조향각을
        구하고 좌/우 비대칭 캘리브레이션으로 steer_norm을 계산한다.
        """
        linear_x = msg.linear.x * self.cmd_linear_sign
        angular_z = msg.angular.z
        self.last_cmd_rx_monotonic = time.monotonic()

        self.last_linear_cmd = linear_x
        self.last_linear_cmd_time = self.get_clock().now()

        # 조향각 계산(bicycle model)은 원래 linear_x로 해야 기구학이 맞음.
        # reverse_speed_scale은 ESP32로 보내는 속도값에만 적용해서 후진
        # 속도만 전진과 별개로 조절한다 (steer_norm 계산엔 영향 없음).
        steer_norm = cmd_vel_to_steer_norm(linear_x, angular_z, self.wheelbase_m)
        sent_linear_x = linear_x * self.reverse_speed_scale if linear_x < 0.0 else linear_x

        is_reverse = linear_x < -MIN_SPEED_FOR_BICYCLE_MPS
        if is_reverse and apply_backup_bias and self.backup_avoid_steer_magnitude > 0.0:
            # Nav2 BackUp뿐 아니라 RPP가 생성한 후진 경로도 같은 곡선을 되감을 수
            # 있으므로, 모든 후진 명령에서 마지막 전진 조향의 반대 방향으로 작게
            # 편향시킨다. 마지막 전진 조향이 없으면 시도마다 좌/우를 번갈아 쓴다.
            bias = self.last_active_steer_sign
            if bias == 0.0:
                bias = self.backup_fallback_toggle
                self.backup_fallback_toggle = -self.backup_fallback_toggle
            steer_norm = -bias * self.backup_avoid_steer_magnitude
        elif linear_x > MIN_SPEED_FOR_BICYCLE_MPS and abs(steer_norm) > self.steer_active_threshold:
            self.last_active_steer_sign = 1.0 if steer_norm > 0.0 else -1.0

        if is_reverse and self.reverse_steer_limit_norm > 0.0:
            limit = min(abs(self.reverse_steer_limit_norm), 1.0)
            steer_norm = max(-limit, min(limit, steer_norm))

        sent_linear_x = self._apply_reverse_stall_boost(linear_x, sent_linear_x)
        if is_teleop:
            self._set_teleop_target(sent_linear_x, steer_norm)
        else:
            self._set_motor_target(sent_linear_x, steer_norm)

    def read_from_serial(self):
        """IMU,ax,ay,az,gx,gy,gz,v,w\n 파싱 루프"""
        while rclpy.ok() and self.running:
            try:
                if self.ser.in_waiting > 0:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()

                    if not line:
                        continue

                    if self.log_serial_rx:
                        self.get_logger().info(f"Serial RX: {line}")

                    if line.startswith("DBG,TICKS,"):
                        # "DBG,TICKS,<L>,<R>,DIST,<L_m>,<R_m>,SPEED,<L_mps>,<R_mps>,VEL,<v_mps>,INV,<L>,<R>"
                        parts = line.split(',')
                        if len(parts) != 15:
                            self.get_logger().warning(f"Unexpected DBG line format: {line}")
                            continue
                        try:
                            self.last_speed_l_mps = float(parts[8])
                            self.last_speed_r_mps = float(parts[9])
                        except ValueError:
                            self.get_logger().warning(f"Invalid DBG line values: {line}")
                            continue

                    elif line.startswith("TOF,"):
                        parts = line.split(',')
                        if len(parts) != 4:
                            self.get_logger().warning(f"Unexpected TOF line format: {line}")
                            continue

                        sensor_name = parts[1]
                        if sensor_name != "front":
                            continue

                        try:
                            distance_mm = float(parts[2])
                            blocked = bool(int(parts[3]))
                        except ValueError:
                            self.get_logger().warning(f"Invalid TOF line values: {line}")
                            continue

                        current_time = self.get_clock().now().to_msg()

                        range_msg = Range()
                        range_msg.header.stamp = current_time
                        range_msg.header.frame_id = "front_tof_link"
                        range_msg.radiation_type = Range.INFRARED
                        range_msg.field_of_view = 0.44
                        range_msg.min_range = 0.03
                        range_msg.max_range = 1.20
                        range_msg.range = distance_mm / 1000.0
                        self.tof_front_pub.publish(range_msg)

                        blocked_msg = Bool()
                        blocked_msg.data = blocked
                        self.tof_front_blocked_pub.publish(blocked_msg)

                    elif line.startswith("IMU,"):
                        parts = line.split(',')
                        if len(parts) != 9:
                            self.get_logger().warning(f"Unexpected IMU line format: {line}")
                            continue

                        try:
                            ax_raw = float(parts[1])
                            ay_raw = float(parts[2])
                            az_raw = float(parts[3])
                            gx_raw = float(parts[4])
                            gy_raw = float(parts[5])
                            gz_raw = float(parts[6])
                            v_enc  = float(parts[7])
                            yaw_rate = float(parts[8]) # ESP32가 보낸 원본 yaw_rate
                        except ValueError:
                            self.get_logger().warning(f"Invalid IMU line values: {line}")
                            continue

                        # ── IMU 단위 변환 ──
                        if FIRMWARE_SENDS_SI_UNITS:
                            ax, ay, az = ax_raw, ay_raw, az_raw
                            gx, gy, gz = gx_raw, gy_raw, gz_raw
                        else:
                            ax = ax_raw * ACCEL_SCALE
                            ay = ay_raw * ACCEL_SCALE
                            az = az_raw * ACCEL_SCALE
                            gx = gx_raw * GYRO_SCALE
                            gy = gy_raw * GYRO_SCALE
                            gz = gz_raw * GYRO_SCALE

                        az *= self.imu_accel_z_sign
                        current_time = self.get_clock().now().to_msg()

                        # ── 부호 보정 제어 ──
                        # 수신된 데이터의 부호 조절은 코드 변경 없이 yaw_rate_sign 파라미터(1.0 또는 -1.0)로 제어합니다.
                        ros_yaw_rate = yaw_rate * self.yaw_rate_sign
                        if abs(ros_yaw_rate) < self.yaw_rate_deadband:
                            ros_yaw_rate = 0.0

                        # ── [1] sensor_msgs/Imu 빌드 ──
                        imu_msg = Imu()
                        imu_msg.header.stamp = current_time
                        imu_msg.header.frame_id = "imu_link"

                        imu_msg.linear_acceleration.x = ax
                        imu_msg.linear_acceleration.y = ay
                        imu_msg.linear_acceleration.z = az

                        imu_msg.angular_velocity.x = gx
                        imu_msg.angular_velocity.y = gy
                        imu_msg.angular_velocity.z = ros_yaw_rate
                        imu_msg.orientation_covariance[0] = -1.0

                        imu_msg.angular_velocity_covariance[0] = 0.01
                        imu_msg.angular_velocity_covariance[4] = 0.01
                        imu_msg.angular_velocity_covariance[8] = 0.01
                        imu_msg.linear_acceleration_covariance[0] = 0.1
                        imu_msg.linear_acceleration_covariance[4] = 0.1
                        imu_msg.linear_acceleration_covariance[8] = 0.1

                        self.imu_pub.publish(imu_msg)

                        # ── [2] raw_odom (엔코더 v + IMU yaw_rate + 좌우 휠 속도) ──
                        # data[2:4] = 최근 DBG 라인의 좌/우 휠 속도. 후륜이
                        # 조향각과 무관하게 항상 같은 PWM으로 구동되어 회전 중
                        # 슬립이 생길 수 있는데, odom_bridge가 이 둘의 차이로
                        # 슬립 가능성을 감지해 covariance를 동적으로 키운다.
                        odom_msg = Float32MultiArray()
                        odom_msg.data = [
                            v_enc, ros_yaw_rate,
                            self.last_speed_l_mps, self.last_speed_r_mps,
                        ]
                        self.raw_odom_pub.publish(odom_msg)
                        if self.log_serial_rx:
                            self.get_logger().info(
                                f"Published raw_odom: v={v_enc:.4f}, w={odom_msg.data[1]:.4f}, "
                                f"l={self.last_speed_l_mps:.4f}, r={self.last_speed_r_mps:.4f}"
                            )
            except Exception as e:
                self.get_logger().error(f"Error reading from serial: {e}")
                time.sleep(0.1)

            time.sleep(0.001)

    def destroy_node(self):
        self.running = False
        if self.ser.is_open:
            self.ser.close()
            self.get_logger().info("Serial port closed.")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
