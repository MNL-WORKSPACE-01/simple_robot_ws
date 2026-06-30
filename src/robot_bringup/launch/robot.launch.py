import os
import glob

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RELAY_SCRIPT = '/home/tesla/simple_robot_ws/src/robot_navigation/scripts/scan_relay.py'
SCAN_FUSION_SCRIPT = '/home/tesla/simple_robot_ws/src/robot_navigation/scripts/scan_fusion.py'
DEPTH_SCAN_SCRIPT = '/home/tesla/simple_robot_ws/src/robot_navigation/scripts/depth_to_scan_roi.py'
PYTHON_BIN = '/usr/bin/python3'

def _pick_serial_port(preferred_patterns, fallback):
    candidates = []
    for pattern in preferred_patterns:
        candidates.extend(sorted(glob.glob(pattern)))
    return candidates[0] if candidates else fallback


# 실제 장치를 우선 찾고, 없으면 기존 by-path를 fallback으로 둔다.
LIDAR_PORT = os.environ.get(
    'LIDAR_PORT',
    _pick_serial_port(
        ['/dev/serial/by-id/*YDLIDAR*', '/dev/serial/by-path/*usb-0:1*', '/dev/ttyUSB*'],
        '/dev/serial/by-path/platform-xhci-hcd.0-usb-0:1:1.0-port0',
    ),
)
ESP32_PORT = os.environ.get(
    'ESP32_PORT',
    _pick_serial_port(
        ['/dev/serial/by-id/*ESP32*', '/dev/serial/by-path/*usb-0:2*', '/dev/ttyACM*', '/dev/ttyUSB*'],
        '/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0',
    ),
)


def generate_launch_description():
    pkg_description = get_package_share_directory('robot_description')
    pkg_bringup = get_package_share_directory('robot_bringup')
    pkg_orbbec = get_package_share_directory('orbbec_camera')

    urdf_file = os.path.join(pkg_description, 'urdf', 'simple_robot.urdf')
    ekf_config = os.path.join(pkg_bringup, 'param', 'ekf.yaml')
    madgwick_config = os.path.join(pkg_bringup, 'param', 'madgwick_filter.yaml')
    orbbec_launch = os.path.join(pkg_orbbec, 'launch', 'astra_pro_plus.launch.py')
    enable_camera = LaunchConfiguration('enable_camera')

    cleanup = ExecuteProcess(
        cmd=[
            'bash', '-lc',
            "pkill -f '[s]erial_bridge_node' || true; "
            "pkill -f '[o]dom_bridge' || true; "
            "pkill -f '[s]can_relay.py' || true; "
            "pkill -f '[s]can_fusion.py' || true; "
            "pkill -f '[y]dlidar_ros2_driver_node' || true; "
            "pkill -f '[i]mu_filter_madgwick_node' || true; "
            "pkill -f '[r]obot_state_publisher' || true; "
            "pkill -f '[j]oint_state_publisher' || true; "
            "pkill -f '[c]amera_container' || true; "
            "pkill -f '[d]epth_to_scan_roi.py' || true; "
            "pkill -f '[o]rbbec_camera' || true; "
            "pkill -f '[e]kf_node' || true; "
            "pkill -f '[r]f2o_laser_odometry_node' || true;"
        ],
        output='screen',
        name='cleanup_bringup_leftovers',
    )

    start_core = TimerAction(
        period=1.0,
        actions=[
            ExecuteProcess(
                cmd=[PYTHON_BIN, RELAY_SCRIPT],
                output='screen',
                name='scan_relay',
            ),
            Node(
                package='esp32_bridge',
                executable='serial_bridge_node',
                name='serial_bridge_node',
                output='screen',
                respawn=True,
                respawn_delay=3.0,
                parameters=[{
                    'port': ESP32_PORT,
                    'baudrate': 115200,
                    'yaw_rate_sign': 1.0,
                    'cmd_linear_sign': 1.0,
                    'imu_accel_z_sign': -1.0,
                    'yaw_rate_deadband': 0.0,
                    'log_serial_rx': False,
                    # 후진(음수 linear_x)에만 적용되는 배율 - 전진 속도는 그대로 두고
                    # 후진만 조금 더 빠르게 보정.
                    'reverse_speed_scale': 1.3,
                    # 후진 중 조향각이 크면 아커만 구조상 바퀴가 끌리며 못 움직일 수
                    # 있어, Nav2/RPP/BackUp 후진 조향을 작게 제한.
                    'reverse_steer_limit_norm': 0.25,
                    'backup_avoid_steer_magnitude': 0.25,
                    # teleop 입력이 들어오면 잠깐의 메시지 공백이 있어도
                    # Nav2보다 teleop을 우선시한다.
                    'teleop_priority_hold_sec': 2.5,
                    # RPi5 부하 순간/터미널 전환 순간에 cmd timeout으로
                    # 멈추는 일을 줄이기 위해 여유를 둔다.
                    'cmd_timeout_sec': 1.5,
                }],
            ),
            Node(
                package='esp32_bridge',
                executable='odom_bridge',
                name='odom_bridge',
                output='screen',
                parameters=[{
                    'invert_linear': False,
                    'invert_angular': False,
                    'publish_tf': False,
                }],
            ),
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                output='screen',
            ),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                output='screen',
                parameters=[{'robot_description': open(urdf_file).read()}],
            ),
            Node(
                package='imu_filter_madgwick',
                executable='imu_filter_madgwick_node',
                name='imu_filter_madgwick_node',
                output='screen',
                parameters=[madgwick_config],
                remappings=[
                    ('imu/data_raw', '/imu/data_raw'),
                    ('imu/data', '/imu/data'),
                ],
            ),
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[
                    ekf_config,
                    {
                        'publish_tf': True,
                    },
                ],
                remappings=[
                    ('odometry/filtered', '/odometry/filtered'),
                ],
                # ekf_node가 미설정된 imu1/imu2... 존재 여부를 주기적으로 조회하면서
                # rclcpp 로거가 찍는 "parameter is not initialized" WARN을 숨김
                arguments=['--ros-args', '--log-level', 'rclcpp:=error'],
            ),
        ],
    )

    start_camera = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(orbbec_launch),
                condition=IfCondition(enable_camera),
                launch_arguments={
                    'camera_name': 'camera',
                    'depth_registration': 'false',
                    # RPi5 부하 방지: PointCloud/RGB/IR를 만들지 않고 depth image만 받는다.
                    'enable_point_cloud': 'false',
                    'enable_colored_point_cloud': 'false',
                    'enable_color': 'false',
                    'enable_depth': 'true',
                    'enable_ir': 'false',
                    # Astra Pro Plus는 카메라 내부 ASIC이 depth map까지 계산한다.
                    # ROS에서는 3D 변환을 하지 않고 낮은 해상도/낮은 FPS depth만 처리한다.
                    'depth_width': '160',
                    'depth_height': '120',
                    'depth_fps': '30',
                    'depth_format': 'Y11',
                    # URDF의 camera_link/camera_depth_optical_frame TF를 사용한다.
                    'publish_tf': 'false',
                    'log_level': 'warning',
                }.items(),
            ),
            ExecuteProcess(
                cmd=[
                    PYTHON_BIN, DEPTH_SCAN_SCRIPT,
                    '--ros-args',
                    '-p', 'depth_topic:=/camera/depth/image_raw',
                    '-p', 'camera_info_topic:=/camera/depth/camera_info',
                    '-p', 'scan_topic:=/camera/scan',
                    '-p', 'scan_frame_id:=camera_link',
                    '-p', 'publish_rate:=8.0',
                    '-p', 'range_min:=0.15',
                    '-p', 'range_max:=8.0',
                    '-p', 'roi_top_ratio:=0.28',
                    '-p', 'roi_bottom_ratio:=0.82',
                    '-p', 'column_step:=2',
                    '-p', 'row_step:=2',
                    '-p', 'min_valid_pixels:=1',
                    '-p', 'range_percentile:=10.0',
                    '-p', 'stamp_offset_sec:=0.05',
                ],
                condition=IfCondition(enable_camera),
                output='screen',
                name='depth_to_scan_roi',
            ),
        ]
    )

    start_lidar = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='ydlidar_ros2_driver',
                executable='ydlidar_ros2_driver_node',
                name='ydlidar_node',
                output='screen',
                respawn=True,
                respawn_delay=5.0,
                parameters=[{
                    'port': LIDAR_PORT,
                    'frame_id': 'lidar_link',
                    'baudrate': 230400,
                    'lidar_type': 1,
                    'device_type': 0,
                    'sample_rate': 9,
                    'abnormal_check_count': 4,
                    'frequency': 10.0,
                    'isSingleChannel': False,
                    # safepatrol_ws/ydlidar_g42d.yaml 검증값 (noise-free).
                    # reversion(전후 180도 반전)은 이 로봇의 LiDAR 마운팅 방향이
                    # safepatrol_ws와 달라 false로 둠 (+x/-x 반전 문제 수정).
                    'intensity': True,
                    'intensity_bit': 10,
                    'reversion': False,
                    'inverted': True,
                    'auto_reconnect': True,
                    'fixed_resolution': True,
                    'support_motor_dtr': False,
                    'angle_max': 180.0,
                    'angle_min': -180.0,
                    # G4 데이터시트 기준: range_min 0.28m(@9kHz 최소 측정거리),
                    # range_max 10.0m(실내 SLAM 실사용 현실 거리, 데이터시트 16m는 이상조건 값)
                    'range_max': 10.0,
                    'range_min': 0.28,
                    'invalid_range_is_inf': False,
                    'ignore_array': '',
                    'debug': False,
                }],
            ),
            Node(
                package='rf2o_laser_odometry',
                executable='rf2o_laser_odometry_node',
                name='rf2o_laser_odometry_node',
                output='screen',
                respawn=True,
                respawn_delay=5.0,
                parameters=[{
                    # SLAM과 동일하게 정제된 스캔(ring artifact/dead zone 제거)을 사용
                    'laser_scan_topic': '/scan_localization',
                    'odom_topic': '/odom_rf2o',
                    'base_frame_id': 'base_footprint',
                    'odom_frame_id': 'odom_rf2o',
                    # EKF/odom_bridge가 이미 odom TF를 발행하므로 TF는 발행하지 않음.
                    # odom_bridge가 이 토픽을 휠 엔코더 v와 교차검증해 슬립을 감지하는 데만 사용.
                    'publish_tf': False,
                    'init_pose_from_topic': '',
                    'freq': 10.0,
                }],
                arguments=['--ros-args', '--log-level', 'warn'],
            ),
        ],
    )

    return LaunchDescription([
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        cleanup,
        start_core,
        start_camera,
        start_lidar,
    ])
