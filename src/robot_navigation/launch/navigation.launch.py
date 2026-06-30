import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PYTHON_BIN = '/usr/bin/python3'


def generate_launch_description():
    pkg_nav = get_package_share_directory('robot_navigation')
    params = os.path.join(pkg_nav, 'param', 'nav2_params.yaml')
    default_map = os.path.join(pkg_nav, 'maps', 'map_s_01.yaml')
    wait_for_localization = os.path.join(pkg_nav, 'scripts', 'wait_for_localization.py')
    map_frame_seed = os.path.join(pkg_nav, 'scripts', 'map_frame_seed.py')
    initialpose_relay = os.path.join(pkg_nav, 'scripts', 'initialpose_relay.py')
    goal_pose_relay = os.path.join(pkg_nav, 'scripts', 'goal_pose_relay.py')
    depth_cmd_vel_guard = os.path.join(pkg_nav, 'scripts', 'depth_cmd_vel_guard.py')
    auto_localizer = os.path.join(pkg_nav, 'scripts', 'auto_localizer_node.py')

    map_arg = DeclareLaunchArgument('map', default_value=default_map)

    localization_nodes = ['map_server', 'amcl']
    navigation_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    cleanup_actions = [
        ExecuteProcess(
            cmd=[
                'bash', '-lc',
                "pkill -f '[m]ap_server' || true; "
                "pkill -f '[a]mcl' || true; "
                "pkill -f '[l]ifecycle_manager' || true; "
                "pkill -f '[c]ontroller_server' || true; "
                "pkill -f '[p]lanner_server' || true; "
                "pkill -f '[b]t_navigator' || true; "
                "pkill -f '[b]ehavior_server' || true; "
                "pkill -f '[s]moother_server' || true; "
                "pkill -f '[w]aypoint_follower' || true; "
                "pkill -f '[v]elocity_smoother' || true; "
                "pkill -f '[c]ollision_monitor' || true; "
                "pkill -f '[n]av_memory_node.py' || true; "
                "pkill -f '[w]ait_for_localization.py' || true; "
                "pkill -f '[i]nitialpose_relay.py' || true; "
                "pkill -f '[g]oal_pose_relay.py' || true; "
                "pkill -f '[d]epth_cmd_vel_guard.py' || true; "
                "pkill -f '[m]ap_frame_seed.py' || true; "
                "pkill -f '[a]uto_localizer_node.py' || true; "
                "pkill -f '[s]tuck_obstacle_marker_node.py' || true"
            ],
            output='screen',
            name='cleanup_navigation_leftovers',
        ),
    ]

    localization_actions = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[params, {'yaml_filename': LaunchConfiguration('map')}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[params],
            remappings=[('initialpose', '/initialpose_amcl')],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': localization_nodes,
                'bond_timeout': 60.0,
            }],
        ),
    ]

    navigation_actions = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[params],
            remappings=[
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', '/cmd_vel_guard_in'),
            ],
        ),
        ExecuteProcess(
            cmd=[PYTHON_BIN, depth_cmd_vel_guard],
            output='screen',
            name='depth_cmd_vel_guard',
        ),
        ExecuteProcess(
            cmd=[
                PYTHON_BIN,
                '/home/tesla/simple_robot_ws/src/robot_navigation/scripts/nav_memory_node.py',
                '--ros-args',
                '-p',
                ['map_yaml:=', LaunchConfiguration('map')],
            ],
            output='screen',
            name='nav_memory_node',
        ),
        ExecuteProcess(
            cmd=[
                PYTHON_BIN,
                '/home/tesla/simple_robot_ws/src/robot_navigation/scripts/stuck_obstacle_marker_node.py',
            ],
            output='screen',
            name='stuck_obstacle_marker_node',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': navigation_nodes,
                'bond_timeout': 80.0,
            }],
        ),
    ]

    map_frame_seed_action = ExecuteProcess(
        cmd=[PYTHON_BIN, map_frame_seed],
        output='screen',
        name='map_frame_seed',
    )

    initialpose_relay_action = ExecuteProcess(
        cmd=[PYTHON_BIN, initialpose_relay],
        output='screen',
        name='initialpose_relay',
    )

    goal_pose_relay_action = ExecuteProcess(
        cmd=[PYTHON_BIN, goal_pose_relay],
        output='screen',
        name='goal_pose_relay',
    )

    wait_for_localization_action = ExecuteProcess(
        cmd=[PYTHON_BIN, wait_for_localization],
        output='screen',
        name='wait_for_localization',
    )

    # 맵별로 저장된 마지막 위치를 /initialpose로 자동 발행(없으면 AMCL
    # 전역 위치추정 서비스 호출)해서, RViz에서 수동으로 2D Pose Estimate를
    # 찍어주지 않아도 AMCL이 자동으로 자기위치추정을 시작하게 한다.
    auto_localizer_action = ExecuteProcess(
        cmd=[
            PYTHON_BIN, auto_localizer,
            '--ros-args',
            '-p', ['map_yaml:=', LaunchConfiguration('map')],
            '-p', 'restore_saved_pose:=false',
            '-p', 'save_last_pose:=false',
            '-p', 'call_global_localization_if_no_pose:=false',
        ],
        output='screen',
        name='auto_localizer_node',
    )

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        map_arg,
        *cleanup_actions,
        TimerAction(
            period=4.0,
            actions=[
                *localization_actions,
                map_frame_seed_action,
                initialpose_relay_action,
                goal_pose_relay_action,
                auto_localizer_action,
                wait_for_localization_action,
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=wait_for_localization_action,
                        on_exit=navigation_actions,
                    )
                ),
            ],
        ),
    ])
