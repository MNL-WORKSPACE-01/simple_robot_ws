import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_nav = get_package_share_directory('robot_navigation')
    default_path = os.path.join(pkg_nav, 'maps', 'map')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_path',
            default_value=default_path,
            description='저장할 맵 경로 (확장자 제외)'
        ),
        ExecuteProcess(
            cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli',
                 '-f', LaunchConfiguration('map_path'),
                 '--ros-args', '-p', 'save_map_timeout:=5.0'],
            output='screen',
            name='map_saver'
        ),
    ])
