"""Brings up the full SO-101 arm stack: hardware driver, perception, task server.

    ros2 launch patrol_arm arm_bringup.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package="patrol_arm",
            executable="arm_driver_node",
            name="arm_driver_node",
            output="screen",
        ),
        Node(
            package="patrol_arm",
            executable="arm_perception_node",
            name="arm_perception_node",
            output="screen",
        ),
        Node(
            package="patrol_arm",
            executable="arm_task_server",
            name="arm_task_server",
            output="screen",
        ),
    ])
