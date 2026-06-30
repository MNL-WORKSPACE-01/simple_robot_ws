import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.events import matches_action
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    pkg_navigation = get_package_share_directory('robot_navigation')
    slam_config = os.path.join(pkg_navigation, 'param', 'mapper_params_online_async.yaml')

    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        namespace='',
        parameters=[slam_config, {'use_sim_time': False, 'use_lifecycle_manager': False}],
    )

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam_node),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                ))
            ],
        )
    )

    return LaunchDescription([
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'DEFAULT'),
        ExecuteProcess(
            cmd=[
                'bash', '-lc',
                "pkill -f '[a]sync_slam_toolbox_node.*__node:=slam_toolbox' || true"
            ],
            output='screen',
            name='cleanup_slam_toolbox',
        ),
        TimerAction(
            period=1.0,
            actions=[
                slam_node,
                configure_event,
                activate_event,
            ],
        ),
    ])
