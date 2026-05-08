from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_rviz = LaunchConfiguration('use_rviz')
    auto_follow = LaunchConfiguration('auto_follow')

    target_tracker_node = Node(
        package='person_follower',
        executable='target_tracker',
        name='target_tracker',
        output='screen'
    )

    follow_controller_node = Node(
        package='person_follower',
        executable='follow_controller',
        name='follow_controller',
        output='screen'
    )

    safety_supervisor_node = Node(
        package='person_follower',
        executable='safety_supervisor',
        name='safety_supervisor',
        output='screen'
    )

    person_follower_node = Node(
        package='person_follower',
        executable='person_follower',
        name='person_follower',
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz)
    )

    send_follow_cmd = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'topic', 'pub', '--once',
                    '/think/ctrl_cmd',
                    'std_msgs/msg/String',
                    '{data: follow}'
                ],
                output='screen'
            )
        ],
        condition=IfCondition(auto_follow)
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2'
        ),
        DeclareLaunchArgument(
            'auto_follow',
            default_value='true',
            description='Publish one follow command after startup'
        ),

        target_tracker_node,
        follow_controller_node,
        safety_supervisor_node,
        person_follower_node,
        rviz_node,
        send_follow_cmd,
    ])
