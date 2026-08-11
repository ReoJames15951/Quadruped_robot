from launch import LaunchDescription
from launch.arguments import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gait', default_value='trot'),
        DeclareLaunchArgument('balance', default_value='pid'),
        DeclareLaunchArgument('stride_frequency', default_value='1.8'),
        Node(
            package='quadruped_controller',
            executable='quadruped_controller',
            name='quadruped_controller',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'gait': LaunchConfiguration('gait'),
                'balance': LaunchConfiguration('balance'),
                'stride_frequency': LaunchConfiguration('stride_frequency'),
            }],
        ),
    ])