import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAMESPACE = 'quadruped'


def generate_launch_description():
    pkg_bringup = get_package_share_directory('quadruped_bringup')
    pkg_description = get_package_share_directory('quadruped_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    model = os.path.join(pkg_description, 'urdf', 'quadruped.urdf')
    control_cfg = os.path.join(pkg_description, 'config', 'quadruped_control.yaml')

    with open(model, 'r') as f:
        robot_description = f.read()

    initial_joint_positions = {
        'front_left_hip_abduction': 0.2253,
        'front_left_hip_flexion': 0.6750,
        'front_left_knee_flexion': 1.3136,
        'front_right_hip_abduction': 0.2253,
        'front_right_hip_flexion': -0.6750,
        'front_right_knee_flexion': -1.3136,
        'rear_left_hip_abduction': -0.2253,
        'rear_left_hip_flexion': 0.6750,
        'rear_left_knee_flexion': 1.3136,
        'rear_right_hip_abduction': -0.2253,
        'rear_right_hip_flexion': -0.6750,
        'rear_right_knee_flexion': -1.3136,
    }

    spawn_args = ['-file', model, '-entity', 'quadruped', '-z', '0.05']
    for name, value in initial_joint_positions.items():
        spawn_args += ['-J', f'{name}:={value:+.4f}']

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gait', default_value='trot'),
        DeclareLaunchArgument('balance', default_value='pid'),
        DeclareLaunchArgument('world', default_value='flat'),
        DeclareLaunchArgument('contact_gated', default_value='false'),
        DeclareLaunchArgument('slope_compensation', default_value='false'),
        DeclareLaunchArgument('grf_distribution', default_value='false'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': os.path.join(pkg_bringup, 'worlds',
                                                   LaunchConfiguration('world') + '.world'),
                              'gui': LaunchConfiguration('gui')}.items(),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen',
        ),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=spawn_args,
            output='screen',
        ),

        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=NAMESPACE,
            parameters=[{'robot_description': robot_description}, control_cfg],
            output='screen',
        ),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager',
                       f'/{NAMESPACE}/controller_manager'],
            output='screen',
        ),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_group_position_controller', '--controller-manager',
                       f'/{NAMESPACE}/controller_manager'],
            output='screen',
        ),

        Node(
            package='quadruped_controller',
            executable='quadruped_controller',
            name='quadruped_controller',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'gait': LaunchConfiguration('gait'),
                'balance': LaunchConfiguration('balance'),
                'contact_gated': LaunchConfiguration('contact_gated'),
                'slope_compensation': LaunchConfiguration('slope_compensation'),
                'grf_distribution': LaunchConfiguration('grf_distribution'),
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg_description, 'rviz', 'quadruped.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])