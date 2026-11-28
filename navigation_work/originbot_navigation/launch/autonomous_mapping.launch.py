"""SLAM + Nav2 + optional exploration; motor commands always isolated."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('originbot_navigation')
    nav2 = get_package_share_directory('nav2_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('enable_exploration', default_value='false',
                              description='Generate frontier goals; motor commands stay isolated'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'slam_bringup.launch.py')),
            launch_arguments={'use_key_control': 'false', 'use_ekf': 'false',
                              'cmd_vel_topic': '/cmd_vel_commissioning'}.items()),
        TimerAction(period=4.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
            launch_arguments={'params_file': os.path.join(nav, 'param', 'exploration_nav2.yaml'),
                              'use_sim_time': 'false', 'autostart': 'true',
                              'use_composition': 'False'}.items())]),
        TimerAction(period=12.0, actions=[Node(
            package='explore_lite', executable='explore', name='explore_node',
            output='screen', parameters=[os.path.join(nav, 'config', 'explore.yaml')],
            condition=IfCondition(LaunchConfiguration('enable_exploration')))]),
    ])
