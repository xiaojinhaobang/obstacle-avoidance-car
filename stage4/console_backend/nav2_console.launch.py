#!/usr/bin/env python3
"""Nav2 servers for the navigation console (no map_server, no AMCL, no lidar).

SLAM Toolbox owns /map and map->odom; the EKF owns /odometry/filtered and
odom->base_link. This launch adds planner/controller/behavior/BT plus the
nav_manager safety gate, which is the only publisher of the bridge command
topic.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declared = [
        DeclareLaunchArgument(
            'params_file',
            default_value='/home/sunrise/console_stack/nav2_params.yaml'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]

    lifecycle_nodes = ['controller_server', 'planner_server',
                       'behavior_server', 'bt_navigator']

    nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file],
            remappings=[('cmd_vel', '/cmd_vel')]),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file]),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file]),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file]),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'bond_timeout': 4.0,
                'node_names': lifecycle_nodes,
            }]),
        ExecuteProcess(
            cmd=['python3', '/home/sunrise/console_stack/nav_manager.py',
                 '--ros-args', '--params-file', params_file],
            name='nav_manager',
            output='screen'),
    ]

    return LaunchDescription(declared + nodes)
