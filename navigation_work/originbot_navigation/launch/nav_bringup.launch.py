#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
nav_bringup.launch.py
一键启动：底盘驱动 + bluesea2 雷达 + Nav2 导航（不含按键控制）

用法:
  # 默认 UART 雷达
  ros2 launch originbot_navigation nav_bringup.launch.py

  # UDP 雷达
  ros2 launch originbot_navigation nav_bringup.launch.py lidar_type:=udp

  # 新终端单独启动按键控制
  ros2 run originbot_teleop originbot_teleop
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ---- 共享目录 ----
    originbot_nav_dir = get_package_share_directory('originbot_navigation')
    originbot_base_dir = get_package_share_directory('originbot_base')
    bluesea2_dir = get_package_share_directory('bluesea2')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # ---- 启动参数 ----
    lidar_type = LaunchConfiguration('lidar_type', default='udp')
    lidar_params_file = LaunchConfiguration('lidar_params_file', default=os.path.join(
        bluesea2_dir, 'params', 'udp_lidar.yaml'))
    map_yaml_path = LaunchConfiguration('map', default=os.path.join(
        originbot_nav_dir, 'maps', 'my_map.yaml'))
    nav2_param_path = LaunchConfiguration('params_file', default=os.path.join(
        originbot_nav_dir, 'param', 'originbot_nav2.yaml'))
    autostart = LaunchConfiguration('autostart', default='false')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # ---- 1. 机器人底盘驱动 + TF (base_footprint, base_link, imu_link, laser_link) ----
    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(originbot_base_dir, 'launch', 'robot.launch.py')),
        launch_arguments={
            'port_name': LaunchConfiguration('port_name'),
            'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
            'use_imu': 'false',
            'pub_odom': 'true',
        }.items(),
    )

    # ---- 2. bluesea2 雷达驱动 ----
    bluesea_lidar = Node(
        name='bluesea_node',
        namespace='/',
        package='bluesea2',
        executable='bluesea2_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'frame_id': 'laser_link',
            'scan_topic': 'scan',
            'cloud_topic': 'bluesea_cloud',
            'type': lidar_type,
        }, lidar_params_file],
    )

    # ---- 3. Nav2 导航（AMCL + Planner + Controller + Costmap + Map Server） ----
    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml_path,
            'autostart': autostart,
            'use_sim_time': use_sim_time,
            'params_file': nav2_param_path,
        }.items(),
    )

    # ---- 按顺序延迟启动，确保底盘 TF 先就绪 ----
    bluesea_delayed = TimerAction(
        period=0.5,
        actions=[bluesea_lidar],
    )

    nav2_delayed = TimerAction(
        period=1.0,
        actions=[nav2_navigation],
    )

    # ---- 日志信息 ----
    log_info = LogInfo(
        msg=['Starting Nav2 navigation with lidar_type: ', lidar_type,
             ', map: ', map_yaml_path]
    )

    return LaunchDescription([
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='cmd_vel_manual',
            description='Base command topic; use cmd_vel only after supervised navigation validation'),
        DeclareLaunchArgument(
            'port_name',
            default_value='serial/by-id/usb-1a86_USB_Serial-if00-port0',
            description='STM32 serial path relative to /dev'),
        DeclareLaunchArgument(
            'lidar_type',
            default_value=lidar_type,
            description='Radar type: uart, udp, vpc'),
        DeclareLaunchArgument(
            'lidar_params_file',
            default_value=lidar_params_file,
            description='Path to bluesea2 radar parameters YAML'),
        DeclareLaunchArgument(
            'map',
            default_value=map_yaml_path,
            description='Full path to map file to load'),
        DeclareLaunchArgument(
            'params_file',
            default_value=nav2_param_path,
            description='Full path to Nav2 param file to load'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true'),
        log_info,
        robot_base,
        bluesea_delayed,
        nav2_delayed,
    ])