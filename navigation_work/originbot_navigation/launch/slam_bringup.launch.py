#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
slam_bringup.launch.py
一键启动：底盘驱动 + bluesea2 雷达 + slam_toolbox 建图 + originbot 按键控制

用法:
  # 使用 UART 雷达（默认含按键控制）
  ros2 launch originbot_navigation slam_bringup.launch.py lidar_type:=uart

  # 使用 UDP 雷达
  ros2 launch originbot_navigation slam_bringup.launch.py lidar_type:=udp

  # 禁用按键控制
  ros2 launch originbot_navigation slam_bringup.launch.py lidar_type:=uart use_key_control:=false

  # 带 EKF 里程计融合
  ros2 launch originbot_navigation slam_bringup.launch.py lidar_type:=uart use_ekf:=true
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
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ---- 共享目录 ----
    originbot_nav_dir = get_package_share_directory('originbot_navigation')
    originbot_base_dir = get_package_share_directory('originbot_base')
    bluesea2_dir = get_package_share_directory('bluesea2')

    # ---- 启动参数 ----
    lidar_type = LaunchConfiguration('lidar_type', default='udp')
    lidar_params_file = LaunchConfiguration('lidar_params_file', default=os.path.join(
        bluesea2_dir, 'params', 'udp_lidar.yaml'))
    slam_params_file = LaunchConfiguration('slam_params_file', default=os.path.join(
        originbot_nav_dir, 'config', 'slam_toolbox.yaml'))
    use_ekf = LaunchConfiguration('use_ekf', default='false')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    use_key_control = LaunchConfiguration('use_key_control', default='false')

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

    # ---- 3. slam_toolbox 建图 ----
    slam_toolbox_node = Node(
        name='slam_toolbox',
        namespace='/',
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        output='screen',
        parameters=[slam_params_file, {'use_sim_time': use_sim_time}],
    )

    # ---- 4. originbot 按键控制（可选，默认开启） ----
    key_control_node = Node(
        name='originbot_teleop',
        namespace='/',
        package='originbot_teleop',
        executable='originbot_teleop',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(use_key_control),
    )

    # ---- 5. EKF 里程计融合（可选） ----
    ekf_odom = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(originbot_nav_dir, 'launch', 'odom_ekf.launch.py')),
        condition=IfCondition(use_ekf),
    )

    # ---- 按顺序延迟启动，确保底盘 TF 先就绪 ----
    bluesea_delayed = TimerAction(
        period=0.5,
        actions=[bluesea_lidar],
    )

    slam_delayed = TimerAction(
        period=1.0,
        actions=[slam_toolbox_node],
    )

    key_control_delayed = TimerAction(
        period=1.5,
        actions=[key_control_node],
    )

    # ---- 日志信息 ----
    log_info = LogInfo(
        msg=['Starting SLAM bringup (slam_toolbox) with lidar_type: ', lidar_type]
    )

    return LaunchDescription([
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
            'slam_params_file',
            default_value=slam_params_file,
            description='Path to slam_toolbox parameters YAML'),
        DeclareLaunchArgument(
            'use_ekf',
            default_value=use_ekf,
            description='Enable EKF odometry fusion'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'use_key_control',
            default_value=use_key_control,
            description='Enable originbot keyboard teleop'),
        log_info,
        robot_base,
        bluesea_delayed,
        slam_delayed,
        key_control_delayed,
        ekf_odom,
    ])