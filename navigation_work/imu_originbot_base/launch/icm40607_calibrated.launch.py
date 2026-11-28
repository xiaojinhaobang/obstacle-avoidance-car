import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(
        package='originbot_base', executable='originbot_base', output='screen',
        parameters=[os.path.join(get_package_share_directory('originbot_base'), 'launch', 'icm40607_bias.yaml'), {'port_name': 'serial/by-id/usb-1a86_USB_Serial-if00-port0',
                     'use_imu': True, 'imu_raw_mode': True,
                     'imu_accel_range_g': 2.0, 'imu_gyro_range_dps': 500.0,
                     'imu_frame_id': 'icm40607_link', 'pub_odom': False}],
        remappings=[('cmd_vel', '/cmd_vel_imu_commissioning')])])
