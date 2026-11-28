import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('originbot_base')
    urdf_file = os.path.join(pkg_dir, 'urdf', 'originbot.urdf')

    cmd_vel_topic_arg = DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel')

    port_name_arg = DeclareLaunchArgument('port_name', default_value='ttyUSB1',
                                          description='usb bus name, e.g. ttyUSB1')

    correct_factor_vx_arg = DeclareLaunchArgument('correct_factor_vx', default_value='0.898',
                                                  description='correct factor vx, e.g. 0.9')

    correct_factor_vth_arg = DeclareLaunchArgument('correct_factor_vth', default_value='0.874',
                                                   description='correct factor vth, e.g. 0.9')

    auto_stop_on_arg = DeclareLaunchArgument('auto_stop_on', default_value='true',
                                             description='auto stop if no cmd received, true or true')

    use_imu_arg = DeclareLaunchArgument('use_imu', default_value='false',
                                        description='if has imu sensor to drive')

    pub_odom_arg = DeclareLaunchArgument('pub_odom', default_value='true',
                                         description='publish odom to base_footprint tf, true or true')

    # robot_state_publisher: 从 URDF 发布所有固定 TF
    #   base_footprint→base_link (z=0.0285)
    #   base_link→laser_link (x=0.035, z=0.0865)
    #   base_link→imu_link
    #   底盘→驱动轮静态偏移
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': open(urdf_file).read(),
            'use_sim_time': False,
        }]
    )

    # joint_state_publisher: 发布轮子关节状态（continuous 关节默认值=0）
    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    originbot_base_node = Node(
        package='originbot_base',
        executable='originbot_base',
        output='screen',
        remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
        parameters=[{
            'port_name': LaunchConfiguration('port_name'),
            'correct_factor_vx': LaunchConfiguration('correct_factor_vx'),
            'correct_factor_vth': LaunchConfiguration('correct_factor_vth'),
            'auto_stop_on': LaunchConfiguration('auto_stop_on'),
            'use_imu': LaunchConfiguration('use_imu'),
            'pub_odom': LaunchConfiguration('pub_odom'),
        }]
    )

    return LaunchDescription([
        cmd_vel_topic_arg,
        port_name_arg,
        correct_factor_vx_arg,
        correct_factor_vth_arg,
        auto_stop_on_arg,
        use_imu_arg,
        pub_odom_arg,
        robot_state_pub,
        joint_state_pub,
        originbot_base_node,
    ])
