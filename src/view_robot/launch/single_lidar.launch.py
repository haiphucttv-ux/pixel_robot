#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('view_robot_pkg')
    sick_dir = get_package_share_directory('sick_scan_xd')
    sllidar_dir = get_package_share_directory('sllidar_ros2')

    lidar_type = LaunchConfiguration('lidar_type')
    lidar_ip = LaunchConfiguration('lidar_ip')
    lidar_tcp_port = LaunchConfiguration('lidar_tcp_port')
    lidar_min_ang = LaunchConfiguration('lidar_min_ang')
    lidar_max_ang = LaunchConfiguration('lidar_max_ang')
    lidar_port = LaunchConfiguration('lidar_port')
    lidar_baud = LaunchConfiguration('lidar_baud')
    lidar_frame = LaunchConfiguration('lidar_frame')
    scan_mode = LaunchConfiguration('scan_mode')
    inverted = LaunchConfiguration('inverted')
    angle_compensate = LaunchConfiguration('angle_compensate')
    use_rviz = LaunchConfiguration('use_rviz')

    urdf_path = os.path.join(pkg_dir, 'urdf', 'robot_description.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    sick_tim571_driver = Node(
        condition=IfCondition(EqualsSubstitution(lidar_type, 'sick_tim571')),
        package='sick_scan_xd',
        executable='sick_generic_caller',
        output='screen',
        arguments=[
            PathJoinSubstitution([sick_dir, 'launch', 'sick_tim_5xx_ASCII.launch']),
            ['hostname:=', lidar_ip],
            ['frame_id:=', lidar_frame],
            ['min_ang:=', lidar_min_ang],
            ['max_ang:=', lidar_max_ang],
            'laserscan_topic:=/scan',
            'tf_publish_rate:=0.0',
        ],
    )

    sllidar_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([sllidar_dir, 'launch', 'sllidar_s2_launch.py'])
        ),
        condition=IfCondition(EqualsSubstitution(lidar_type, 'rplidar')),
        launch_arguments={
            'channel_type': 'serial',
            'serial_port': lidar_port,
            'serial_baudrate': lidar_baud,
            'frame_id': lidar_frame,
            'inverted': inverted,
            'angle_compensate': angle_compensate,
            'scan_mode': scan_mode,
        }.items(),
    )

    rsp_node = Node(
        condition=IfCondition(use_rviz),
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([pkg_dir, 'rviz', 'default_view.rviz'])],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_type',
            default_value='sick_tim571',
            description='LiDAR driver: sick_tim571 or rplidar',
        ),
        DeclareLaunchArgument(
            'lidar_ip',
            default_value='192.168.3.150',
            description='Ethernet IP address of SICK TiM571 LiDAR',
        ),
        DeclareLaunchArgument(
            'lidar_tcp_port',
            default_value='2112',
            description='TCP port of SICK TiM571 LiDAR',
        ),
        DeclareLaunchArgument(
            'lidar_min_ang',
            default_value='-1.570796327',
            description='Minimum scan angle in radians for SICK TiM571 (-90 deg default)',
        ),
        DeclareLaunchArgument(
            'lidar_max_ang',
            default_value='1.570796327',
            description='Maximum scan angle in radians for SICK TiM571 (+90 deg default)',
        ),
        DeclareLaunchArgument(
            'lidar_port',
            default_value='/dev/rplidar',
            description='USB serial port connected to the LiDAR',
        ),
        DeclareLaunchArgument(
            'lidar_baud',
            default_value='1000000',
            description='Serial baudrate for the LiDAR',
        ),
        DeclareLaunchArgument(
            'lidar_frame',
            default_value='lidar_link',
            description='TF frame_id for published /scan messages',
        ),
        DeclareLaunchArgument(
            'scan_mode',
            default_value='Standard',
            description='RPLiDAR scan mode',
        ),
        DeclareLaunchArgument(
            'inverted',
            default_value='false',
            description='Invert scan data direction',
        ),
        DeclareLaunchArgument(
            'angle_compensate',
            default_value='true',
            description='Enable angle compensation',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch robot_state_publisher and RViz2 for standalone testing',
        ),
        sick_tim571_driver,
        sllidar_driver,
        rsp_node,
        rviz_node,
    ])
