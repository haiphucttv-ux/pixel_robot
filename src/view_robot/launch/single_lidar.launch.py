#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('view_robot_pkg')
    sllidar_dir = get_package_share_directory('sllidar_ros2')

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

    sllidar_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([sllidar_dir, 'launch', 'sllidar_s2_launch.py'])
        ),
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
            'lidar_port',
            default_value='/dev/ttyUSB0',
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
        sllidar_driver,
        rsp_node,
        rviz_node,
    ])
