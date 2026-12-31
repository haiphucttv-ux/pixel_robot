#!/usr/bin/env python3

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('view_robot_pkg')
    slam_dir = get_package_share_directory('slam_toolbox')

    lidar_type = LaunchConfiguration('lidar_type')
    lidar_ip = LaunchConfiguration('lidar_ip')
    lidar_port = LaunchConfiguration('lidar_port')
    lidar_baud = LaunchConfiguration('lidar_baud')
    lidar_frame = LaunchConfiguration('lidar_frame')
    scan_mode = LaunchConfiguration('scan_mode')
    use_rviz = LaunchConfiguration('use_rviz')

    slam_params_file = PathJoinSubstitution([pkg_dir, 'config', 'lidar_only_slam.yaml'])
    rviz_config_file = PathJoinSubstitution([pkg_dir, 'rviz', 'lidar_mapping.rviz'])

    # 1. Real LiDAR driver (SICK TiM571 default, or RPLiDAR via lidar_type:=rplidar -> /scan)
    lidar_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_dir, 'launch', 'single_lidar.launch.py'])
        ),
        launch_arguments={
            'lidar_type': lidar_type,
            'lidar_ip': lidar_ip,
            'lidar_port': lidar_port,
            'lidar_baud': lidar_baud,
            'lidar_frame': lidar_frame,
            'scan_mode': scan_mode,
            'use_rviz': 'false',
        }.items(),
    )

    # 2. Static TF: base_link -> lidar_link (LiDAR-only, no robot chassis needed)
    base_to_lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_lidar_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', lidar_frame,
        ],
        output='screen',
    )

    # 3. 2D Laser Odometry from /scan (publishes odom -> base_link without STM32/encoders)
    icp_odom = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        parameters=[{
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'use_sim_time': False,
            'qos': 2,
            'Reg/Force3DoF': 'true',
            'Icp/VoxelSize': '0.05',
            'Icp/MaxCorrespondenceDistance': '0.25',
            'Icp/PointToPlaneMinComplexity': '0.04',
            'Icp/MaxTranslation': '1.0',
            'Odom/ResetCountdown': '1',
            'OdomF2M/ScanSubtractRadius': '0.05',
            'OdomF2M/ScanMaxSize': '5000',
        }],
        remappings=[('scan', '/scan')],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    # 4. SLAM Toolbox (starts after TF & icp_odometry are ready)
    slam_toolbox = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([slam_dir, 'launch', 'online_async_launch.py'])
                ),
                launch_arguments={
                    'use_sim_time': 'false',
                    'slam_params_file': slam_params_file,
                }.items(),
            )
        ],
    )

    # 5. RViz2 configured for live 2D room mapping
    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': False}],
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
            'use_rviz',
            default_value='true',
            description='Launch RViz2 for live room map visualization',
        ),
        lidar_driver,
        base_to_lidar_tf,
        icp_odom,
        slam_toolbox,
        rviz_node,
    ])
