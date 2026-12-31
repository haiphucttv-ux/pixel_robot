import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # ----------------------------------------------------
    # 1. INIT PACKAGE & DIRECTORIES
    # ----------------------------------------------------
    PACKAGE_NAME = 'view_robot_pkg' 
    pkg_dir = get_package_share_directory(PACKAGE_NAME)
    slam_dir = get_package_share_directory('slam_toolbox')
    
    # ----------------------------------------------------
    # 2. DECLARE ARGUMENTS
    # ----------------------------------------------------
    
    # File Config for Recording Map
    slam_params_file = PathJoinSubstitution([pkg_dir, 'config', 'mapper_params_online_async.yaml'])
    # Params for lidar
    lidar_type_arg = DeclareLaunchArgument(
        'lidar_type',
        default_value='sick_tim571',
        description='LiDAR driver: sick_tim571 or rplidar'
    )
    lidar_ip_arg = DeclareLaunchArgument(
        'lidar_ip',
        default_value='192.168.3.150',
        description='Ethernet IP address of SICK TiM571 LiDAR'
    )
    lidar_frame_arg = DeclareLaunchArgument('lidar_frame', default_value='lidar_link')
    lidar_port_arg = DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar')
    lidar_baud_arg = DeclareLaunchArgument('lidar_baud', default_value='1000000')
    scan_mode_arg = DeclareLaunchArgument('scan_mode', default_value='Standard')
    start_micro_ros_agent_arg = DeclareLaunchArgument(
        'start_micro_ros_agent',
        default_value='true',
        description='Start micro_ros_agent UDP 8888 inside MAP_GENERATING'
    )
    start_lidar_arg = DeclareLaunchArgument(
        'start_lidar',
        default_value='true',
        description='Start single_lidar inside MAP_GENERATING'
    )
    
    # Simulation Time
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='False')

    # ----------------------------------------------------
    # 3. HARDWARE SECTION
    # ----------------------------------------------------
    
    # 3.1 Robot State Publisher
    robot_state_and_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_dir, 'launch', 'view_robot.launch.py'])
        ),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()
    )
    # 3.2 Node Micro-ROS
    micro_ros_agent = Node(
        condition=IfCondition(LaunchConfiguration('start_micro_ros_agent')),
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        arguments=['udp4', '--port', '8888'],
        output='screen'
    )

    # 3.3 Single LiDAR (SICK TiM571 default, or RPLiDAR via lidar_type:=rplidar)
    lidar_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_dir, 'launch', 'single_lidar.launch.py'])
        ),
        condition=IfCondition(LaunchConfiguration('start_lidar')),
        launch_arguments={
            'lidar_type': LaunchConfiguration('lidar_type'),
            'lidar_ip': LaunchConfiguration('lidar_ip'),
            'lidar_port': LaunchConfiguration('lidar_port'),
            'lidar_baud': LaunchConfiguration('lidar_baud'),
            'lidar_frame': LaunchConfiguration('lidar_frame'),
            'scan_mode': LaunchConfiguration('scan_mode'),
            'use_rviz': 'false',
        }.items()
    )

    # ----------------------------------------------------
    # 4. MAPPING SECTION (SLAM TOOLBOX)
    # ----------------------------------------------------
    # Using for recording map
    #When you want to storage map in rviz, use this cmd 'ros2 run nav2_map_server map_saver_cli -f <map_name>'
    # Change <map name> with your name you want to change to save map. Map will be saved in the folder 'maps' of this package
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([slam_dir, 'launch', 'online_async_launch.py'])
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'slam_params_file': slam_params_file
        }.items()
    )

    # ----------------------------------------------------
    # 5. Estimate pose 
    # ----------------------------------------------------
    ekf_yaml = PathJoinSubstitution([pkg_dir, 'config', 'ekf.yaml'])
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_yaml],
        #remappings=[('odom', '/odometry/filtered')],
    )

    # ----------------------------------------------------
    # 6. RETURN
    # ----------------------------------------------------
    return LaunchDescription([
        DeclareLaunchArgument('start_velocity_arbiter', default_value='true'),
        Node(package='view_robot_pkg', executable='velocity_arbiter', name='velocity_arbiter',
             condition=IfCondition(LaunchConfiguration('start_velocity_arbiter')),
             parameters=[os.path.join(pkg_dir, 'config', 'twist_mux.yaml')]),
        # --- Arguments ---
        lidar_type_arg,
        lidar_ip_arg,
        lidar_frame_arg,
        lidar_port_arg,
        lidar_baud_arg,
        scan_mode_arg,
        use_sim_time_arg,
        start_micro_ros_agent_arg,
        start_lidar_arg,
        
        # --- Hardware  ---
        robot_state_and_rviz,
        micro_ros_agent,
        lidar_driver,
        
        # --- Estimate pose and record map ---
        ekf_node,
        slam_node, 

    ])
