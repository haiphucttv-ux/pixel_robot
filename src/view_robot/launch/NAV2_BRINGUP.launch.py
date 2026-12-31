from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # ----------------------------------------------------
    # 1. INIT PACKAGE & DIRECTORIES
    # ----------------------------------------------------
    PACKAGE_NAME = 'view_robot_pkg'
    pkg_dir = get_package_share_directory(PACKAGE_NAME)

    # ----------------------------------------------------
    # 2. DECLARE ARGUMENTS
    # ----------------------------------------------------
    nav2_params_file = PathJoinSubstitution([pkg_dir, 'config', 'nav2_params.yaml'])
    map_file_path = PathJoinSubstitution([pkg_dir, 'maps', 'X5_08042026.yaml'])

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='False')

    ekf_startup_delay_arg = DeclareLaunchArgument(
        'ekf_startup_delay',
        default_value='0.0',
        description='Seconds to wait after EKF starts before launching localization/navigation'
    )

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=map_file_path,
        description='Full path to map yaml file to load'
    )

    # ----------------------------------------------------
    # 3. VISUALIZATION & STATE ESTIMATION
    #    (micro_ros_agent and LiDAR are managed separately)
    # ----------------------------------------------------
    robot_state_and_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_dir, 'launch', 'view_robot.launch.py'])
        ),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()
    )

    ekf_yaml = PathJoinSubstitution([pkg_dir, 'config', 'ekf.yaml'])
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_yaml],
    )

    # ----------------------------------------------------
    # 4. LOCALIZATION (Map + AMCL) & NAVIGATION
    # ----------------------------------------------------
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_dir, 'launch', 'zackon_localization.launch.py'])
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': nav2_params_file
        }.items()
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_dir, 'launch', 'zackon_navigation.launch.py'])
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': nav2_params_file,
            'start_velocity_arbiter': LaunchConfiguration('start_velocity_arbiter')
        }.items()
    )

    delayed_localization_and_navigation = TimerAction(
        period=LaunchConfiguration('ekf_startup_delay'),
        actions=[
            localization_launch,
            navigation_launch,
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_velocity_arbiter', default_value='true'),
        map_arg,
        use_sim_time_arg,
        ekf_startup_delay_arg,
        robot_state_and_rviz,
        ekf_node,
        delayed_localization_and_navigation,
    ])
