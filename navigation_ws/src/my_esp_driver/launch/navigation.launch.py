import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 1. Package Directories
    bringup_dir = get_package_share_directory('my_esp_driver')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    default_params_path = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')
    default_rviz_path = os.path.join(bringup_dir, 'config', 'lidar.rviz')

    # 3. Launch Configurations
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # 4. Declare Arguments
    declare_params_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_path,
        description='Full path to nav2_params.yaml'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock (false for real robot)'
    )

    # Navigation-only bringup uses rolling odometry-frame costmaps.
    nav2_bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true',
        }.items()
    )

    # 6. RViz2 Node
    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', default_rviz_path],
        parameters=[{'use_sim_time': False}],
        output='screen'
    )

    return LaunchDescription([
        declare_params_cmd,
        declare_use_sim_time_cmd,
        nav2_bringup_cmd,
        rviz_cmd
    ])
