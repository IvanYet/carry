"""Bring up the real robot, RealSense, Nav2, and Carry My Luggage follower."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('my_robot_bringup')
    nav_share = get_package_share_directory('my_esp_driver')
    carry_share = get_package_share_directory('help_me_carry')

    lidar_port = LaunchConfiguration('lidar_port')
    esp_port = LaunchConfiguration('esp_port')
    params_path = LaunchConfiguration('nav2_params')
    navigation_frame = LaunchConfiguration('navigation_frame')
    guest_id = LaunchConfiguration('guest_id')
    guest_label = LaunchConfiguration('guest_label')
    follow_distance = LaunchConfiguration('follow_distance')
    target_loss_grace = LaunchConfiguration('target_loss_grace')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'serial_port': lidar_port,
            'serial_baudrate': '460800',
            'frame_id': 'lidar_link',
            'channel_type': 'serial',
        }.items(),
    )
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(carry_share, 'launch', 'camera.launch.py')),
    )
    esp = Node(
        package='my_esp_driver', executable='esp_bridge', name='esp_bridge',
        output='screen', parameters=[{'port': esp_port, 'baudrate': 115200}],
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments={'params_file': params_path,
                          'use_sim_time': 'false'}.items(),
    )
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(carry_share, 'launch', 'vision.launch.py')),
        launch_arguments={
            'guest_id': guest_id,
            'guest_label': guest_label,
            'follow_distance': follow_distance,
            'target_loss_grace': target_loss_grace,
            'navigation_frame': navigation_frame,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0',
                              description='Serial device for the configured SLLIDAR C1.'),
        DeclareLaunchArgument('esp_port', default_value='/dev/esp_wheels',
                              description='Serial device used by the ESP32 wheel bridge.'),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(
            nav_share, 'config', 'nav2_params.yaml'), description='Nav2 parameter YAML.'),
        DeclareLaunchArgument('navigation_frame', default_value='odom',
                              description='Odometry frame for local following goals.'),
        DeclareLaunchArgument('guest_id', default_value='guest_1'),
        DeclareLaunchArgument('guest_label', default_value='Guest'),
        DeclareLaunchArgument('follow_distance', default_value='1.4',
                              description='Desired distance behind the enrolled person in metres.'),
        DeclareLaunchArgument('target_loss_grace', default_value='1.25',
                              description='Seconds to retain the target track lock after a miss.'),
        robot, camera, esp, navigation, vision,
    ])
