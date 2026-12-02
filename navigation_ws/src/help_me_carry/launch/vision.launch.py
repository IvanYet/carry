"""Launch guest vision and following independently from the camera driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('guest_id', default_value='guest_1'),
        DeclareLaunchArgument('guest_label', default_value='Guest'),
        DeclareLaunchArgument('follow_distance', default_value='1.4'),
        DeclareLaunchArgument('target_loss_grace', default_value='1.25'),
        DeclareLaunchArgument('navigation_frame', default_value='odom'),
        Node(
            package='help_me_carry',
            executable='carry_follow',
            name='carry_follow',
            output='screen',
            parameters=[{
                'guest_id': LaunchConfiguration('guest_id'),
                'guest_label': LaunchConfiguration('guest_label'),
                'follow_distance': LaunchConfiguration('follow_distance'),
                'target_loss_grace': LaunchConfiguration('target_loss_grace'),
                'navigation_frame': LaunchConfiguration('navigation_frame'),
                'show_window': True,
            }],
        ),
    ])
