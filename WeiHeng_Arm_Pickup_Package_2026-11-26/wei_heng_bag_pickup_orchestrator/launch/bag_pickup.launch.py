"""Start the bag-pickup orchestrator. It starts/stops the arm programs itself.

Run AFTER online_slam_nav.launch.py (same terminal setup: source ros_env.sh).
Do NOT run follow_guest.launch.py at the same time; start it after CARRY_READY.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('wei_heng_bag_pickup_orchestrator'),
                       'config', 'bag_pickup.yaml')
    base = ParameterValue(LaunchConfiguration('allow_base_motion'), value_type=bool)
    arm = ParameterValue(LaunchConfiguration('allow_arm_motion'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('allow_base_motion', default_value='false'),
        DeclareLaunchArgument('allow_arm_motion', default_value='false'),
        Node(
            package='wei_heng_bag_pickup_orchestrator',
            executable='bag_pickup_orchestrator',
            name='bag_pickup_orchestrator',
            output='screen',
            emulate_tty=True,
            parameters=[cfg, {'allow_base_motion': base, 'allow_arm_motion': arm}],
            # SIGINT lets the node send C21STOP and stop the arm programs cleanly.
            sigterm_timeout='25', sigkill_timeout='30',
        ),
    ])
