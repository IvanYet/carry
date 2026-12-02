"""Launch the RealSense camera independently from vision processing."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    camera_share = get_package_share_directory('realsense2_camera')

    return LaunchDescription([
        DeclareLaunchArgument('camera_namespace', default_value='camera'),
        DeclareLaunchArgument('camera_name', default_value='camera'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(camera_share, 'launch', 'rs_launch.py')),
            launch_arguments={
                'camera_namespace': LaunchConfiguration('camera_namespace'),
                'camera_name': LaunchConfiguration('camera_name'),
                'enable_color': 'true',
                'enable_depth': 'true',
                'align_depth.enable': 'true',
                'depth_module.depth_profile': '640x480x30',
                'rgb_camera.color_profile': '640x480x30',
                # Camera-to-base transforms come from the robot description.
                'publish_tf': 'false',
            }.items(),
        ),
    ])
