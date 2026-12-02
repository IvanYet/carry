#!/usr/bin/env python3
"""Isolated ROS TF preview. No ros2_control."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    root = (
        Path.home()
        / "arm_orbbec_integration"
    )

    urdf_path = root / "model/my_arm.urdf"
    description = urdf_path.read_text(
        encoding="utf-8"
    )

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="offline_arm_model",
            namespace="/arm_pose_preview",
            parameters=[{
                "robot_description": description
            }],
            remappings=[
                (
                    "/joint_states",
                    "/arm_pose_preview/joint_states"
                ),
                (
                    "/tf",
                    "/arm_pose_preview/tf"
                ),
                (
                    "/tf_static",
                    "/arm_pose_preview/tf_static"
                )
            ],
            output="screen"
        ),
        ExecuteProcess(
            cmd=[
                "python3",
                str(
                    root / "preview_joint_states.py"
                )
            ],
            output="screen"
        )
    ])
