#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():

    root = (
        Path.home()
        / "arm_orbbec_integration"
    )

    urdf = (
        root / "model/my_arm.urdf"
    ).read_text(encoding="utf-8")

    return LaunchDescription([

        # Simulated angles; NO ESP32 connection.
        ExecuteProcess(
            cmd=[
                "python3",
                str(root / "preview_joint_states.py")
            ],
            output="screen"
        ),

        # Publish arm transforms on GLOBAL TF
        # so they join the real Orbbec TF tree.
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="arm_camera_offline_tf",
            parameters=[{
                "robot_description": urdf,
                "publish_frequency": 20.0
            }],
            remappings=[
                (
                    "/joint_states",
                    "/arm_pose_preview/joint_states"
                )
            ],
            output="screen"
        )
    ])
