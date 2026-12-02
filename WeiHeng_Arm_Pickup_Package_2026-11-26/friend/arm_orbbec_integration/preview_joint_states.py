#!/usr/bin/env python3
"""Synthetic joint states. NO HARDWARE ACCESS."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Preview(Node):
    def __init__(self):
        super().__init__("offline_arm_joint_preview")

        self.pub = self.create_publisher(
            JointState,
            "/arm_pose_preview/joint_states",
            10
        )

        self.timer = self.create_timer(
            0.1, self.publish_pose
        )

        self.get_logger().info(
            "SIMULATED POSTURE ONLY"
        )
        self.get_logger().info(
            "A0=0.9 A1=0 A2=0.9 "
            "A3=-1.5 A4=-0.3"
        )
        self.get_logger().info(
            "NO MOTOR COMMANDS"
        )

    def publish_pose(self):
        msg = JointState()
        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.name = [
            "base_joint",
            "joint_1",
            "joint_2",
            "joint_3",
            "joint_4",
            "left_finger_joint"
        ]

        msg.position = [
            1.05,
            0.0,
            0.9,
            -1.5,
            -0.2,
            0.04
        ]

        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Preview()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
