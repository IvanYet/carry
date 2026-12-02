#!/usr/bin/env python3
"""Pure simulated static start state. No serial, no motor commands, no subscriptions."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

NAMES=['base_joint','joint_1','joint_2','joint_3','joint_4','left_finger_joint']
START=[1.0460,-0.3485,0.9012,-1.4999,-0.2000,0.035]

class OfflineState(Node):
    def __init__(self):
        super().__init__('step37_offline_joint_states')
        self.pub=self.create_publisher(JointState,'/joint_states',10)
        self.timer=self.create_timer(0.05,self.publish_state)
        self.get_logger().warn('OFFLINE SIMULATION: fixed Step36B-7A pose; NO ESP32/USB/real control')
    def publish_state(self):
        m=JointState();m.header.stamp=self.get_clock().now().to_msg()
        m.name=NAMES.copy();m.position=START.copy()
        self.pub.publish(m)

def main():
    rclpy.init();node=OfflineState()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
