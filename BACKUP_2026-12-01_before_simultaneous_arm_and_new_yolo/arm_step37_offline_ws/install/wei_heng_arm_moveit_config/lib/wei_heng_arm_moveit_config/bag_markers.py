#!/usr/bin/env python3
"""Read-only visualization of three measured bag-contact points (not a grasp command)."""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker,MarkerArray
from geometry_msgs.msg import Point

# Means from the three complete Step36B-7D observations, in base_link metres.
LEFT=(0.2427,0.5080,-0.1577)
RIGHT=(0.3096,0.4694,-0.1430)
MID=tuple((a+b)/2 for a,b in zip(LEFT,RIGHT))

class Markers(Node):
    def __init__(self):
        super().__init__('step37_bag_markers')
        self.pub=self.create_publisher(MarkerArray,'/step37/bag_markers',10)
        self.timer=self.create_timer(0.5,self.publish_markers)
        self.get_logger().info('Measured bag points (provisional TF calibration), read-only display')
    def sphere(self,id,coord,color,scale):
        m=Marker();m.header.frame_id='base_link';m.header.stamp=self.get_clock().now().to_msg()
        m.ns='step37_observed_contacts';m.id=id;m.type=Marker.SPHERE;m.action=Marker.ADD
        m.pose.position.x,m.pose.position.y,m.pose.position.z=coord
        m.pose.orientation.w=1.0
        m.scale.x=m.scale.y=m.scale.z=scale
        m.color.r,m.color.g,m.color.b=color;m.color.a=0.95
        return m
    def publish_markers(self):
        arr=MarkerArray()
        arr.markers=[self.sphere(1,LEFT,(0.15,0.65,0.98),0.016),
                     self.sphere(2,RIGHT,(0.15,0.65,0.98),0.016),
                     self.sphere(3,MID,(0.17,0.95,0.50),0.024)]
        line=Marker();line.header.frame_id='base_link';line.header.stamp=self.get_clock().now().to_msg()
        line.ns='step37_observed_contacts';line.id=4;line.type=Marker.LINE_STRIP;line.action=Marker.ADD
        line.pose.orientation.w=1.0;line.scale.x=0.004
        line.color.r=0.1;line.color.g=0.8;line.color.b=0.95;line.color.a=1.0
        for coord in (LEFT,RIGHT):
            p=Point();p.x,p.y,p.z=coord;line.points.append(p)
        arr.markers.append(line)
        label=Marker();label.header.frame_id='base_link';label.header.stamp=self.get_clock().now().to_msg()
        label.ns='step37_observed_contacts';label.id=5;label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD
        label.pose.orientation.w=1.0
        label.pose.position.x=MID[0];label.pose.position.y=MID[1];label.pose.position.z=MID[2]+0.06
        label.scale.z=0.027;label.color.r=1.0;label.color.g=0.95;label.color.b=0.20;label.color.a=1.0
        label.text='BAG RIM MIDPOINT (UNVERIFIED EXTRINSICS)'
        arr.markers.append(label)
        self.pub.publish(arr)

def main():
    rclpy.init();node=Markers()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
