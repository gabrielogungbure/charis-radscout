"""Re-publish simulator sensor frames and true simulation odometry.

This is deliberately ground truth, not a state estimator or SLAM result.
No motion or hardware transport is provided here.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan, Image
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class StateAdapter(Node):
    def __init__(self):
        super().__init__('radscout_state_adapter')
        self.odom_pub=self.create_publisher(Odometry,'/radscout/odom',10)
        self.imu_pub=self.create_publisher(Imu,'/radscout/imu',qos_profile_sensor_data)
        self.scan_pub=self.create_publisher(LaserScan,'/radscout/scan',qos_profile_sensor_data)
        self.image_pub=self.create_publisher(Image,'/radscout/camera/image_raw',qos_profile_sensor_data)
        self.tf=TransformBroadcaster(self)
        self.create_subscription(Odometry,'/radscout/odom_raw',self.odom,qos_profile_sensor_data)
        self.create_subscription(Imu,'/radscout/imu_raw',self.imu,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/radscout/scan_raw',self.scan,qos_profile_sensor_data)
        self.create_subscription(Image,'/radscout/camera/image_raw_gz',self.image,qos_profile_sensor_data)
    def imu(self,msg):msg.header.frame_id='imu_link';self.imu_pub.publish(msg)
    def scan(self,msg):msg.header.frame_id='lidar_link';self.scan_pub.publish(msg)
    def image(self,msg):msg.header.frame_id='camera_optical_frame';self.image_pub.publish(msg)
    def odom(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        if not all(math.isfinite(x) for x in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):return
        norm=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if norm<1e-8:return
        q.x/=norm;q.y/=norm;q.z/=norm;q.w/=norm
        msg.header.frame_id='odom';msg.child_frame_id='base_link'
        self.odom_pub.publish(msg)
        t=TransformStamped();t.header=msg.header;t.child_frame_id='base_link'
        t.transform.translation.x=p.x;t.transform.translation.y=p.y;t.transform.translation.z=p.z
        t.transform.rotation=q;self.tf.sendTransform(t)

def main(args=None):
    rclpy.init(args=args);node=StateAdapter()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
