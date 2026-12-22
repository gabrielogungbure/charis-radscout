"""Synthetic survey samples, spatial mean markers and durable CSV log."""
import csv
import math
import random
from datetime import datetime,timezone
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker,MarkerArray
from radscout_interfaces.msg import RadiationSample
from .field import SurveyGrid,value_at

class SurveySensor(Node):
    def __init__(self):
        super().__init__('radscout_radiation')
        for k,v in {'sample_hz':2.,'marker_cell_m':.2,'seed':42,'output_dir':'~/.ros/radscout/runs'}.items():self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.grid=SurveyGrid(p('marker_cell_m'))
        self.rng=random.Random(p('seed'))
        self.last=None;self.odom_time=None
        self.pub=self.create_publisher(RadiationSample,'/radscout/radiation/sample',10)
        self.map_pub=self.create_publisher(MarkerArray,'/radscout/radiation/markers',10)
        self.create_subscription(Odometry,'/radscout/odom',self.odom,qos_profile_sensor_data)
        folder=Path(p('output_dir')).expanduser();folder.mkdir(parents=True,exist_ok=True)
        self.path=folder/('survey_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')+'.csv')
        self.log=self.path.open('x',newline='',encoding='utf-8');self.writer=csv.writer(self.log)
        self.writer.writerow(['simulation_seconds','frame','x_m','y_m','synthetic_index','simulated','scenario']);self.log.flush()
        self.create_timer(1/max(.2,min(5.,p('sample_hz'))),self.sample)
        self.get_logger().info(f'Fictional dimensionless survey log: {self.path}')
    def now(self):return self.get_clock().now().nanoseconds/1e9
    def odom(self,msg):
        # Project the fixed rear sensor mount into the horizontal odom plane.
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        n=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if n<1e-8 or not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w)):return
        x,y,z,w=q.x/n,q.y/n,q.z/n,q.w/n
        yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        self.last=(p.x-.14*math.cos(yaw),p.y-.14*math.sin(yaw))
        self.odom_time=self.now()
    def sample(self):
        now=self.now()
        if self.last is None or self.odom_time is None or not 0<=now-self.odom_time<1.:return
        x,y=self.last;v=max(0.,value_at(x,y)+max(-1.5,min(1.5,self.rng.gauss(0,.45))))
        msg=RadiationSample();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='odom'
        msg.position.x=x;msg.position.y=y;msg.position.z=.02;msg.synthetic_index=v;msg.simulated=True;msg.scenario='fictional_training_hall'
        self.pub.publish(msg);self.grid.add(x,y,v)
        self.writer.writerow([f'{now:.3f}','odom',f'{x:.4f}',f'{y:.4f}',f'{v:.4f}',True,msg.scenario]);self.log.flush()
        out=MarkerArray()
        for x,y,mean,count,idx in self.grid.samples():
            m=Marker();m.header=msg.header;m.ns='synthetic_survey_grid';m.id=idx;m.type=Marker.CUBE;m.action=Marker.ADD
            m.pose.position.x=x;m.pose.position.y=y;m.pose.position.z=.025;m.pose.orientation.w=1.
            m.scale.x=self.grid.resolution*.94;m.scale.y=self.grid.resolution*.94;m.scale.z=.025
            t=min(1.,mean/90.)
            m.color.r=float(t);m.color.g=float(.86*(1-t));m.color.b=.30;m.color.a=.83
            out.markers.append(m)
        self.map_pub.publish(out)
    def close(self):
        self.log.close()

def main(args=None):
    rclpy.init(args=args);node=SurveySensor()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.close();node.destroy_node();rclpy.shutdown()
