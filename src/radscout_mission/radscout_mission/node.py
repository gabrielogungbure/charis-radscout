"""ROS 2 operator-approved survey mission, logging and status."""
import json,math
from pathlib import Path
from datetime import datetime,timezone
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from radscout_interfaces.msg import RadiationSample
from radscout_safety.policy import scan_clearance
from .core import SurveyMission,Pose

class MissionNode(Node):
    def __init__(self):
        super().__init__('radscout_mission')
        defaults={'waypoints_xy':[1.1,0.,1.7,-.9,0.,-1.5],'arrival_radius':.24,'cruise_speed':.075,'yaw_limit':.15,'sample_duration':3.,'survey_index_limit':85.,'leg_timeout':120.,'stagnation_timeout':25.,'output_dir':'~/.ros/radscout/runs'}
        for k,v in defaults.items():self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        wp=p('waypoints_xy')
        if not wp or len(wp)%2:raise ValueError('waypoints_xy must contain xy pairs')
        self.mission=SurveyMission(list(zip(wp[::2],wp[1::2])),p('arrival_radius'),p('cruise_speed'),p('yaw_limit'),p('sample_duration'),p('survey_index_limit'),p('leg_timeout'),p('stagnation_timeout'))
        self.pose=None;self.pose_t=None;self.clearance=None;self.scan_t=None;self.index=None;self.index_t=None
        self.supervisor='DISABLED';self.supervisor_t=None
        self.last_status=None
        self.pub=self.create_publisher(Twist,'/radscout/mission/cmd_vel',10)
        self.status_pub=self.create_publisher(String,'/radscout/mission/status',10)
        self.create_subscription(Odometry,'/radscout/odom',self.odom,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/radscout/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(RadiationSample,'/radscout/radiation/sample',self.sample,10)
        self.create_subscription(String,'/radscout/motion_state',self.safety_state,10)
        self.create_service(Trigger,'/radscout/mission/start',self.start)
        self.create_service(Trigger,'/radscout/mission/abort',self.abort)
        self.create_timer(.1,self.tick)
        folder=Path(p('output_dir')).expanduser();folder.mkdir(parents=True,exist_ok=True)
        self.log_path=folder/('mission_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')+'.jsonl')
        self.log=self.log_path.open('x',encoding='utf-8')
        self.get_logger().info(f'Mission idle; supervision required. Events: {self.log_path}')
    def now(self):return self.get_clock().now().nanoseconds/1e9
    def fresh(self,t,age=1.):return t is not None and 0<=self.now()-t<=age
    def safety_state(self,msg):self.supervisor=msg.data;self.supervisor_t=self.now()
    def enabled(self):return self.supervisor=='ENABLED_MISSION' and self.fresh(self.supervisor_t,.5)
    def odom(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        n=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w)) or n<1e-8:return
        x,y,z,w=q.x/n,q.y/n,q.z/n,q.w/n
        self.pose=Pose(p.x,p.y,math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)));self.pose_t=self.now()
    def scan(self,msg):self.clearance=scan_clearance(msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max);self.scan_t=self.now()
    def sample(self,msg):
        if msg.simulated and math.isfinite(msg.synthetic_index):self.index=msg.synthetic_index;self.index_t=self.now()
    def ready(self):
        return self.enabled() and self.pose is not None and self.fresh(self.pose_t) and self.clearance is not None and self.fresh(self.scan_t) and self.index is not None and self.fresh(self.index_t,2.)
    def start(self,req,res):
        if not self.ready():res.success=False;res.message='Select mission mode, enable and wait for odometry/LiDAR/survey data';return res
        res.success,res.message=self.mission.start(self.now(),self.pose,True);return res
    def abort(self,req,res):
        self.mission.abort('operator aborted mission');self.pub.publish(Twist())
        res.success=True;res.message=self.mission.reason;return res
    def tick(self):
        now=self.now()
        v=self.mission.step(now,self.pose if self.fresh(self.pose_t) else None,self.clearance if self.fresh(self.scan_t) else None,self.index if self.fresh(self.index_t,2.) else None,self.enabled())
        msg=Twist();msg.linear.x=v[0];msg.linear.y=v[1];msg.angular.z=v[2];self.pub.publish(msg)
        record={'simulation_time_s':round(now,3),'state':self.mission.state,'reason':self.mission.reason,'waypoint_index':self.mission.i,'waypoint_count':len(self.mission.route),'target_xy':self.mission.target,'pose_xy':None if self.pose is None else [self.pose.x,self.pose.y],'simulation_only':True}
        out=String();out.data=json.dumps(record);self.status_pub.publish(out)
        key=(self.mission.state,self.mission.i,self.mission.reason)
        if key!=self.last_status:
            self.log.write(json.dumps(record)+'\n');self.log.flush();self.get_logger().info(self.mission.state+': '+self.mission.reason);self.last_status=key
    def close(self):self.pub.publish(Twist());self.log.close()

def main(args=None):
    rclpy.init(args=args);node=MissionNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.close();node.destroy_node();rclpy.shutdown()
