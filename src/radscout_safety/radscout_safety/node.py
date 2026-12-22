"""Simulation-only command arbiter. No certified safety claim."""
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from radscout_control.kinematics import JOINTS, LIMITS, rpy_from_quaternion
from .policy import Supervisor,scan_clearance

class SupervisorNode(Node):
    def __init__(self):
        super().__init__('radscout_supervisor')
        params={'max_linear':.10,'max_yaw':.18,'command_timeout':.5,'sensor_timeout':1.,
                'tilt_limit_rad':.42,'stop_distance':.55,'turn_clearance':.38}
        for k,v in params.items():self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.policy=Supervisor(p('max_linear'),p('max_yaw'),p('command_timeout'),p('sensor_timeout'),p('tilt_limit_rad'),p('stop_distance'),p('turn_clearance'))
        self.pub=self.create_publisher(Twist,'/radscout/cmd_vel_safe',10)
        self.state_pub=self.create_publisher(String,'/radscout/motion_state',10)
        self.status_pub=self.create_publisher(String,'/radscout/supervisor_status',10)
        self.create_subscription(Twist,'/radscout/cmd_vel',lambda m:self.command('MANUAL',m),10)
        self.create_subscription(Twist,'/radscout/mission/cmd_vel',lambda m:self.command('MISSION',m),10)
        self.create_subscription(Imu,'/radscout/imu',self.imu,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/radscout/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/radscout/odom',self.odom,qos_profile_sensor_data)
        self.create_subscription(JointState,'/joint_states',self.joints,qos_profile_sensor_data)
        self.create_service(SetBool,'/radscout/motion_enable',self.enable)
        self.create_service(SetBool,'/radscout/mission_mode',self.mode)
        self.create_service(Trigger,'/radscout/stop',self.stop)
        self.create_service(Trigger,'/radscout/reset_stop',self.reset)
        self.create_timer(.05,self.tick)
        self.prev_state=None;self.prev_reason=None
        self.get_logger().info('Simulation motion disabled. Select mode and explicitly enable once telemetry is valid.')
    def now(self):return self.get_clock().now().nanoseconds/1e9
    def command(self,key,msg):self.policy.command(key,self.now(),(msg.linear.x,msg.linear.y,msg.angular.z))
    def imu(self,msg):
        q=msg.orientation;valid=True
        try:self.policy.tilt=rpy_from_quaternion(q.x,q.y,q.z,q.w)[:2]
        except ValueError:valid=False;self.policy.tilt=None
        self.policy.sensor('imu',self.now(),valid)
    def scan(self,msg):
        self.policy.clearance=scan_clearance(msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max)
        self.policy.sensor('scan',self.now(),self.policy.clearance is not None)
    def odom(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        valid=all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) and .12<p.z<.75
        self.policy.sensor('odom',self.now(),valid)
    def joints(self,msg):
        d=dict(zip(msg.name,msg.position))
        valid=all(j in d and math.isfinite(d[j]) and LIMITS[i%3][0]-.08<=d[j]<=LIMITS[i%3][1]+.08 for i,j in enumerate(JOINTS))
        self.policy.sensor('joints',self.now(),valid)
    def enable(self,req,res):res.success,res.message=self.policy.enable(req.data,self.now());return res
    def mode(self,req,res):
        if self.policy.latched:res.success=False;res.message='Reset stop first';return res
        self.policy.switch_mode(req.data);res.success=True;res.message='Mission mode' if req.data else 'Manual mode';return res
    def stop(self,req,res):self.policy.stop('operator requested simulated protective stop');res.success=True;res.message=self.policy.reason;return res
    def reset(self,req,res):res.success,res.message=self.policy.reset(self.now());return res
    def tick(self):
        x,y,w=self.policy.output(self.now());msg=Twist();msg.linear.x=x;msg.linear.y=y;msg.angular.z=w;self.pub.publish(msg)
        state=String();state.data=self.policy.state;self.state_pub.publish(state)
        valid,why=self.policy.valid(self.now());status=String()
        status.data=json.dumps({'mode':self.policy.mode,'state':self.policy.state,'reason':self.policy.reason,'telemetry_ready':valid,'telemetry_reason':why,'simulation_only':True})
        self.status_pub.publish(status)
        if self.policy.state!=self.prev_state or self.policy.reason!=self.prev_reason:
            self.get_logger().info(self.policy.state+': '+self.policy.reason)
            self.prev_state=self.policy.state;self.prev_reason=self.policy.reason

def main(args=None):
    rclpy.init(args=args);node=SupervisorNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
