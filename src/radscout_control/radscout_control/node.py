"""ROS 2 position-controller client for simulation only."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from .kinematics import CrawlGait, JOINTS, finite, rpy_from_quaternion

class GaitNode(Node):
    def __init__(self):
        super().__init__('radscout_gait')
        for k,v in {'max_linear':.10,'max_yaw':.18,'cycle_period':1.8,'duty_factor':.80,
                    'step_height':.048,'command_timeout':.35,'joint_slew':1.65}.items():
            self.declare_parameter(k,v)
        v=lambda k:self.get_parameter(k).value
        self.gait=CrawlGait(v('cycle_period'),v('duty_factor'),v('step_height'),v('joint_slew'))
        self.max_speed=min(.10,max(0.,v('max_linear')))
        self.max_yaw=min(.18,max(0.,v('max_yaw')))
        self.timeout=min(.6,max(.1,v('command_timeout')))
        self.last_cmd=None;self.last_tick=None;self.seeded=False
        self.cmd=(0.,0.,0.);self.roll=0.;self.pitch=0.
        self.state='DISABLED';self.last_state=None
        self.joint_pub=self.create_publisher(Float64MultiArray,'/position_controller/commands',10)
        self.create_subscription(Twist,'/radscout/cmd_vel_safe',self.command,10)
        self.create_subscription(String,'/radscout/motion_state',self.motion_state,10)
        self.create_subscription(Imu,'/radscout/imu',self.imu,qos_profile_sensor_data)
        self.create_subscription(JointState,'/joint_states',self.joints,qos_profile_sensor_data)
        self.create_timer(.02,self.tick)
        self.get_logger().info('Simulation-only gait node; waiting for 12 joint states.')
    def now(self):return self.get_clock().now().nanoseconds/1e9
    def joints(self,msg):
        if self.seeded:return
        positions=dict(zip(msg.name,msg.position))
        if all(j in positions for j in JOINTS):
            angles=[positions[j] for j in JOINTS]
            if finite(*angles):
                self.gait.set_initial(angles);self.seeded=True
                self.get_logger().info('Joint state received; moving toward nominal standing posture.')
    def command(self,msg):
        v=(msg.linear.x,msg.linear.y,msg.angular.z)
        self.cmd=v if finite(*v) else (0.,0.,0.)
        self.last_cmd=self.now()
    def motion_state(self,msg):
        self.state=msg.data;self.last_state=self.now()
    def imu(self,msg):
        q=msg.orientation
        try:self.roll,self.pitch,_=rpy_from_quaternion(q.x,q.y,q.z,q.w)
        except ValueError:self.roll=self.pitch=0.
    def tick(self):
        t=self.now()
        if self.last_tick is None:self.last_tick=t;return
        dt=t-self.last_tick;self.last_tick=t
        if dt<=0 or dt>.5 or not self.seeded:return
        valid=(self.state in ('ENABLED_MANUAL','ENABLED_MISSION') and self.last_cmd is not None
               and self.last_state is not None and 0<=t-self.last_cmd<self.timeout
               and 0<=t-self.last_state<.5)
        vx,vy,wz=self.cmd if valid else (0.,0.,0.)
        vx=max(-self.max_speed,min(self.max_speed,vx))
        vy=max(-.06,min(.06,vy))
        wz=max(-self.max_yaw,min(self.max_yaw,wz))
        if self.state=='LATCHED':
            # A latched simulated protective stop retains the last target.
            # It is not a physical e-stop or actuator power isolation.
            angles=self.gait.previous
        else:
            angles=self.gait.step(dt,vx,vy,wz,self.roll,self.pitch)
        msg=Float64MultiArray();msg.data=list(angles);self.joint_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args);node=GaitNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
