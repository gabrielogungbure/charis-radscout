#!/usr/bin/env python3
"""Passive integration check: never publishes a motion command or enables motion."""
import math,sys,time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState,Imu,LaserScan
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from radscout_interfaces.msg import RadiationSample

EXPECTED={f'{l}_{j}_joint' for l in ('fl','fr','rl','rr') for j in ('hip','thigh','knee')}
class Probe(Node):
    def __init__(self):
        super().__init__('radscout_passive_smoke')
        self.received={};self.clock_first=None;self.clock_moved=False
        pairs=[('clock',Clock,'/clock'),('joints',JointState,'/joint_states'),('imu',Imu,'/radscout/imu'),('scan',LaserScan,'/radscout/scan'),('odom',Odometry,'/radscout/odom'),('survey',RadiationSample,'/radscout/radiation/sample'),('mode',String,'/radscout/motion_state')]
        for key,msg,topic in pairs:self.create_subscription(msg,topic,lambda m,k=key:self.got(k,m),qos_profile_sensor_data)
        self.controllers=self.create_client(ListControllers,'/controller_manager/list_controllers')
    def got(self,key,msg):
        self.received[key]=msg
        if key=='clock':
            t=msg.clock.sec+msg.clock.nanosec*1e-9
            if self.clock_first is None:self.clock_first=t
            elif t>self.clock_first:self.clock_moved=True

def main():
    rclpy.init();node=Probe()
    try:
        deadline=time.monotonic()+45
        future=None
        while time.monotonic()<deadline:
            if future is None and node.controllers.service_is_ready():future=node.controllers.call_async(ListControllers.Request())
            rclpy.spin_once(node,timeout_sec=.2)
            if len(node.received)==7 and node.clock_moved and future is not None and future.done():break
        data=node.received
        results={'clock advancing':node.clock_moved,'12 joint states':False,'IMU valid':False,'LiDAR scan':False,'ground-truth odometry':False,'synthetic survey sample':False,'motion initially disabled':False,'controllers active':False}
        if 'joints' in data:
            m=data['joints'];d=dict(zip(m.name,m.position))
            results['12 joint states']=all(k in d and math.isfinite(d[k]) for k in EXPECTED)
        if 'imu' in data:
            q=data['imu'].orientation;results['IMU valid']=all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w)) and .8<q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<1.2
        if 'scan' in data:results['LiDAR scan']=len(data['scan'].ranges)>=180 and data['scan'].header.frame_id=='lidar_link'
        if 'odom' in data:
            m=data['odom'];p=m.pose.pose.position
            results['ground-truth odometry']=m.header.frame_id=='odom' and m.child_frame_id=='base_link' and .12<p.z<.75
        if 'survey' in data:results['synthetic survey sample']=data['survey'].simulated and math.isfinite(data['survey'].synthetic_index)
        if 'mode' in data:results['motion initially disabled']=data['mode'].data=='DISABLED'
        if future is not None and future.done():
            result=future.result()
            if result is not None:
                active={c.name for c in result.controller if c.state=='active'}
                results['controllers active']={'joint_state_broadcaster','position_controller'}.issubset(active)
        for k,v in results.items():print(('PASS' if v else 'FAIL')+'  '+k)
        print('Passive test only. Do not enable motion until the standing pose and clear mock environment are visually verified.')
        return 0 if all(results.values()) else 1
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':raise SystemExit(main())
