import math,sys,unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from radscout_control.kinematics import *
from radscout_safety.policy import Clearance,Supervisor,scan_clearance
from radscout_radiation.field import SurveyGrid,value_at
from radscout_mission.core import SurveyMission,Pose

ROOT=Path(__file__).resolve().parent.parent
CLEAR=Clearance(5.,5.,5.,5.,5.)
NEAR=Clearance(.45,5.,3.,1.2,.45)

class KinematicsTest(unittest.TestCase):
    def test_nominal_inverse_matches_forward(self):
        self.assertEqual(len(stance()),12)
        for leg in LEGS:
            p=nominal_foot(leg)
            for a,b in zip(p, forward(inverse(*p))):self.assertAlmostEqual(a,b,9)
    def test_randomised_ik_roundtrip(self):
        for x in (-.07,-.02,.05,.09):
            for y in (-.07,-.03,.03,.07):
                for z in (-.34,-.30,-.26):
                    for a,b in zip((x,y,z),forward(inverse(x,y,z))):self.assertAlmostEqual(a,b,8)
    def test_bad_target_rejected(self):
        for p in [(0,0,0),(10,0,-.34),(float('nan'),0,-.2)]:
            with self.assertRaises(ValueError):inverse(*p)
    def test_gait_bounded_and_slew_limited(self):
        g=CrawlGait()
        q=stance()
        for i in range(2000):
            new=g.step(.02,.1,(-1)**(i//500)*.06,.18,.12,-.10)
            self.assertTrue(finite(*new))
            for j,(a,b) in enumerate(zip(q,new)):
                self.assertLessEqual(abs(a-b),.02*g.slew+1e-10)
                self.assertTrue(LIMITS[j%3][0]<=b<=LIMITS[j%3][1])
            q=new
    def test_stop_returns_to_stance(self):
        g=CrawlGait()
        for _ in range(250):g.step(.02,.08,0,.10)
        for _ in range(300):q=g.step(.02,0,0,0)
        for a,b in zip(q,stance()):self.assertAlmostEqual(a,b,6)
    def test_nominal_three_support_phases(self):
        for i in range(1000):
            phase=i/1000
            self.assertLessEqual(sum((phase+v)%1>=.8 for v in CrawlGait.OFFSETS.values()),1)
    def test_quaternion(self):
        self.assertEqual(rpy_from_quaternion(0,0,0,1),(0,0,0))
        with self.assertRaises(ValueError):rpy_from_quaternion(0,0,0,0)

class SafetyTest(unittest.TestCase):
    def valid(self,s,t):
        s.tilt=(0.,0.);s.clearance=CLEAR
        for key in ('imu','scan','odom','joints'):s.sensor(key,t,True)
    def test_start_disabled(self):
        s=Supervisor()
        self.assertEqual(s.state,'DISABLED');self.assertFalse(s.enable(True,0)[0])
        self.assertEqual(s.output(0),(0,0,0))
    def test_enable_fresh_and_speed_limits(self):
        s=Supervisor();self.valid(s,0);self.assertTrue(s.enable(True,0)[0])
        s.command('MANUAL',0,(10.,5.,9.))
        self.assertEqual(s.output(.1),(.10,.06,.18))
    def test_wrong_mode_command_ignored(self):
        s=Supervisor();self.valid(s,0);s.enable(True,0)
        s.command('MISSION',0,(.1,0,0))
        self.assertEqual(s.output(.1),(0,0,0))
        s.switch_mode(True);self.assertEqual(s.state,'DISABLED')
    def test_stale_command_goes_zero(self):
        s=Supervisor();self.valid(s,0);s.enable(True,0);s.command('MANUAL',0,(.1,0,0))
        self.assertEqual(s.output(.6),(0,0,0))
    def test_stale_sensor_latches(self):
        s=Supervisor();self.valid(s,0);s.enable(True,0)
        self.assertEqual(s.output(1.2),(0,0,0));self.assertEqual(s.state,'LATCHED')
        self.assertFalse(s.reset(1.2)[0]);self.valid(s,1.2);self.assertTrue(s.reset(1.2)[0]);self.assertEqual(s.state,'DISABLED')
    def test_tilt_and_clock_reset_latch(self):
        s=Supervisor();self.valid(s,0);s.enable(True,0);s.tilt=(.5,0.)
        self.assertEqual(s.output(.1),(0,0,0));self.assertEqual(s.state,'LATCHED')
        s=Supervisor();self.valid(s,2);s.enable(True,2);s.output(2.1);s.output(.1);self.assertEqual(s.state,'LATCHED')
    def test_obstacle_blocks_forward_but_turn_possible(self):
        s=Supervisor();self.valid(s,0);s.enable(True,0);s.clearance=NEAR
        s.command('MANUAL',0,(.1,0,.1));self.assertEqual(s.output(.1),(0,0,.1))
    def test_scan_clearance_and_invalid(self):
        scan=[float('inf')]*360;scan[180]=.44
        c=scan_clearance(scan,-math.pi,2*math.pi/360,.1,8.)
        self.assertAlmostEqual(c.front,.44);self.assertEqual(c.rear,8.)
        scan[180]=-math.inf
        self.assertAlmostEqual(scan_clearance(scan,-math.pi,2*math.pi/360,.1,8.).front,.1)
        self.assertIsNone(scan_clearance([math.nan]*360,-math.pi,.017,.1,8.))
        self.assertIsNone(scan_clearance([8]*10,0,.001,.1,8.))
    def test_nonfinite_command_rejected(self):
        s=Supervisor();self.valid(s,0);s.enable(True,0);self.assertFalse(s.command('MANUAL',0,(math.nan,0,0)))
        self.assertEqual(s.output(.1),(0,0,0))

class MissionTest(unittest.TestCase):
    def new(self):return SurveyMission([(1.,0.)],dwell=.5)
    def test_operator_approval_required(self):
        m=self.new();self.assertFalse(m.start(0,Pose(0,0,0),False)[0])
        self.assertEqual(m.step(0,Pose(0,0,0),CLEAR,5.,True),(0,0,0))
    def test_waypoint_dwell_and_return(self):
        m=self.new();self.assertTrue(m.start(0,Pose(0,0,0),True)[0])
        self.assertGreater(m.step(.1,Pose(0,0,0),CLEAR,5.,True)[0],0)
        self.assertEqual(m.step(2.,Pose(.9,0,0),CLEAR,5.,True),(0,0,0));self.assertEqual(m.state,'DWELL')
        m.step(3.,Pose(.9,0,0),CLEAR,5.,True);self.assertEqual(m.state,'RETURN')
        m.step(4.,Pose(.1,0,math.pi),CLEAR,5.,True);self.assertEqual(m.state,'COMPLETE')
    def test_detour_and_index_abort(self):
        m=self.new();m.start(0,Pose(0,0,0),True)
        c=m.step(.1,Pose(0,0,0),NEAR,5.,True)
        self.assertEqual(c[0],0);self.assertGreater(c[2],0)
        self.assertEqual(m.step(.2,Pose(0,0,0),CLEAR,100.,True),(0,0,0));self.assertEqual(m.state,'ABORTED')
    def test_lost_telemetry_and_stagnation_abort(self):
        m=self.new();m.start(0,Pose(0,0,0),True)
        m.step(.1,Pose(0,0,0),None,5.,True);self.assertEqual(m.state,'ABORTED')
        m.start(0,Pose(0,0,0),True);m.step(.1,Pose(0,0,0),CLEAR,5.,True)
        self.assertEqual(m.step(30,Pose(0,0,0),CLEAR,5.,True),(0,0,0));self.assertEqual(m.state,'ABORTED')

class SurveyTest(unittest.TestCase):
    def test_field_is_dimensionless_and_spatial(self):
        self.assertGreater(value_at(2.7,1.7),value_at(0,0))
        self.assertGreater(value_at(2.8,-1.9),value_at(0,0))
        self.assertGreaterEqual(value_at(100,100),3.)
        with self.assertRaises(ValueError):value_at(math.inf,0)
    def test_grid_mean_and_limit(self):
        g=SurveyGrid(.2,limit=2);g.add(.01,.01,10.);g.add(.1,.1,20.);g.add(.3,0,5.);g.add(10,10,99.)
        a=list(g.samples());self.assertEqual(len(a),2);self.assertAlmostEqual(a[0][2],15.);self.assertEqual(a[0][3],2)

class ConfigurationTest(unittest.TestCase):
    def test_manifests_and_sdf_xacro_xml(self):
        paths=list((ROOT/'src').glob('*/package.xml'))+list((ROOT/'src').rglob('*.sdf'))+list((ROOT/'src').rglob('*.xacro'))
        self.assertEqual(len(paths),10)
        for path in paths:ET.parse(path)
        world=ET.parse(ROOT/'src/radscout_gazebo/worlds/inspection_hall.sdf').getroot()
        self.assertEqual(world.find('world').attrib['name'],'radscout_training')
    def test_controller_joint_order_matches_math(self):
        data=yaml.safe_load((ROOT/'src/radscout_bringup/config/controllers.yaml').read_text())
        self.assertEqual(tuple(data['position_controller']['ros__parameters']['joints']),JOINTS)
    def test_bridge_rx_only(self):
        a=yaml.safe_load((ROOT/'src/radscout_bringup/config/bridge.yaml').read_text())
        self.assertEqual(len(a),5)
        self.assertTrue(all(x['direction']=='GZ_TO_ROS' for x in a))
        self.assertIn('/clock',[x['ros_topic_name'] for x in a])
    def test_world_model_is_self_contained(self):
        p=(ROOT/'src/radscout_gazebo/worlds/inspection_hall.sdf').read_text()
        self.assertNotIn('model://',p);self.assertNotIn('https://',p)
        self.assertIn('gz-sim-sensors-system',p)
