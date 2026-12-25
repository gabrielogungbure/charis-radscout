"""Offline checks for the IMU feedback pipeline and posture trajectory."""
import math
import unittest

import test_quasistatic_step as fixtures
import test_standing_source as standing
from balance_core import (BIASES, ImuBuffer, correction, nominal_feet, posture_joints,
                          posture_stage, MAX_ANGLE, MAX_INCREMENT, MAX_JOINT_SPEED, MIN_COM_MARGIN)
from pose_stream import PoseSample
from leg_kinematics import LEGS, JOINTS
from quasistatic_step import world_point
from build_standing import build_standing_world, IMU_TOPIC


def sample(stamp=1_000_000_000,roll=.04,pitch=0.):
    return PoseSample(stamp,(0.,0.,.359),(roll,pitch,0.),10.)


def push(buffer,stamp=1_000_000_000,roll=.04,frame="radscout::base_link::body_imu",publisher=(1,),receipt=10.):
    buffer.ingest(stamp,frame,(math.sin(roll/2),0.,0.,math.cos(roll/2)),
                  (0.,0.,0.),(0.,0.,9.81),publisher,receipt)


class BalanceCoreTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.StepTests();f.setUp()
        self.g,self.m,self.q=f.g,f.m,f.nominal
        self.feet=nominal_feet(self.g,self.q)

    def test_inverse_fixed_feet_and_bounds(self):
        for angles in ((0.,0.),*BIASES,(.09,.09),(-.09,-.09)):
            q=dict(zip(JOINTS,posture_joints(self.g,self.feet,angles)))
            for l in LEGS:
                actual=self.g[l].forward([q[n] for n in self.g[l].names])
                world=world_point(actual,(0.,0.,0.),(*angles,0.))
                self.assertLess(math.dist(self.feet[l],world),1e-8)
        with self.assertRaises(ValueError):posture_joints(self.g,self.feet,(MAX_ANGLE+.01,0.))

    def test_feedback_closes_measured_error_not_just_command(self):
        for b in BIASES:
            cmd=b
            # Test with a biased simulated response, not identical to command.
            initial=math.hypot(*b)
            for _ in range(6):
                measured=(cmd[0]+.004,cmd[1]-.003)
                target=correction(cmd,measured)
                self.assertLessEqual(max(abs(x-y) for x,y in zip(cmd,target)),MAX_INCREMENT+1e-12)
                cmd=target
            self.assertLess(math.hypot(cmd[0]+.004,cmd[1]-.003),.014)
            self.assertLess(math.hypot(*cmd),initial)
        self.assertNotEqual(correction((.03,0.),(.02,0.)),correction((.03,0.),(.04,0.)))
        for invalid in ((float("nan"),0.),(.18,0.)):
            with self.assertRaises(ValueError):correction((0.,0.),invalid)

    def test_stage_all_sample_limits(self):
        for a,b in (((0.,0.),BIASES[0]),(BIASES[0],BIASES[1]),(BIASES[1],(0.,0.))):
            s,stats=posture_stage(self.g,self.m,self.feet,a,b,"test")
            self.assertEqual(len(s.points),30)
            self.assertEqual(s.points[-1][0],1.5)
            self.assertLessEqual(stats["peak_joint_rad_s"],MAX_JOINT_SPEED)
            self.assertGreaterEqual(stats["min_com_margin_m"],MIN_COM_MARGIN)
            self.assertLess(math.dist(s.points[-1][1],posture_joints(self.g,self.feet,b)),1e-8)

    def test_imu_stream_agrees_and_rejects_stale(self):
        b=ImuBuffer();push(b)
        self.assertAlmostEqual(b.checked(sample(),now=10.1).rpy[0],.04)
        for pose,now in ((sample(),11.1),(sample(1_300_000_000),10.1),(sample(roll=-.04),10.1)):
            with self.assertRaises(RuntimeError):b.checked(pose,now=now)

    def test_imu_duplicate_and_rollback(self):
        b=ImuBuffer();push(b);push(b,roll=.01)
        self.assertEqual(b.late,1)
        self.assertAlmostEqual(b.checked(sample(),now=10.1).rpy[0],.04)
        push(b,stamp=700_000_000)
        with self.assertRaisesRegex(RuntimeError,"rollback"):b.checked(sample(),now=10.1)

    def test_imu_invalid_source_frame_and_orientation(self):
        for kwargs in (dict(publisher=(2,)),dict(frame="wrong"),dict(roll=float("nan"))):
            b=ImuBuffer();push(b);push(b,stamp=1_020_000_000,**kwargs)
            with self.assertRaises(RuntimeError):b.checked(sample(),now=10.1)

    def test_sensor_plugin_is_isolated(self):
        f=standing.StandingSourceTests()
        original=build_standing_world(f.world(),f.model(),pose_stream=True)
        self.assertIsNone(original.find(".//sensor[@type='imu']"))
        world=build_standing_world(f.world(),f.model(),pose_stream=True,balance=True).find("world")
        imu=world.find("model[@name='radscout']/link[@name='body_link']/sensor[@type='imu']")
        self.assertEqual(imu.findtext("topic"),IMU_TOPIC)
        self.assertEqual(imu.findtext("pose"),"0 0 0 0 0 0")
        self.assertEqual(imu.findtext("update_rate"),"50")
        self.assertEqual(len(world.findall(".//sensor[@type='contact']")),4)
        self.assertIsNotNone(world.find("plugin[@filename='gz-sim-imu-system']"))
        for kw in (dict(balance=True),dict(balance=True,pose_stream=True,teleop=True),
                   dict(balance=True,pose_stream=True,walk_course=True)):
            with self.assertRaises(ValueError):build_standing_world(f.world(),f.model(),**kw)

if __name__=="__main__":unittest.main()
