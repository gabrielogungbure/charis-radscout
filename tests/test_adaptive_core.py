"""Offline qualification of attitude trim, contact supervision and source topology."""
import math
import unittest

import test_quasistatic_step as fixtures
import test_standing_source as standing
from adaptive_core import (adapt_stage, feedback_trim, trim_joints, qualification_metrics,
                           TRIM_LIMIT, QUALIFICATION_BIAS, MAX_JOINT_SPEED, INCREMENT)
from build_standing import build_standing_world, IMU_TOPIC
from leg_kinematics import LEGS, JOINTS
from quasistatic_step import plan_step, world_point, MIN_MARGIN_M
from operator_core import compact_plan_for_speed, ContactBuffer
from teleop_core import drive_profile, MOTION_PROFILES


class AdaptiveTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.StepTests();f.setUp()
        self.g,self.m,self.q=f.g,f.m,f.nominal

    def stages(self,motion="forward",speed="fast"):
        p=drive_profile(motion,"adaptive")
        plan=plan_step(self.g,self.m,self.q,step_m=p.direction*p.stride_m,turn_rad=p.turn_rad,compact=True)
        return compact_plan_for_speed(plan,self.q,speed)[0]

    def test_all_directions_and_trim_corners(self):
        for motion in MOTION_PROFILES:
            base=self.stages(motion)
            for corner in ((.04,.04),(-.04,-.04),(.04,-.04),(-.04,.04)):
                old=(0.,0.);prior=None
                for stage in base:
                    target=corner if stage.kind=="shift" else ((0.,0.) if stage.kind=="finish" else old)
                    mod,info=adapt_stage(self.g,self.m,stage,prior,self.q,old,target)
                    self.assertGreaterEqual(info["planned_min_support_margin_m"],MIN_MARGIN_M)
                    self.assertLessEqual(info["planned_peak_joint_rad_s"],MAX_JOINT_SPEED)
                    self.assertEqual((mod.body,mod.feet,mod.yaw_rad),(stage.body,stage.feet,stage.yaw_rad))
                    self.assertGreaterEqual(mod.points[-1][0],stage.points[-1][0])
                    old=target;prior=stage
                self.assertLess(math.dist(mod.points[-1][1],tuple(self.q[n] for n in JOINTS)),1e-8)

    def test_transform_foot_path_preserved(self):
        q=self.stages()[0].points[-1][1];trim=(.025,-.029)
        a=trim_joints(self.g,q,trim)
        for i,l in enumerate(LEGS):
            old=self.g[l].forward(q[3*i:3*i+3]);new=self.g[l].forward(a[3*i:3*i+3])
            self.assertLess(math.dist(old,world_point(new,(0.,0.,0.),(*trim,0.))),1e-8)

    def test_feedback_dependent_and_bounded(self):
        old=QUALIFICATION_BIAS
        for _ in range(4):
            target=feedback_trim(old,old)
            self.assertLessEqual(max(abs(a-b) for a,b in zip(old,target)),INCREMENT+1e-12)
            old=target
        self.assertLess(abs(old[0]),.006)
        self.assertNotEqual(feedback_trim((0.,0.),(.025,0.)),feedback_trim((0.,0.),(-.025,0.)))
        self.assertLessEqual(max(map(abs,feedback_trim((.04,-.04),(-.1,.1)))),TRIM_LIMIT)
        with self.assertRaises(ValueError):feedback_trim((0.,0.),(math.nan,0.))

    def test_no_swing_trim_change_or_nonnominal_finish(self):
        base=self.stages()
        for i in (1,2,len(base)-1):
            with self.assertRaises(ValueError):
                adapt_stage(self.g,self.m,base[i],base[i-1],self.q,(0.,0.),(.02,0.))

    def test_measured_qualification_not_planned_recovery(self):
        shifts=[{"kind":"shift","feedback_mode":"qualification_bias" if i==0 else "feedback",
                 "imu_after_rad":v} for i,v in enumerate(((.035,0.),(.015,0.),(.004,0.),(.001,0.)))]
        self.assertGreater(qualification_metrics(shifts)["reduction_percent"],80.)
        for i,value in ((0,(.001,0.)),(2,(.034,0.)),(0,(-.035,0.))):
            bad=[dict(s) for s in shifts];bad[i]["imu_after_rad"]=value
            with self.assertRaises(RuntimeError):qualification_metrics(bad)

    def test_support_contact_loss_and_stale_are_not_contact(self):
        b=ContactBuffer()
        for l in LEGS:b.ingest(l,[("ground::floor_collision",f"radscout::{l}_foot_collision")],receipt=10.)
        b.guard_support(LEGS,now=10.2);self.assertEqual(set(b.snapshot(now=10.2).values()),{"CONTACT"})
        b.ingest("fl",[],receipt=10.3)
        self.assertEqual(b.snapshot(now=10.31)["fl"],"NO_CONTACT")
        b.guard_support([l for l in LEGS if l!="fl"],now=10.6)
        with self.assertRaisesRegex(RuntimeError,"negative support"):b.guard_support(LEGS,now=10.6)
        self.assertEqual(b.snapshot(now=11.3)["fr"],"STALE")
        with self.assertRaisesRegex(RuntimeError,"Missing advancing"):b.guard_support(("fr",),now=11.3)

    def test_sensor_is_opt_in_and_isolated(self):
        f=standing.StandingSourceTests()
        world=build_standing_world(f.world(),f.model(),pose_stream=True,teleop=True,adaptive=True)
        imu=world.find(".//sensor[@type='imu']")
        self.assertEqual(imu.findtext("topic"),IMU_TOPIC)
        self.assertIsNone(build_standing_world(f.world(),f.model(),pose_stream=True,teleop=True).find(".//sensor[@type='imu']"))
        for kwargs in (dict(adaptive=True),dict(adaptive=True,pose_stream=True),
                       dict(adaptive=True,pose_stream=True,teleop=True,balance=True)):
            with self.assertRaises(ValueError):build_standing_world(f.world(),f.model(),**kwargs)


if __name__=="__main__":unittest.main()
