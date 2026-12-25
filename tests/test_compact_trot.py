"""Compact gait planning and isolated trot rehearsal regression tests."""
import math
import unittest
import test_quasistatic_step as fixtures
from leg_kinematics import JOINTS, LEGS
from quasistatic_step import plan_step, MIN_MARGIN_M
from operator_core import compact_plan_for_speed, plan_for_speed, plan_sway, MAX_JOINT_SPEED, sway_distance
from teleop_core import MOTION_PROFILES, drive_profile
from trot_gait import plan_trot, TrotTracker, PAIRS, CYCLES


class CompactTests(unittest.TestCase):
    def setUp(self):
        fixture=fixtures.StepTests(); fixture.setUp()
        self.g,self.m,self.q=fixture.g,fixture.m,fixture.nominal

    def plan(self,motion,gait):
        p=drive_profile(motion,gait)
        return plan_step(self.g,self.m,self.q,step_m=p.direction*p.stride_m,
                         turn_rad=p.turn_rad,compact=gait=="compact")

    def test_all_eight_compact_motions(self):
        for motion in MOTION_PROFILES:
            with self.subTest(motion=motion):
                old=self.plan(motion,"crawl")
                base=self.plan(motion,"compact")
                self.assertEqual(len(base),13)
                self.assertEqual([s.swing for s in base],[s.swing for s in old])
                self.assertGreaterEqual(min(s.min_support_margin for s in base if s.min_support_margin is not None),MIN_MARGIN_M)
                self.assertLess(plan_sway(base),plan_sway(old))
                self.assertLess(math.dist(base[-1].points[-1][1],tuple(self.q[n] for n in JOINTS)),1e-8)
                times=[]
                for speed in ("slow","normal","fast"):
                    scaled,info=compact_plan_for_speed(base,self.q,speed)
                    self.assertLessEqual(info["peak_joint_rad_s"],MAX_JOINT_SPEED)
                    self.assertGreaterEqual(info["minimum_stage_s"],.699999)
                    self.assertEqual([list(q for _,q in s.points) for s in scaled],
                                     [list(q for _,q in s.points) for s in base])
                    self.assertLess(info["planned_cycle_s"],plan_for_speed(old,self.q,speed)[1]["planned_cycle_s"])
                    times.append(info["planned_cycle_s"])
                self.assertGreater(times[0],times[1])
                self.assertGreater(times[1],times[2])

    def test_forward_stride_and_speed_gain(self):
        base=drive_profile("forward","crawl"); new=drive_profile("forward","compact")
        self.assertEqual((base.stride_m,new.stride_m),(.06,.08))
        for speed in ("normal","fast"):
            old_time=plan_for_speed(self.plan("forward","crawl"),self.q,speed)[1]["planned_cycle_s"]
            new_time=compact_plan_for_speed(self.plan("forward","compact"),self.q,speed)[1]["planned_cycle_s"]
            self.assertGreater((new.stride_m/new_time)/(base.stride_m/old_time),1.5)
        self.assertAlmostEqual(sway_distance(1.,2.,1.,1.),1/math.sqrt(2))
        with self.assertRaises(ValueError): drive_profile("forward","invalid")

    def test_trot_trajectory_and_feedback(self):
        plan,stats=plan_trot(self.g,self.q)
        self.assertEqual(stats["planned_duration_s"],14.)
        self.assertLess(stats["max_planned_joint_speed_rad_s"],MAX_JOINT_SPEED)
        self.assertLess(math.dist(plan[0].positions,plan[-1].positions),1e-8)
        self.assertEqual({frozenset(p.swing) for p in plan if p.swing},set(PAIRS))
        t=TrotTracker(self.g,self.q)
        for p in plan:
            t.record(p.time_s,JOINTS,p.positions,p.positions)
            t.record(p.time_s,JOINTS,p.positions,p.positions)
        summary=t.summary(CYCLES)
        self.assertEqual(summary["feedback_records"],len(plan))
        self.assertTrue(all(n>=10 for n in summary["diagonal_lift_samples"].values()))

    def test_trot_rejects_mixed_pair(self):
        t=TrotTracker(self.g,self.q)
        q=dict(self.q)
        for l in ("fl","fr"):
            g=self.g[l];x,y,z=g.forward([q[n] for n in g.names])
            q.update(zip(g.names,g.inverse((x,y,z+.04))))
        p=tuple(q[n] for n in JOINTS)
        with self.assertRaisesRegex(ValueError,"mixed diagonal"):
            t.record(1.,JOINTS,p,p)
