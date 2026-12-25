"""Forward diagonal plan and independent acceptance calculations."""
import math
import unittest
import test_quasistatic_step as fixtures
from diagonal_core import (plan_diagonal,FORWARD_STEP_M,PAIRS,LIFT_M,MAX_JOINT_SPEED,
                           PLAN_LINE_LIMIT_M,forward_placement,forward_world_result)
from leg_kinematics import LEGS,JOINTS
from quasistatic_step import add,BODY_HEIGHT_M


class ForwardDiagonalTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.StepTests();f.setUp()
        self.g,self.m,self.q=f.g,f.m,f.nominal
        self.stages=plan_diagonal(self.g,self.m,self.q,FORWARD_STEP_M)
        self.initial={l:add((0.,0.,BODY_HEIGHT_M),self.g[l].forward([self.q[n] for n in self.g[l].names])) for l in LEGS}

    def test_forward_plan(self):
        self.assertEqual(len(self.stages),8)
        self.assertEqual([s.swing for s in self.stages if s.kind=="lift"],list(PAIRS))
        feet=self.initial
        prev=tuple(self.q[n] for n in JOINTS)
        for s in self.stages:
            old_t=0.
            for t,q in s.points:
                self.assertLessEqual(max(abs(x-y)/(t-old_t) for x,y in zip(prev,q)),MAX_JOINT_SPEED+1e-12)
                for i,l in enumerate(LEGS):
                    self.g[l].check_angles(q[3*i:3*i+3])
                prev,old_t=q,t
            if s.kind in ("lift","lower"):
                self.assertLessEqual(s.max_line_error_m,PLAN_LINE_LIMIT_M)
                for l in s.support:
                    self.assertEqual(s.feet[l],feet[l])
            if s.kind=="lift":
                for l in s.swing:
                    self.assertAlmostEqual(s.feet[l][0]-feet[l][0],FORWARD_STEP_M)
                    self.assertAlmostEqual(s.feet[l][2]-feet[l][2],LIFT_M)
            if s.kind=="lower":
                for l in s.swing:
                    self.assertAlmostEqual(s.feet[l][0]-feet[l][0],0.)
                    self.assertAlmostEqual(s.feet[l][2]-feet[l][2],-LIFT_M)
            feet=s.feet
        self.assertEqual(self.stages[-1].body,(FORWARD_STEP_M,0.,BODY_HEIGHT_M))
        self.assertLess(math.dist(prev,tuple(self.q[n] for n in JOINTS)),1e-8)
        for l in LEGS:
            self.assertAlmostEqual(feet[l][0]-self.initial[l][0],FORWARD_STEP_M)
        with self.assertRaises(ValueError):plan_diagonal(self.g,self.m,self.q,.08)

    def test_placement_rejects_fake_movement_and_sliding_support(self):
        lower=self.stages[2]
        result=forward_placement(lower,lower.feet,self.initial)
        self.assertGreater(min(result["advance_m"].values()),.019)
        with self.assertRaises(RuntimeError):forward_placement(lower,self.initial,self.initial)
        for leg in lower.swing:
            with self.assertRaises(RuntimeError):
                forward_placement(lower,{**lower.feet,leg:self.initial[leg]},self.initial)
        leg=lower.support[0];a=lower.feet[leg]
        with self.assertRaises(RuntimeError):
            forward_placement(lower,{**lower.feet,leg:(a[0]+.013,a[1],a[2])},self.initial)

    def test_native_advance_must_be_forward_and_bounded(self):
        start=((0.,0.,.359),0.)
        self.assertAlmostEqual(forward_world_result(start,((.02,.002,.359),.003))["native_forward_m"],.02)
        for finish in (start,((-.02,0.,.359),0.),((.02,.02,.359),0.),((.02,0.,.359),.1),((.1,0.,.359),0.)):
            with self.assertRaises(RuntimeError):forward_world_result(start,finish)


if __name__=="__main__":unittest.main()
