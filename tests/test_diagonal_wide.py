"""Wider diagonal stepping keeps rates, support margins and planned motion residual bounded."""
import math
import unittest
from dataclasses import replace
import test_quasistatic_step as fixtures
from test_diagonal_repeated import endpoint,trials
from diagonal_core import (
    plan_diagonal, FORWARD_STEP_M, WIDE_STEP_M, REPEATED_CYCLES,
    LEGS, PAIRS, wide_motion_envelope, wide_travel_result, repeated_forward_result,
    STANDARD_CYCLE_TRANSLATION_M, MAX_WIDE_CYCLE_TRANSLATION_M, MAX_JOINT_SPEED,
    PLAN_LINE_LIMIT_M, REPEATED_LIFT_M, WIDE_MIN_TOTAL_ADVANCE_M,
)

class WideDiagonalTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.StepTests();f.setUp();self.f=f
        self.base=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,repeated=True,fast=True)
        self.wide=plan_diagonal(f.g,f.m,f.nominal,WIDE_STEP_M,repeated=True,fast=True)

    def test_wider_stride_preserves_phase_time_and_support(self):
        for a,b in zip(self.base,self.wide):
            self.assertEqual((a.kind,a.swing,a.support,a.points[-1][0]),(b.kind,b.swing,b.support,b.points[-1][0]))
            self.assertLessEqual(b.peak_joint_rad_s,MAX_JOINT_SPEED)
            if b.kind in ("lift","lower"):
                self.assertLessEqual(b.max_line_error_m,PLAN_LINE_LIMIT_M)
            else:
                self.assertGreaterEqual(b.min_four_foot_margin_m,.025)
        self.assertAlmostEqual(self.wide[-1].body[0],WIDE_STEP_M)
        self.assertEqual(self.wide[-1].points[-1][1],self.base[-1].points[-1][1])
        for l in LEGS:
            self.assertAlmostEqual(self.wide[-1].feet[l][0]-self.base[-1].feet[l][0],WIDE_STEP_M-FORWARD_STEP_M)
        with self.assertRaises(ValueError):
            plan_diagonal(self.f.g,self.f.m,self.f.nominal,WIDE_STEP_M,repeated=True)

    def test_excursion_allowance_derived_and_capped(self):
        e=wide_motion_envelope(self.base,self.wide)
        self.assertGreater(e["cycle_translation_limit_m"],STANDARD_CYCLE_TRANSLATION_M)
        self.assertLessEqual(e["cycle_translation_limit_m"],MAX_WIDE_CYCLE_TRANSLATION_M)
        self.assertAlmostEqual(e["cycle_translation_limit_m"]-e["wide_planned_peak_xy_m"],
                               STANDARD_CYCLE_TRANSLATION_M-e["standard_planned_peak_xy_m"])
        with self.assertRaises(ValueError):
            wide_motion_envelope(self.base,[replace(self.wide[0],peak_body_xy_m=.07),*self.wide[1:]])

    def evidence(self,increment=.028):
        pts=[endpoint(i*increment) for i in range(4)]
        rows=trials(pts)
        for row in rows:row["estimated_foot_advances_m"]=dict.fromkeys(LEGS,increment)
        places=[{"cycle":i,"pair":p,"advance_m":dict.fromkeys(p,increment)} for i in range(1,4) for p in PAIRS]
        feet=dict.fromkeys(LEGS,increment*3)
        world=repeated_forward_result(pts[0],pts[-1],rows)
        return world,rows,places,feet

    def test_actual_wider_travel_and_foot_advance_required(self):
        self.assertEqual(wide_travel_result(*self.evidence())["minimum_required_native_travel_m"],WIDE_MIN_TOTAL_ADVANCE_M)
        with self.assertRaises(RuntimeError):wide_travel_result(*self.evidence(.0227))
        world,rows,places,feet=self.evidence()
        places[0]["advance_m"]["fl"]=.019
        with self.assertRaises(RuntimeError):wide_travel_result(world,rows,places,feet)
        world,rows,places,feet=self.evidence()
        feet["rr"]=.03
        with self.assertRaises(RuntimeError):wide_travel_result(world,rows,places,feet)
        world,rows,places,feet=self.evidence()
        rows[0]["estimated_foot_advances_m"]["rl"]=.019
        with self.assertRaises(RuntimeError):wide_travel_result(world,rows,places,feet)

if __name__=="__main__":unittest.main()
