"""Faster four-foot transfers retain the exact accepted two-foot motions."""
import math
import unittest
import test_quasistatic_step as fixtures
from diagonal_core import (plan_diagonal, FORWARD_STEP_M, FAST_TRANSFER_S,
    BASE_TRANSFER_S, MAX_JOINT_SPEED, fast_timing_result, BASELINE_ACTIVE_SIM_S,
    BASELINE_SPEED_MPS, REPEATED_CYCLES)
from test_diagonal_repeated import endpoint, trials


class FastDiagonalTests(unittest.TestCase):
    def test_swing_trajectory_is_unchanged_and_four_foot_moves_are_faster(self):
        f=fixtures.StepTests();f.setUp()
        old=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,repeated=True)
        new=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,repeated=True,fast=True)
        for a,b in zip(old,new):
            self.assertEqual((a.kind,a.body,a.feet,a.points[-1][1]),(b.kind,b.body,b.feet,b.points[-1][1]))
            if b.kind in ("align","centre"):
                self.assertEqual(a.points[-1][0],BASE_TRANSFER_S)
                self.assertEqual(b.points[-1][0],FAST_TRANSFER_S)
                self.assertGreaterEqual(b.min_four_foot_margin_m,.025)
            else:
                self.assertEqual(a,b)
            self.assertLessEqual(b.peak_joint_rad_s,MAX_JOINT_SPEED)
        with self.assertRaises(ValueError):
            plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,fast=True)

    def rows(self,dt=8.8,increment=.0224):
        rows=trials([endpoint(i*increment) for i in range(REPEATED_CYCLES+1)])
        for row in rows:row.update(active_sim_s=dt,active_wall_s=dt+.1)
        return rows

    def test_actual_measured_speed_and_time(self):
        result=fast_timing_result(self.rows())
        self.assertAlmostEqual(result["active_sim_s"],26.4)
        self.assertAlmostEqual(result["verified_avg_forward_mps"],.0672/26.4)
        self.assertGreaterEqual(result["time_reduction_fraction"],.15)
        self.assertGreaterEqual(result["speed_gain_fraction"],.15)

    def test_nominal_or_in_place_motion_does_not_qualify(self):
        for rows in (self.rows(BASELINE_ACTIVE_SIM_S/3),self.rows(8.8,0.),self.rows(8.8,.013),self.rows(0.),self.rows(float("nan")),self.rows(4.)):
            with self.assertRaises(RuntimeError):fast_timing_result(rows)

    def test_missing_or_reordered_cycles_do_not_qualify(self):
        rows=self.rows()
        for invalid in (rows[:2],rows[::-1]):
            with self.assertRaises(RuntimeError):fast_timing_result(invalid)


if __name__=="__main__":unittest.main()
