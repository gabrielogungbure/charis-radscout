"""Repeated-diagonal evidence rejects incomplete and discontinuous world motion."""
import unittest
import test_quasistatic_step as fixtures
from diagonal_core import plan_diagonal, FORWARD_STEP_M, REPEATED_RISE_S, REPEATED_LOWER_S, MAX_JOINT_SPEED, PLAN_LINE_LIMIT_M, REPEATED_LIFT_M, LIFT_M, MIN_CLEARANCE_M
from diagonal_core import repeated_forward_result, REPEATED_CYCLES


def endpoint(x,y=0.,yaw=0.):
    return ((x,y,.359),yaw)


def trials(points):
    return [{"cycle":i,"native_start":a,"native_finish":b}
            for i,(a,b) in enumerate(zip(points,points[1:]),1)]


class RepeatedDiagonalTests(unittest.TestCase):
    def setUp(self):
        self.points=[endpoint(0.),endpoint(.023,.001),endpoint(.045,.002),endpoint(.069,.003)]
        self.rows=trials(self.points)

    def test_shorter_flight_preserves_geometry_and_rate_limits(self):
        f=fixtures.StepTests();f.setUp()
        base=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M)
        faster=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,repeated=True)
        for old,new in zip(base,faster):
            if new.kind=="lift":
                for leg,foot in new.feet.items():
                    self.assertEqual(foot[:2],old.feet[leg][:2])
                    self.assertAlmostEqual(foot[2]-old.feet[leg][2],REPEATED_LIFT_M-LIFT_M if leg in new.swing else 0.)
                self.assertGreater(REPEATED_LIFT_M,MIN_CLEARANCE_M)
            else:
                self.assertEqual(old.feet,new.feet)
                self.assertEqual(old.body,new.body)
                self.assertEqual(old.points[-1][1],new.points[-1][1])
            self.assertLessEqual(new.peak_joint_rad_s,MAX_JOINT_SPEED)
            if new.kind in ("lift","lower"):
                self.assertLessEqual(new.max_line_error_m,PLAN_LINE_LIMIT_M)
                self.assertEqual(new.points[-1][0],REPEATED_RISE_S if new.kind=="lift" else REPEATED_LOWER_S)
            else:
                self.assertEqual(old.points,new.points)

    def test_valid_three_cycle_chain(self):
        result=repeated_forward_result(self.points[0],self.points[-1],self.rows)
        self.assertEqual(result["completed_cycles"],REPEATED_CYCLES)
        self.assertAlmostEqual(result["native_forward_m"],.069)
        self.assertAlmostEqual(result["sum_cycle_advance_m"],.069)

    def test_missing_cycle_and_discontinuous_chain_rejected(self):
        for rows in (self.rows[:2],[self.rows[0],self.rows[2],self.rows[1]],
                     [self.rows[0],{**self.rows[1],"native_start":endpoint(.03)},self.rows[2]]):
            with self.assertRaises(RuntimeError):
                repeated_forward_result(self.points[0],self.points[-1],rows)

    def test_each_cycle_requires_physical_progress(self):
        points=[endpoint(0.),endpoint(.02),endpoint(.02),endpoint(.05)]
        with self.assertRaises(RuntimeError):
            repeated_forward_result(points[0],points[-1],trials(points))

    def test_cumulative_drift_and_post_walk_motion_rejected(self):
        points=[endpoint(0.),endpoint(.02,.009),endpoint(.04,.018),endpoint(.06,.027)]
        with self.assertRaises(RuntimeError):
            repeated_forward_result(points[0],points[-1],trials(points))
        for finish in (endpoint(.08,.003),endpoint(.069,.003,.04),endpoint(float("nan"))):
            with self.assertRaises(RuntimeError):
                repeated_forward_result(self.points[0],finish,self.rows)


if __name__=="__main__":unittest.main()
