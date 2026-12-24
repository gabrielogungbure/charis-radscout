"""Verify acceptance of consecutive, complete unsupported gait cycles."""
from pathlib import Path
import json
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src/radscout_control/scripts"))
from leg_kinematics import LEGS
from walk_cycle import cycle_metrics,validate_walk


class WalkTests(unittest.TestCase):
    def setUp(self):
        self.nominal=json.loads((ROOT/"src/radscout_description/config/nominal_pose.json").read_text())["joint_positions"]
        self.start=(0,0,.3594)
        self.feet={l:(.17 if l.startswith("f") else -.17,.225 if l.endswith("l") else -.225,.028) for l in LEGS}

    def test_cycle_translation(self):
        final=(.0322,.0005,.3594)
        feet={l:(p[0]+.0322,p[1]+.0005,p[2]) for l,p in self.feet.items()}
        r=cycle_metrics(self.start,self.feet,final,(0,0,0),feet,self.nominal,self.nominal)
        self.assertAlmostEqual(r["body_advance_m"],.0322)
        self.assertAlmostEqual(r["lateral_drift_m"],.0005)
        self.assertAlmostEqual(r["nominal_return_error_rad"],0.)

    def test_cycle_without_forward_placement_rejected(self):
        with self.assertRaises(RuntimeError):
            cycle_metrics(self.start,self.feet,(.0322,0,.3594),(0,0,0),self.feet,self.nominal,self.nominal)

    def records(self):
        return [{"cycle":i,"stages_completed":13,"lifts_completed":4,"placements_completed":4} for i in range(1,4)]

    def test_three_cycles_cumulative(self):
        x,y=validate_walk(3,self.records(),self.start,(.0966,.0015,.3594))
        self.assertAlmostEqual(x,.0966)
        self.assertAlmostEqual(y,.0015)

    def test_missing_cycle_or_lift_rejected(self):
        records=self.records()
        with self.assertRaises(RuntimeError):
            validate_walk(3,records[:2],self.start,(.0966,0,.3594))
        records[1]["lifts_completed"]=3
        with self.assertRaises(RuntimeError):
            validate_walk(3,records,self.start,(.0966,0,.3594))

    def test_cumulative_drift_and_low_translation_rejected(self):
        for final in ((.045,0,.3594),(.0966,.05,.3594),(.18,0,.3594)):
            with self.assertRaises(RuntimeError):
                validate_walk(3,self.records(),self.start,final)

    def test_wide_cycle_rejects_short_progress(self):
        from walk_profile import get_profile
        p=get_profile("wide")
        for distance in (.032,.060):
            final=(distance,0,.3594)
            feet={l:(q[0]+distance,q[1],q[2]) for l,q in self.feet.items()}
            args=(self.start,self.feet,final,(0,0,0),feet,self.nominal,self.nominal,
                  p.min_cycle_m,p.max_cycle_m,p.min_foot_m)
            if distance==.032:
                with self.assertRaises(RuntimeError):
                    cycle_metrics(*args)
            else:
                self.assertAlmostEqual(cycle_metrics(*args)["body_advance_m"],distance)

    def test_long_cycle_bounds(self):
        from walk_profile import get_profile
        p=get_profile("long")
        for advance,foot in ((.085,.085),(.059,.085),(.106,.085),(.085,.049)):
            final=(advance,0,.3594)
            feet={l:(q[0]+foot,q[1],q[2]) for l,q in self.feet.items()}
            args=(self.start,self.feet,final,(0,0,0),feet,self.nominal,self.nominal,
                  p.min_cycle_m,p.max_cycle_m,p.min_foot_m)
            if advance==foot==.085:
                self.assertAlmostEqual(cycle_metrics(*args)["body_advance_m"],advance)
            else:
                with self.assertRaises(RuntimeError):
                    cycle_metrics(*args)
