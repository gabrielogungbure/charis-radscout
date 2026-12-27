import math
import unittest
import test_quasistatic_step as fixtures
from quasistatic_step import world_point
from dynamic_core import (Gait, Feedback, Evidence, feedback, envelope, phase, swing_pair, limit_target,
    PAIRS, DURATION, PERIOD, DT, DUTY, MAX_RATE, RAMP_CYCLES, STEADY_CYCLES, JOINTS, LEGS)

class DynamicTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.StepTests();f.setUp();self.gait=Gait(f.g,f.m,f.nominal)
    def test_all_samples_reachable_and_bounded(self):
        info=self.gait.preflight()
        self.assertLess(info["peak_feedforward_joint_rad_s"],MAX_RATE)
        for t in (0.,DURATION,DURATION+.1):
            self.assertLess(math.dist(self.gait.joints(t),self.gait.nominal),1e-8)
    def test_diagonal_only_and_stance_overlap(self):
        seen=set()
        for i in range(1,160):
            pair=swing_pair(i*.01+PERIOD*RAMP_CYCLES)
            if pair:seen.add(frozenset(pair))
            self.assertIn(frozenset(pair),{frozenset(),*(frozenset(p) for p in PAIRS)})
        self.assertEqual(len(seen),2)
        self.assertEqual(envelope(0),0)
        self.assertEqual(envelope(PERIOD*RAMP_CYCLES),1)
    def test_feedback_negative_sign_bounded_and_slew(self):
        f=feedback(Feedback(),(.1,-.1,.05),(.2,-.2,.1),.35,.04)
        self.assertLess(f.roll,0);self.assertGreater(f.pitch,0);self.assertLess(f.yaw,0)
        self.assertLess(f.height,0);self.assertLessEqual(abs(f.roll),.30*.04)
        with self.assertRaises(ValueError):feedback(f,(.17,0.,0.),(0.,0.,0.),.35,.04)
    def test_swing_attitude_is_compensated_not_doubled(self):
        t=(RAMP_CYCLES+.825)*PERIOD
        observed=(.030,-.040,0.)
        trim=Feedback(-.025,.030,0.,0.,*observed)
        targets=self.gait.targets(t,trim)
        f=world_point(targets["fl"],(0.,0.,.3594),observed)
        r=world_point(targets["rr"],(0.,0.,.3594),observed)
        # Compensation must increase the rear clearance relative to stance
        # trim alone without changing horizontal swing targeting.
        raw=self.gait.targets(t,Feedback(-.025,.030))
        self.assertGreater(targets["rr"][2],raw["rr"][2])
        self.assertEqual(targets["rr"][:2],raw["rr"][:2])
        self.assertGreater(r[2]-.028,.008)

    def test_target_slew_guard(self):
        a=(0.,)*12;b=(1.,)*12
        q=limit_target(a,b,.04)
        self.assertAlmostEqual(max(q),MAX_RATE*.04)
        with self.assertRaises(ValueError):limit_target(q,b,.21)
    def test_paired_evidence_requires_both_measured_clearances_and_contacts(self):
        e=Evidence()
        for i in range(1,round(DURATION/.04)):
            t=i*.04;pair=swing_pair(t)
            feet={l:(0.,0.,.048 if l in pair else .028) for l in LEGS}
            e.add(t,(.05*t,0.,.359),(0.,0.,0.),(0.,0.,0.),feet,set(LEGS)-set(pair),0.,Feedback())
        self.assertEqual(len(e.summary()["paired_lifts"]),2*STEADY_CYCLES)
        bad=Evidence()
        with self.assertRaises(RuntimeError):
            bad.add(.04,(0.,0.,.359),(0.,0.,0.),(0.,0.,0.),{l:(0.,0.,.028) for l in LEGS},set(),0.,Feedback())
        e.windows[(RAMP_CYCLES,0)]=[]
        with self.assertRaises(RuntimeError):e.summary()
