"""Offline checks; no claim about free-base physics without live Gazebo."""
import math
import unittest
from pathlib import Path
import test_quasistatic_step as fixtures
from leg_kinematics import JOINTS, LEGS
from quasistatic_step import BODY_HEIGHT_M, add, com_body
from diagonal_core import (PAIRS, LIFT_M, PLAN_LINE_LIMIT_M, MAX_JOINT_SPEED,
                           HOLD_S, PULSE_S, SWING_DURATION_S, plan_diagonal, lift_evidence, LiftWindow, line_coordinates)


class DiagonalTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.StepTests();f.setUp()
        self.g,self.m,self.q=f.g,f.m,f.nominal
        self.stages=plan_diagonal(self.g,self.m,self.q)
        self.feet=self.stages[0].feet
        self.lift=self.stages[1]
        self.com=add(self.lift.body,com_body(self.g,self.m,dict(zip(JOINTS,self.lift.points[-1][1]))))
        self.status={l:"CONTACT" if l in self.lift.support else "STALE" for l in LEGS}

    def measured(self,**kwargs):
        args=dict(stage=self.lift,feet=self.lift.feet,com=self.com,reference=self.feet,
                  contacts=self.status,rpy=(0.,0.,0.),gyro=(0.,0.,0.))
        args.update(kwargs)
        return lift_evidence(**args)

    def test_plan_order_and_joint_limits(self):
        self.assertEqual([s.kind for s in self.stages],["align","lift","lower","centre"]*2)
        self.assertEqual(tuple(s.swing for s in self.stages if s.kind=="lift"),PAIRS)
        prev=tuple(self.q[n] for n in JOINTS)
        for stage in self.stages:
            t0=0.
            self.assertLessEqual(stage.peak_joint_rad_s,MAX_JOINT_SPEED)
            if stage.kind in ("lift","lower"):
                self.assertLess(stage.max_line_error_m,PLAN_LINE_LIMIT_M)
                self.assertEqual(stage.points[-1][0],SWING_DURATION_S)
            else:
                self.assertGreaterEqual(stage.min_four_foot_margin_m,.025)
            for t,q in stage.points:
                self.assertLessEqual(max(abs(a-b)/(t-t0) for a,b in zip(q,prev)),MAX_JOINT_SPEED)
                for i,l in enumerate(LEGS):
                    self.g[l].check_angles(q[i*3:i*3+3])
                t0,prev=t,q
            for i,l in enumerate(LEGS):
                p=add(stage.body,self.g[l].forward(stage.points[-1][1][3*i:3*i+3]))
                self.assertLess(math.dist(p,stage.feet[l]),1e-8)
            if stage.kind=="lift":
                for l in LEGS:
                    self.assertAlmostEqual(stage.feet[l][2]-self.feet[l][2],LIFT_M if l in stage.swing else 0.)
            if stage.kind=="centre":
                self.assertEqual(stage.body,(0.,0.,BODY_HEIGHT_M))
                self.assertLess(math.dist(stage.points[-1][1],tuple(self.q[n] for n in JOINTS)),1e-8)

    def test_line_geometry(self):
        self.assertEqual(line_coordinates((.5,.1),(0.,0.),(1.,0.)),(.1,.5,(-0.,1.)))
        with self.assertRaises(ValueError):
            line_coordinates((0.,0.),(0.,0.),(0.,0.))

    def test_clearance_and_support(self):
        self.assertGreater(min(self.measured()["clearance_m"].values()),.024)
        # An absent swing message alone is not proof of clearance.
        feet=dict(self.lift.feet)
        feet[self.lift.swing[0]]=self.feet[self.lift.swing[0]]
        with self.assertRaisesRegex(RuntimeError,"Both lifted feet"):
            self.measured(feet=feet)
        for state in ("NO_CONTACT","STALE"):
            with self.assertRaisesRegex(RuntimeError,"Missing fresh"):
                self.measured(contacts={**self.status,self.lift.support[0]:state})
        with self.assertRaisesRegex(RuntimeError,"still reports contact"):
            self.measured(contacts={**self.status,self.lift.swing[0]:"CONTACT"})

    def test_measured_body_and_support_rejection(self):
        for kwargs in (dict(com=(.15,.15,.3)),dict(rpy=(.12,0.,0.)),dict(gyro=(.5,0.,0.)),
                       dict(feet={**self.lift.feet,self.lift.support[0]:(1.,1.,.028)})):
            with self.assertRaises(RuntimeError):
                self.measured(**kwargs)

    def test_hold_requires_advancing_dense_evidence(self):
        summary=self.measured()
        w=LiftWindow()
        for i in range(7):
            w.record(100_000_000*i,summary)
        self.assertGreaterEqual(w.summary()["hold_sim_s"],HOLD_S)
        for stamp in (600_000_000,500_000_000,900_000_000):
            with self.assertRaises(RuntimeError):w.record(stamp,summary)
        short=LiftWindow();short.record(0,summary);short.record(100_000_000,summary)
        with self.assertRaises(RuntimeError):short.summary()

    def test_transient_window_is_not_sustained_qualification(self):
        pulse=LiftWindow(PULSE_S);sustained=LiftWindow(HOLD_S)
        evidence=self.measured()
        for i in range(6):
            stamp=i*40_000_000
            pulse.record(stamp,evidence);sustained.record(stamp,evidence)
        self.assertEqual(pulse.summary()["required_sim_s"],.20)
        with self.assertRaises(RuntimeError):sustained.summary()
        with self.assertRaises(RuntimeError):pulse.record(320_000_000,evidence)
        with self.assertRaises(ValueError):LiftWindow(.05)

    def test_scope_is_separate_and_checker_uses_shared_lock(self):
        root=Path(__file__).resolve().parents[1]
        launch=(root/"src/radscout_control/launch/diagonal.launch.py").read_text()
        check=(root/"src/radscout_control/scripts/check_diagonal.py").read_text()
        cmake=(root/"src/radscout_control/CMakeLists.txt").read_text()
        self.assertIn("balance.launch.py",launch)
        self.assertNotIn("check_diagonal.py",launch)
        self.assertIn("main(trial_fn=trial",check)
        self.assertIn("check_diagonal.py",cmake)
        self.assertIn("diagonal_core.py",cmake)
        self.assertIn("monitor.contacts.wait(LEGS",check)


if __name__=="__main__":unittest.main()
