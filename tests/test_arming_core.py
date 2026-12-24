"""Fail-closed simulated support release and settling regressions."""
import unittest
from test_crawl_kinematics import ROOT
from arming_core import ArmingVerifier, MAX_ATTEMPTS
from build_standing import HEIGHT
from teleop_core import DriveGate, encode

HOME=(0.,0.,HEIGHT)
FLOOR=(0.,0.,.35937)
RPY=(0.,0.,0.)

class ArmingTests(unittest.TestCase):
    def setUp(self):
        self.v=ArmingVerifier(0.)
        self.v.record_attempt(0,HOME,RPY,0.)
    def sample(self,t,xyz=HOME,rpy=RPY,error=0.,wall=None):
        return self.v.observe(round(t*1e9),xyz,rpy,error,t if wall is None else wall)
    def settle(self,start=1.,xyz=FLOOR):
        for i in range(9):
            status=self.sample(start+i*.25,xyz)
        return status
    def test_delayed_release_retries_only_while_supported(self):
        self.assertEqual(self.sample(1.),"WAITING")
        self.assertEqual(self.sample(2.),"RETRY")
        self.v.record_attempt(2_000_000_000,HOME,RPY,2.)
        self.assertEqual(self.sample(2.5,(0.,0.,.410)),"SETTLING")
        with self.assertRaises(RuntimeError):
            self.v.record_attempt(2_500_000_000,HOME,RPY,2.5)
        self.assertEqual(self.settle(3.),"SETTLED")
        self.assertEqual(self.v.attempts,2)
    def test_persistent_support_fails_closed(self):
        for i in range(1,MAX_ATTEMPTS):
            t=2.*i
            self.assertEqual(self.sample(t),"RETRY")
            self.v.record_attempt(round(t*1e9),HOME,RPY,t)
        with self.assertRaisesRegex(RuntimeError,"Support did not release"):
            self.sample(MAX_ATTEMPTS*2.)
    def test_release_during_long_gui_pause(self):
        # Wall time can be much larger than simulation time. No premature retry.
        self.assertEqual(self.sample(.5,wall=10.),"WAITING")
        self.assertEqual(self.sample(.8,(0.,0.,.412),wall=12.),"SETTLING")
        for i in range(9):
            status=self.sample(1.+i*.25,FLOOR,wall=15.+i)
        self.assertEqual(status,"SETTLED")
    def test_internal_gaps_do_not_establish_stability(self):
        self.assertEqual(self.sample(1.,FLOOR),"SETTLING")
        self.assertEqual(self.sample(3.1,FLOOR),"SETTLING")
        self.assertEqual(self.settle(3.35),"SETTLED")
    def test_tilt_resets_stable_window(self):
        self.sample(1.,FLOOR)
        self.sample(1.25,FLOOR)
        self.sample(1.5,FLOOR,(.06,0.,0.))
        self.assertEqual(self.settle(2.),"SETTLED")
    def test_non_nominal_height_never_ready(self):
        self.assertEqual(self.sample(1.,(0.,0.,.4)),"SETTLING")
        with self.assertRaisesRegex(RuntimeError,"failed to reach stable"):
            self.sample(13.1,(0.,0.,.4))
    def test_fall_or_unsafe_joint_state_fails(self):
        with self.assertRaisesRegex(RuntimeError,"Unsafe startup"):
            self.sample(1.,(0,0,.25))
    def test_return_to_support_fails(self):
        self.sample(1.,FLOOR)
        with self.assertRaisesRegex(RuntimeError,"returned to supported"):
            self.sample(1.5)
    def test_gate_ignores_commands_during_arming(self):
        gate=DriveGate()
        gate.supported()
        self.assertTrue(gate.enable()[0])
        gate.arming_detail("Waiting for release")
        gate.receive(encode(None,"normal"))
        gate.receive(encode("forward","normal"))
        self.assertIsNone(gate.next_cycle())
        gate.ready()
        self.assertFalse(gate.receive(encode("forward","normal")))
