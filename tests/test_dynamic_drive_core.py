import math
import unittest
import test_quasistatic_step as fixtures
from dynamic_core import Gait, envelope, PERIOD
from dynamic_drive_core import *

class DriveTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.StepTests();f.setUp();self.g=DriveGait(f.g,f.m,f.nominal);self.base=Gait(f.g,f.m,f.nominal)
    def test_all_requests_and_preflight(self):
        for direction in AXES:
            for speed in SPEEDS:
                self.assertEqual(decode(encode(direction,speed)),Request(direction,speed))
        self.assertLess(self.g.preflight_live(),MAX_RATE)
        for value in [(math.nan,0,0,0,0,0),(.056,0,0,0,0,0),(.03,1,0,0,0,0),(.03,0,0,0,0,.12)]:
            with self.assertRaises(ValueError):decode(value)
    def test_forward_equivalence(self):
        for i in range(1,320):
            t=i*.04
            self.assertLess(math.dist(self.g.live_joints(t,envelope(t),.055,0),self.base.joints(t)),1e-10)
    def test_directional_displacements(self):
        t=0.4;f=self.g.feet
        a=self.g.live_targets(t,1,.055,0);b=self.g.live_targets(t,1,-.045,0)
        self.assertGreater(self.g.live_targets(.1,1,.055,0)["fl"][0],a["fl"][0])
        self.assertLess(self.g.live_targets(.1,1,-.045,0)["fl"][0],b["fl"][0])
        l=self.g.live_targets(t,1,0,.12);r=self.g.live_targets(t,1,0,-.12)
        self.assertGreater(l["fl"][1],r["fl"][1])
        self.assertLess(l["rr"][1],r["rr"][1])
    def test_reverse_swing_uses_front_lift_bias(self):
        t=.825*PERIOD
        a=self.g.live_targets(t,1,.045,0);b=self.g.live_targets(t,1,-.045,0)
        self.assertGreater(b["fl"][2],a["fl"][2])
        self.assertLess(b["rr"][2],a["rr"][2])
    def test_oscillator_ramps_and_sticky_stop(self):
        req=Request("forward","fast");o=Oscillator(req)
        for _ in range(81):o.step(.04,req)
        self.assertEqual(o.a,1.)
        o.step(.04,Request("forward_left","normal"))
        self.assertLess(o.vx,.055);self.assertGreater(o.w,0)
        for _ in range(81):o.step(.04,None)
        self.assertTrue(o.done);self.assertEqual(o.a,0.)
        o.step(.04,req);self.assertEqual(o.a,0.)
        self.assertEqual(self.g.live_joints(*o.future(.06)),self.g.nominal)
    def test_gate_timeout_and_neutral_interlock(self):
        now=[0.];g=Gate(lambda:now[0]);g.supported()
        self.assertTrue(g.enable()[0]);g.ready()
        command=encode("forward","fast")
        self.assertFalse(g.receive(command));self.assertIsNone(g.start(True))
        g.receive(encode(None,"fast"));g.receive(command)
        self.assertEqual(g.start(True),Request("forward","fast"))
        now[0]=1.;g.receive(command);self.assertEqual(g.state,"STOPPING")
        self.assertIsNone(g.next());g.holding();g.ready(stopped=True)
        self.assertFalse(g.receive(command))
        self.assertIsNone(g.start(True))
    def test_release_cancels_pending_start(self):
        g=Gate();g.supported();g.enable();g.ready();g.receive(encode(None,"fast"));g.receive(encode("forward","fast"))
        g.receive(encode(None,"fast"));self.assertIsNone(g.start(True))
    def test_opposite_and_slider(self):
        g=Gate();g.supported();g.enable();g.ready();g.receive(encode(None,"fast"))
        g.receive(encode("forward","slow"));g.start(True)
        g.receive(encode("forward_left","fast"));self.assertEqual(g.next(),Request("forward_left","fast"))
        g.receive(encode("reverse_left","fast"));self.assertEqual(g.state,"STOPPING")


class FeedbackAlignmentTests(unittest.TestCase):
    def pose(self,ms):
        from types import SimpleNamespace
        return SimpleNamespace(stamp_ns=ms*1_000_000)
    def test_accept_aligned_samples(self):
        p=self.pose(100)
        def read_joint(after,timeout):
            self.assertEqual(after,75_000_000-1)
            return ("measured",90_000_000)
        out=align_feedback(p,60_000_000,read_joint,lambda _:self.fail("Unnecessary pose read"))
        self.assertEqual(out,(p,"measured",90_000_000))
    def test_refresh_older_pose(self):
        p,q,stamp=align_feedback(self.pose(100),80_000_000,
            lambda after,timeout:("measured",150_000_000),lambda after:self.pose(140))
        self.assertEqual((p.stamp_ns,q,stamp),(140_000_000,"measured",150_000_000))
    def test_refresh_joint_after_newer_pose(self):
        values=iter([150_000_000,215_000_000])
        p,q,stamp=align_feedback(self.pose(100),80_000_000,
            lambda after,timeout:("measured",next(values)),lambda after:self.pose(210))
        self.assertEqual((p.stamp_ns,stamp),(210_000_000,215_000_000))
    def test_never_accept_queued_stale_feedback(self):
        with self.assertRaisesRegex(RuntimeError,"Nonadvancing joint"):
            align_feedback(self.pose(100),80_000_000,lambda after,timeout:("stale",70_000_000),lambda _:self.fail())
    def test_reject_nonadvancing_pose(self):
        with self.assertRaisesRegex(RuntimeError,"Nonadvancing body"):
            align_feedback(self.pose(100),80_000_000,lambda after,timeout:("new",150_000_000),lambda _:self.pose(100))
    def test_reject_unmatched_on_deadline(self):
        t=iter([0.,0.,0.,2.])
        with self.assertRaisesRegex(RuntimeError,"Could not synchronise"):
            align_feedback(self.pose(100),80_000_000,lambda after,timeout:("new",150_000_000),
                lambda _:self.fail(),clock=lambda:next(t))
