import math
import unittest
from types import SimpleNamespace
from test_mission_core import standing, running
from mission_core import DynamicMission, DWELL_S
from dynamic_drive_core import Gate, Request, encode
from dynamic_navigation_core import (DynamicCorridor,observed_corridor,mission_waypoint,stopping_distance,WAYPOINT_BRAKE)
from navigation_core import corridor_reason, Mapper, SAFE_GOAL, BLOCKED_GOAL

class DynamicMissionTests(unittest.TestCase):
    def setUp(self):
        self.d=standing()
    def test_observed_corridor_implementation(self):
        grid=self.d["navigation"]["grid"]
        for x in (-.5,0,.05,.15,.25,.4,.8,1.):
            for y in (-.3,0.,.05,.2):
                end=(x,y)
                self.assertEqual(observed_corridor(grid,(0.,0.),end),corridor_reason(grid,(0.,0.),end))
    def test_braking_integral_and_conservative_envelope(self):
        self.assertGreater(stopping_distance("forward",1,True),stopping_distance("forward",1))
        self.assertAlmostEqual(stopping_distance("forward",1),.030*1.6+.006)
        self.assertLess(stopping_distance("forward",.5),stopping_distance("forward",1))
    def test_drive_side_admission_and_braking(self):
        c=DynamicCorridor((0.,0.));n=self.d["navigation"]
        self.assertIsNone(c.admission(n,(0,0,.359),0,Request("forward","fast"),0))
        self.assertIsNotNone(c.admission(n,(0,0,.359),0,Request("left","fast"),0))
        self.assertIsNotNone(c.admission(n,(0,0,.359),0,Request("forward","slow"),0))
        self.assertIsNotNone(c.admission(n,(.1,0,.359),0,Request("forward","fast"),0))
        self.assertIsNone(c.guard(n,(.07,0,.359),0,"forward",1,3.,False))
        self.assertEqual(c.guard(n,(.20,0,.359),0,"forward",1,4.,False),WAYPOINT_BRAKE)
        self.assertIsNone(c.guard(n,(.24,0,.359),0,"forward",.4,5.,True))
        with self.assertRaises(RuntimeError):c.guard(n,(.44,0,.359),0,"forward",0,5.,True)
    def test_gate_rejects_before_motion(self):
        g=Gate();g.supported();g.enable();g.ready();g.receive(encode(None,"fast"));g.receive(encode("left","fast"))
        self.assertIsNone(g.start(True,admit=lambda r:"not allowed"));self.assertEqual(g.state,"READY")
        self.assertEqual(g.snapshot()["stop_reason"],"not allowed")
    def test_blocked_goal(self):
        f=DynamicMission();f.start(self.d,True,BLOCKED_GOAL)
        self.assertEqual(f.tick(self.d,0,True,True),(None,False));self.assertEqual(f.state,"BLOCKED")
    def test_nominal_and_no_restart_after_unexpected_stop(self):
        f=DynamicMission();f.start(self.d,True)
        self.assertEqual(f.tick(self.d,0,True,True),("forward",False))
        r={**running(self.d,1),"active":"forward"};self.assertEqual(f.tick(r,1,True,True),("forward",False))
        self.assertEqual(f.tick({**r,"state":"STOPPING"},2,True,True),(None,False))
        n={**standing(1,.25,20_000_000_000),"stop_reason":WAYPOINT_BRAKE}
        f.tick(n,5,True,True);self.assertEqual(f.state,"DWELL")
        f.tick(n,6,True,True);n["pose_stamp_ns"]+=int(DWELL_S*1e9)
        f.tick(n,12,True,True);self.assertEqual(f.state,"RETURN")
        self.assertEqual(f.tick(n,13,True,True),("reverse",False))
        r={**running(n,2),"active":"reverse"};f.tick(r,14,True,True)
        end={**standing(2,.03,40_000_000_000),"stop_reason":WAYPOINT_BRAKE}
        f.tick(end,20,True,True);self.assertEqual(f.state,"COMPLETE")
        g=DynamicMission();g.start(self.d,True);g.tick(self.d,0,True,True);g.tick({**running(self.d,1),"active":"forward"},1,True,True)
        g.tick({**standing(1,.10,10_000_000_000),"stop_reason":"Command timeout"},8,True,True)
        self.assertEqual(g.state,"BLOCKED")
    def test_lost_supervision_requires_explicit_recovery(self):
        f=DynamicMission();f.start(self.d,True);f.tick(self.d,0,True,True)
        r={**running(self.d,1),"active":"forward"};f.tick(r,.1,True,True)
        f.tick(r,.2,False,True);self.assertEqual(f.state,"ABORTING")
        n=standing(1,.12,20_000_000_000);f.tick(n,2,True,True);f.tick(n,3,True,True)
        self.assertEqual(f.state,"ABORTED");self.assertEqual(f.tick(n,4,True,True),(None,False))
        self.assertTrue(f.return_home(n,True)[0]);self.assertEqual(f.tick(n,5,True,True),("reverse",False))

    def test_planned_undershoot_correction_is_bounded(self):
        f=DynamicMission();f.start(self.d,True);f.tick(self.d,0,True,True)
        f.tick({**running(self.d,1),"active":"forward"},1,True,True)
        end={**standing(1,.19,20_000_000_000),"stop_reason":WAYPOINT_BRAKE}
        self.assertEqual(f.tick(end,5,True,True),(None,False))
        self.assertTrue(f.step["correction"])
        self.assertEqual(f.tick(end,6,True,True),("forward",False))
        f.tick({**running(end,2),"active":"forward"},7,True,True)
        n={**standing(2,.21,30_000_000_000),"stop_reason":WAYPOINT_BRAKE}
        f.tick(n,10,True,True);self.assertEqual(f.state,"BLOCKED")
