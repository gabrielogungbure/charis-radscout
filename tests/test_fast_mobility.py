"""Retiming, exact waypoint admission and continuous mission regression."""
import unittest
import test_compact_trot as fixtures
from test_mission_core import standing
from operator_core import compact_plan_for_speed, MAX_JOINT_SPEED
from mission_core import ContinuousMission
from navigation_core import ContinuousCorridor, WAYPOINT_STOP

class MobilityTests(unittest.TestCase):
    def test_boost_preserves_joint_samples_and_limits(self):
        f=fixtures.CompactTests();f.setUp()
        for motion in ("forward","reverse"):
            p=f.plan(motion,"compact")
            standard,base=compact_plan_for_speed(p,f.q,"fast")
            boost,stats=compact_plan_for_speed(p,f.q,"fast",boost=True)
            self.assertLess(stats["planned_cycle_s"],.85*base["planned_cycle_s"])
            self.assertLessEqual(stats["peak_joint_rad_s"],MAX_JOINT_SPEED)
            self.assertGreaterEqual(stats["minimum_stage_s"],.549999)
            self.assertEqual([[q for _,q in s.points] for s in standard],[[q for _,q in s.points] for s in boost])
            self.assertEqual([s.min_support_margin for s in standard],[s.min_support_margin for s in boost])

    def test_drive_waypoint_and_home_even_if_command_still_live(self):
        m=ContinuousCorridor((0.,0.))
        for i,x in enumerate([0.,.086,.172,.259]):
            n=standing(i,x)["navigation"]
            self.assertEqual(m.reason(n,n["xyz"],0.,"forward",i,i==0),WAYPOINT_STOP if i==3 else None)
        for i,x in enumerate([.259,.194,.129,.064],3):
            n=standing(i,x)["navigation"]
            self.assertEqual(m.reason(n,n["xyz"],0.,"reverse",i,i==3),WAYPOINT_STOP if i==6 else None)
        n=standing(6,.064)["navigation"]
        self.assertEqual(m.reason(n,n["xyz"],0.,"reverse",7,False),"Missing corroborated boundary scan")

    def test_segment_limit_and_obstacle(self):
        m=ContinuousCorridor((0.,0.));n=standing(0)["navigation"]
        self.assertIsNone(m.reason(n,n["xyz"],0.,"forward",0,True))
        n=standing(6,.1)["navigation"]
        self.assertEqual(m.reason(n,n["xyz"],0.,"forward",6,False),"Continuous segment cycle limit reached")
        n=standing(2,.17,grid=[-1]*10000)["navigation"]
        self.assertEqual(m.reason(n,n["xyz"],0.,"forward",2,False),"Unobserved corridor")

    def test_stream_until_drive_finishes_waypoint(self):
        f=ContinuousMission();d=standing();f.start(d,True)
        self.assertEqual(f.tick(d,0,True,True),("forward",False))
        for i in range(1,4):
            d=standing(i-1,.086*(i-1));d.update(state="RUNNING",active="forward",executing_cycle=i)
            self.assertEqual(f.tick(d,i,True,True),("forward",False))
        d=standing(3,.259);d.update(state="HOLDING",stop_reason=WAYPOINT_STOP)
        self.assertEqual(f.tick(d,4,True,True),(None,False))
        d["state"]="STOPPED"
        f.tick(d,20,True,True)
        self.assertEqual(f.state,"DWELL")

    def test_unexpected_stop_never_restarts(self):
        f=ContinuousMission();d=standing();f.start(d,True);f.tick(d,0,True,True)
        d.update(state="RUNNING",active="forward",executing_cycle=1)
        f.tick(d,1,True,True)
        d=standing(1,.086);d["stop_reason"]="Command timeout"
        self.assertEqual(f.tick(d,15,True,True),(None,False));self.assertEqual(f.state,"BLOCKED")
        self.assertEqual(f.tick(d,16,True,True),(None,False))

    def test_supervision_loss_and_pause(self):
        for pause in (True,False):
            f=ContinuousMission();d=standing();f.start(d,True);f.tick(d,0,True,True)
            d.update(state="RUNNING",active="forward",executing_cycle=1)
            f.tick(d,1,True,True)
            if pause:f.halt("PAUSING","Operator pause",d,2)
            self.assertEqual(f.tick(d,2,pause,True),(None,False))
            n=standing(1,.086)
            f.tick(n,12,True,True);f.tick(n,13,True,True)
            self.assertEqual(f.state,"PAUSED" if pause else "ABORTED")
