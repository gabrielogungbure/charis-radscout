"""Regression tests for static sensor geometry, map, goal and drive admission."""
import math
import unittest
import test_quasistatic_step as _fixtures
from navigation_core import *
from teleop_core import DriveGate,encode
import test_standing_source as standing_fixtures
# Avoid importing TestCase under its class name (unittest would discover it twice).

class NavigationTests(unittest.TestCase):
    def snapshot(self,x=0.):
        return Mapper().record(0,1,(x,0,.359),0,(x,0,.359),0)
    def test_scan_rotates_and_reports_no_hit(self):
        scan=scan_at(0,0,0)
        self.assertAlmostEqual(scan[180],.78)
        self.assertIsNone(scan[0])
        self.assertAlmostEqual(scan_at(.25,0,0)[180],.53)
        self.assertAlmostEqual(scan_at(0,0,math.pi)[0],.78)
    def test_observations_not_prefilled(self):
        m=Mapper()
        self.assertEqual(set(m.grid),{-1})
        s=self.snapshot()
        self.assertEqual(set(s["grid"]),{-1,0,100})
        self.assertEqual(s["grid"][cell(0,0)],0)
        self.assertEqual(s["grid"][cell(.79,0)],100)
    def test_clear_blocked_unknown_waypoints(self):
        s=self.snapshot()
        self.assertEqual(waypoint_decision(s,SAFE_GOAL)[0],"forward")
        self.assertEqual(waypoint_decision(s,BLOCKED_GOAL),("blocked","Obstacle in planned corridor"))
        self.assertEqual(waypoint_decision(s,(0,.6))[0],"blocked")
        self.assertEqual(corridor_reason([-1]*(SIZE*SIZE),(0,0),(.1,0)),"Unobserved corridor")
        self.assertEqual(waypoint_decision(self.snapshot(.259),SAFE_GOAL)[0],"reached")
    def test_cycle_gate_at_each_verified_endpoint(self):
        for x in (0,.086,.172):
            s=self.snapshot(x)
            self.assertIsNone(cycle_reason(s,s["xyz"],0,"forward",0))
        s=self.snapshot(.259)
        self.assertEqual(cycle_reason(s,s["xyz"],0,"forward",0),"Obstacle in planned corridor")
        self.assertIsNone(cycle_reason(s,s["xyz"],0,"reverse",0))
        self.assertIsNotNone(cycle_reason(s,s["xyz"],0,"forward",1))
        self.assertIsNotNone(cycle_reason(s,(.30,0,.359),0,"reverse",0))
        self.assertIsNotNone(cycle_reason(s,s["xyz"],0,"left",0))
    def test_gate_refuses_and_recovers(self):
        g=DriveGate(clock=lambda:0);g.supported();g.enable();g.ready()
        g.receive(encode(None,"fast"));g.receive(encode("forward","fast"))
        self.assertIsNone(g.next_cycle(admit=lambda c:"Obstacle in planned corridor"))
        self.assertEqual(g.snapshot()["cycles"],0)
        self.assertFalse(g.snapshot()["neutral"])
        self.assertEqual(g.snapshot()["stop_reason"],"Obstacle in planned corridor")
        g.receive(encode(None,"fast"));g.receive(encode("reverse","fast"))
        self.assertEqual(g.next_cycle(admit=lambda c:None).direction,"reverse")
        g.finish_cycle()
        self.assertIsNone(g.next_cycle(admit=lambda c:"Obstacle in planned corridor"))
        self.assertEqual(g.snapshot()["state"],"HOLDING")
    def test_correlated_pose_and_stamp_validation(self):
        m=Mapper();m.record(0,1,(0,0,.359),0,(0,0,.359),0)
        for args in ((1,1,(0,0,.359),0,(0,0,.359),0),(1,2,(0,0,.359),0,(.1,0,.359),0),
                     (1,2,(0,0,.359),0,(0,0,.359),.2),(3,2,(0,0,.359),0,(0,0,.359),0)):
            with self.assertRaises(RuntimeError):m.record(*args)
    def test_collision_and_range_map_share_geometry(self):
        from build_standing import build_standing_world
        f=standing_fixtures.StandingSourceTests()
        world=build_standing_world(f.world(),f.model(),pose_stream=True,teleop=True,navigation=True).find("world")
        for box in BOXES:
            obstacle=world.find(f"model[@name='{box.name}']")
            self.assertEqual(obstacle.findtext("static"),"true")
            self.assertEqual(tuple(map(float,obstacle.findtext("pose").split()[:3])),(box.x,box.y,box.height/2))
            self.assertEqual(tuple(map(float,obstacle.findtext("link/collision/geometry/box/size").split())),(box.sx,box.sy,box.height))
        baseline=build_standing_world(f.world(),f.model(),pose_stream=True,teleop=True).find("world")
        self.assertIsNone(baseline.find("model[@name='inspection_barrier']"))
if __name__=="__main__":unittest.main()
