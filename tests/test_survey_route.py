"""Offline verification of route admission and cosmetic-only geometry."""
import copy
import json
import math
import unittest
import xml.etree.ElementTree as ET
from test_mission_core import standing,running
import test_standing_source as fixtures
from mission_core import SurveyMission,DWELL_S
from route_core import (ROUTE_POINTS,TARGET_LEASE,HOME,wire_target,decode_target,acknowledged,target_goal)
from dynamic_navigation_core import DynamicCorridor,WAYPOINT_BRAKE
from dynamic_drive_core import Request
from navigation_core import BLOCKED_GOAL
from build_standing import build_standing_world

class RouteTests(unittest.TestCase):
    def test_exclusive_target_lease_bound_to_segment(self):
        t=("wp1",1)
        self.assertEqual(decode_target(wire_target(t)),t)
        for malformed in ('{}','[]','null','{"target":"evil","segment":1}','{"target":"wp1","segment":true}','{"target":"wp1","segment":0}'):
            self.assertIsNone(decode_target(malformed))
        self.assertEqual(acknowledged((t,3.),3.1,1,1),t)
        for now,segment,count in ((3.1,2,1),(3.1,1,2),(3.1,1,0),(3.+TARGET_LEASE+.001,1,1),(2.99,1,1)):
            self.assertIsNone(acknowledged((t,3.),now,segment,count))
        self.assertEqual(target_goal(HOME,(.003,.002)),(.003,.002))
        with self.assertRaises(ValueError):target_goal("outside",(0,0))
    def test_braking_targets_are_distinct(self):
        c=DynamicCorridor((0.,0.));n=standing()["navigation"]
        req=Request("forward","fast")
        self.assertIsNone(c.admission(n,(0,0,.359),0,req,0,ROUTE_POINTS[0]))
        self.assertEqual(c.guard(n,(.09,0,.359),0,"forward",1,4,False,ROUTE_POINTS[0]),WAYPOINT_BRAKE)
        self.assertIsNone(c.guard(n,(.09,0,.359),0,"forward",1,4,False,ROUTE_POINTS[1]))
        n2=standing(1,.125)["navigation"]
        self.assertEqual(c.admission(n2,(.125,0,.359),0,req,1,ROUTE_POINTS[0]),"Waypoint already reached")
        self.assertIsNone(c.admission(n2,(.125,0,.359),0,req,1,ROUTE_POINTS[1]))
    def complete_leg(self,f,d,cycle,x,stamp):
        direction=f.tick(d,0,True,True)[0]
        f.tick({**running(d,cycle),"active":direction},1,True,True)
        n={**standing(cycle,x,stamp),"stop_reason":WAYPOINT_BRAKE}
        f.tick(n,5,True,True)
        return n
    def dwell(self,f,n):
        self.assertEqual(f.state,"DWELL")
        f.tick(n,6,True,True)
        n["pose_stamp_ns"]+=int(DWELL_S*1e9)
        f.tick(n,12,True,True)
    def test_two_verified_stations_then_home(self):
        f=SurveyMission();d=standing();self.assertTrue(f.start(d,True)[0])
        n=self.complete_leg(f,d,1,.125,20_000_000_000)
        self.assertIsNone(f.target_packet());self.dwell(f,n)
        self.assertEqual(f.state,"OUTBOUND");self.assertEqual(f.goal,ROUTE_POINTS[1])
        self.assertEqual(len(f.checkpoints),1)
        m=self.complete_leg(f,n,2,.25,40_000_000_000);self.dwell(f,m)
        self.assertEqual(f.state,"RETURN");self.assertEqual([c["band"] for c in f.checkpoints],["BACKGROUND","HIGH"])
        self.assertGreater(f.checkpoints[1]["index"],f.checkpoints[0]["index"])
        self.complete_leg(f,m,3,.015,60_000_000_000);self.assertEqual(f.state,"COMPLETE")
    def test_target_only_for_current_segment_and_no_restart(self):
        f=SurveyMission();d=standing();f.start(d,True)
        self.assertEqual(f.tick(d,0,True,True),("forward",False));self.assertEqual(f.target_packet(),("wp1",1))
        r={**running(d,1),"active":"forward"};f.tick(r,1,True,True)
        f.tick(r,2,False,True);self.assertEqual(f.state,"ABORTING");self.assertIsNone(f.target_packet())
        n=standing(1,.10,20_000_000_000);f.tick(n,6,True,True);f.tick(n,7,True,True)
        self.assertEqual(f.state,"ABORTED");self.assertEqual(f.tick(n,8,True,True),(None,False))
        f.return_home(n,True);f.tick(n,9,True,True);self.assertEqual(f.target_packet(),("home",2))
    def test_blocked_route_never_sends_destination(self):
        f=SurveyMission();d=standing();f.start(d,True,BLOCKED_GOAL)
        self.assertEqual(f.tick(d,0,True,True),(None,False))
        self.assertEqual(f.state,"BLOCKED");self.assertIsNone(f.target_packet())

class IndustrialShellTests(unittest.TestCase):
    def test_visual_only_world(self):
        fixture=fixtures.StandingSourceTests()
        def world(shell):
            robot=fixture.model()
            model=robot.find("model")
            for leg in ("fl","fr","rl","rr"):
                for kind in ("hip","thigh"):
                    link=ET.SubElement(model,"link",name=f"{leg}_{kind}_link")
                    ET.SubElement(ET.SubElement(link,"inertial"),"mass").text=".3"
            return build_standing_world(fixture.world(),robot,pose_stream=True,balance=True,navigation=True,shell=shell)
        a,b=world("baseline"),world("industrial")
        model=b.find("world/model[@name='radscout']")
        self.assertGreaterEqual(len([v for v in model.iter("visual") if v.get("name","").startswith("industrial_")]),25)
        # Whole world identical after stripping visual elements, including
        # contacts, joints, inertia, plugin parameters and collisions.
        def physical(tree):
            for el in tree.iter():
                for v in list(el.findall("visual")):el.remove(v)
            return ET.tostring(tree)
        self.assertEqual(physical(a),physical(b))
