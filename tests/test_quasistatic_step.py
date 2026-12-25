"""Regression checks for whole-body COM and quasi-static step planning."""
from pathlib import Path
import json
import math
import unittest
import xml.etree.ElementTree as ET
from test_crawl_kinematics import model
from leg_kinematics import LEGS, JOINTS, load_geometries
from quasistatic_step import read_pose_retry, mass_properties, plan_step, com_body, margin, world_point, arc_endpoint, STEP_M, MIN_MARGIN_M, ORDER

ROOT=Path(__file__).resolve().parents[1]

class StepTests(unittest.TestCase):
    def setUp(self):
        self.g=load_geometries(model())
        self.m={"body_link":(5.,(0.,0.,0.))}
        for l in LEGS:
            for k,v in zip(("hip","thigh","shank","foot"),[(.32,(0,self.g[l].offset/2,0)),(.60,(0,0,-.1)),(.36,(0,0,-.1)),(.08,(0,0,0))]):
                self.m[f"{l}_{k}_link"]=v
        self.nominal=json.loads((ROOT/"src/radscout_description/config/nominal_pose.json").read_text())["joint_positions"]

    def test_empty_pose_retry(self):
        replies=iter(["","valid"])
        self.assertEqual(read_pose_retry(lambda:next(replies),lambda x:x),"valid")
        replies=iter(["bad","valid"])
        def parse(value):
            if value!="valid":
                raise ValueError("invalid")
            return value
        with self.assertRaises(ValueError):
            read_pose_retry(lambda:next(replies),parse)
        self.assertEqual(next(replies),"valid")

    def test_inertial_origin_default(self):
        root=model()
        for name,(mass,xyz) in self.m.items():
            link=ET.SubElement(root,"link",name=name)
            inertial=ET.SubElement(link,"inertial")
            ET.SubElement(inertial,"mass",value=str(mass))
            if not name.endswith("_foot_link"):
                ET.SubElement(inertial,"origin",xyz=" ".join(map(str,xyz)))
        self.assertEqual(mass_properties(root),self.m)

    def test_nominal_com(self):
        x,y,z=com_body(self.g,self.m,self.nominal)
        self.assertAlmostEqual(y,0.)
        self.assertLess(abs(x),.03)
        self.assertTrue(-.15<z<0.)

    def test_signed_margin(self):
        tri=[(0,0,0),(1,0,0),(0,1,0)]
        self.assertAlmostEqual(margin((.1,.1,0),tri),.1)
        self.assertLess(margin((1,1,0),tri),0.)

    def test_world_rotation(self):
        x,y,z=world_point((1,0,0),(1,2,3),(0,0,math.pi/2))
        self.assertAlmostEqual(x,1.)
        self.assertAlmostEqual(y,3.)
        self.assertAlmostEqual(z,3.)

    def test_plan_order_margins_and_return(self):
        stages=plan_step(self.g,self.m,self.nominal)
        self.assertEqual(len(stages),13)
        self.assertEqual(tuple(s.swing for s in stages if s.kind=="lift"),ORDER)
        self.assertTrue(all(s.min_support_margin>=MIN_MARGIN_M for s in stages if s.kind in ("lift","place")))
        self.assertAlmostEqual(stages[-1].body[0],STEP_M)
        self.assertLess(math.dist(stages[-1].points[-1][1],tuple(self.nominal[n] for n in JOINTS)),1e-8)
        for l,g in self.g.items():
            self.assertAlmostEqual(stages[-1].feet[l][0]-g.forward([self.nominal[n] for n in g.names])[0],STEP_M)

    def test_support_margin_rejects_unstable_mass_distribution(self):
        self.m["body_link"]=(100.,(1.,0.,0.))
        with self.assertRaises(ValueError):
            plan_step(self.g,self.m,self.nominal)

    def test_wide_stride_plan_and_scaled_motion(self):
        from operator_core import scaled_plan
        stages=plan_step(self.g,self.m,self.nominal,step_m=.060)
        self.assertEqual(len(stages),13)
        self.assertEqual(tuple(s.swing for s in stages if s.kind=="lift"),ORDER)
        self.assertGreater(min(s.min_support_margin for s in stages if s.min_support_margin is not None),.059)
        self.assertAlmostEqual(stages[-1].body[0],.060)
        for l,g in self.g.items():
            self.assertAlmostEqual(stages[-1].feet[l][0]-g.forward([self.nominal[n] for n in g.names])[0],.060)
        scaled=scaled_plan(stages,self.nominal)
        self.assertAlmostEqual(sum(s.points[-1][0] for s in scaled),18.)
        self.assertLess(math.dist(scaled[-1].points[-1][1],tuple(self.nominal[n] for n in JOINTS)),1e-8)

    def test_stride_bounds(self):
        for stride in (.0,.029,.081,float("nan"),float("inf")):
            with self.assertRaises(ValueError):
                plan_step(self.g,self.m,self.nominal,step_m=stride)

    def test_long_stride_48_placements_plan(self):
        from operator_core import scaled_plan
        from walk_profile import get_profile
        p=get_profile("long")
        stages=scaled_plan(plan_step(self.g,self.m,self.nominal,step_m=p.stride_m),self.nominal)
        self.assertEqual(len(stages),13)
        self.assertEqual(p.cycles*sum(s.kind=="place" for s in stages),48)
        self.assertGreater(min(s.min_support_margin for s in stages if s.min_support_margin is not None),.059)
        self.assertAlmostEqual(stages[-1].body[0],p.stride_m)
        self.assertAlmostEqual(sum(s.points[-1][0] for s in stages),18.)
        self.assertLess(math.dist(stages[-1].points[-1][1],tuple(self.nominal[n] for n in JOINTS)),1e-8)
        for l,g in self.g.items():
            self.assertAlmostEqual(stages[-1].feet[l][0]-g.forward([self.nominal[n] for n in g.names])[0],p.stride_m)
        qprev=tuple(self.nominal[n] for n in JOINTS)
        for stage in stages:
            tprev=0.
            for t,q in stage.points:
                self.assertLessEqual(max(abs(a-b)/(t-tprev) for a,b in zip(q,qprev)),1.2)
                tprev,qprev=t,q

    def test_reverse_and_both_turn_plans(self):
        for dx,yaw in ((-.06,0.),(0.,math.radians(10)),(0.,-math.radians(10))):
            stages=plan_step(self.g,self.m,self.nominal,step_m=dx,turn_rad=yaw)
            self.assertEqual(len(stages),13)
            self.assertAlmostEqual(stages[-1].yaw_rad,yaw)
            self.assertAlmostEqual(stages[-1].body[0],dx)
            self.assertGreater(min(s.min_support_margin for s in stages if s.min_support_margin is not None),.025)
            self.assertLess(math.dist(stages[-1].points[-1][1],tuple(self.nominal[n] for n in JOINTS)),1e-8)
            for l,g in self.g.items():
                x,y,z=g.forward([self.nominal[n] for n in g.names])
                expected=(dx+x*math.cos(yaw)-y*math.sin(yaw),x*math.sin(yaw)+y*math.cos(yaw))
                self.assertLess(math.dist(stages[-1].feet[l][:2],expected),1e-8)
        for dx,yaw in ((.06,.1),(0.,.01),(0.,.25)):
            with self.assertRaises(ValueError):
                plan_step(self.g,self.m,self.nominal,step_m=dx,turn_rad=yaw)


    def test_arc_plans_have_translated_rotated_feet_and_safe_return(self):
        for step in (-.045,.045):
            for yaw in (-math.radians(7),math.radians(7)):
                stages=plan_step(self.g,self.m,self.nominal,step_m=step,turn_rad=yaw)
                dx,dy=arc_endpoint(step,yaw)
                self.assertEqual(len(stages),13)
                self.assertEqual(tuple(s.swing for s in stages if s.kind=="lift"),ORDER)
                self.assertAlmostEqual(stages[-1].body[0],dx)
                self.assertAlmostEqual(stages[-1].body[1],dy)
                self.assertAlmostEqual(stages[-1].yaw_rad,yaw)
                self.assertGreater(min(s.min_support_margin for s in stages if s.min_support_margin is not None),.025)
                self.assertTrue(all(abs(s.yaw_rad)>0. for s in stages))
                angles=[s.yaw_rad/yaw for s in stages]
                self.assertEqual(angles,sorted(angles))
                self.assertLess(math.dist(stages[-1].points[-1][1],tuple(self.nominal[n] for n in JOINTS)),1e-8)
                for l,g in self.g.items():
                    original=g.forward([self.nominal[n] for n in g.names])
                    x,y,z=original
                    expected=(dx+x*math.cos(yaw)-y*math.sin(yaw),dy+x*math.sin(yaw)+y*math.cos(yaw))
                    self.assertLess(math.dist(stages[-1].feet[l][:2],expected),1e-8)
                    self.assertGreater(math.dist(stages[-1].feet[l][:2],original[:2]),.020)
        for step,yaw in ((.034,.1),(.051,.1),(.045,.01),(.045,.15)):
            with self.assertRaises(ValueError):
                plan_step(self.g,self.m,self.nominal,step_m=step,turn_rad=yaw)
