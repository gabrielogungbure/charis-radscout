"""Offline checks for bounded operator gates and measured contact evidence."""
from pathlib import Path
import json
import sys
import time
import unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src/radscout_control/scripts"))
from operator_core import WalkGate, ContactBuffer, contact_pair, scaled_plan, initial_contact_source, check_world_pose, world_cycle_advance, retryable_native_pose_response, scene_model_position
from leg_kinematics import LEGS, JOINTS, load_geometries
from quasistatic_step import plan_step
from test_crawl_kinematics import model
from build_standing import build_standing_world
import test_standing_source


class OperatorTests(unittest.TestCase):
    def test_run_stop_cycle_boundary(self):
        g=WalkGate()
        self.assertFalse(g.run()[0])
        g.set("READY","ready")
        self.assertTrue(g.run()[0])
        self.assertFalse(g.run()[0])
        self.assertTrue(g.stop()[0])
        self.assertEqual(g.cycle_finished(),(True,True))
        self.assertEqual(g.snapshot()["completed"],1)
        self.assertEqual(g.snapshot()["state"],"HOLDING")
        self.assertFalse(g.run()[0])

    def test_resume_only_after_verified_stop_preserves_cycle_count(self):
        g=WalkGate(limit=2)
        g.set("READY","ready")
        g.run()
        g.stop()
        self.assertEqual(g.cycle_finished(),(True,True))
        self.assertFalse(g.run()[0])  # HOLDING is not resumable
        g.set("STOPPED","verified")
        self.assertTrue(g.run()[0])
        self.assertEqual(g.snapshot()["completed"],1)
        g.stop()
        self.assertEqual(g.cycle_finished(),(True,False))  # final cycle completes even if Stop pending
        g.set("COMPLETE","verified")
        self.assertFalse(g.run()[0])

    def test_native_world_pose_must_match_stationary_odometry(self):
        check_world_pose((.032,0,.36),(.031,0,.36),(.032,0,.36))
        with self.assertRaisesRegex(RuntimeError,"disagrees"):
            check_world_pose((0,0,.36),(.032,0,.36),(.032,0,.36))
        with self.assertRaisesRegex(RuntimeError,"stationary"):
            check_world_pose((.032,0,.36),(.032,0,.36),(.06,0,.36))

    def test_native_world_cycle_rejects_walk_in_place(self):
        self.assertAlmostEqual(world_cycle_advance((0,0,.36),(.032,0,.36)),.032)
        with self.assertRaises(RuntimeError):
            world_cycle_advance((0,0,.36),(0,0,.36))
        with self.assertRaises(RuntimeError):
            world_cycle_advance((0,0,.36),(.12,0,.36))

    def test_bounded_eight_cycles(self):
        g=WalkGate()
        g.set("READY","ready")
        g.run()
        for _ in range(7):
            self.assertEqual(g.cycle_finished(),(False,False))
        self.assertEqual(g.cycle_finished(),(True,False))

    def test_contact_freshness_and_wrong_collision(self):
        c=ContactBuffer()
        a=time.monotonic()
        for l in LEGS:
            c.ingest(l,[(f"radscout::{l}_shank::foot","ground::floor::floor_collision")])
        self.assertEqual(set(c.wait(LEGS,a,timeout=.01)),set(LEGS))
        with self.assertRaises(RuntimeError):
            c.wait(LEGS,time.monotonic()+1,timeout=.01)
        self.assertFalse(contact_pair("fl",[("radscout::fr_shank::foot","ground::floor::floor_collision")]))
        c.ingest("fl",[])
        with self.assertRaises(RuntimeError):
            c.wait(LEGS,a,timeout=.01)

    def test_native_contact_fallback_requires_no_ros_messages_and_positive_native_check(self):
        c=ContactBuffer()
        checked=[]
        def verified(legs):
            checked.extend(legs)
        self.assertEqual(initial_contact_source(c,verified,time.monotonic(),timeout=.01),"native_gazebo")
        self.assertEqual(checked,list(LEGS))
        def missing(legs):
            raise RuntimeError("Native foot contact missing")
        with self.assertRaisesRegex(RuntimeError,"Native foot contact missing"):
            initial_contact_source(c,missing,time.monotonic(),timeout=.01)

    def test_partial_or_negative_contact_stream_never_uses_fallback(self):
        c=ContactBuffer()
        c.ingest("fl",[])
        called=[]
        with self.assertRaisesRegex(RuntimeError,"Missing fresh named contact"):
            initial_contact_source(c,lambda legs:called.append(legs),time.monotonic(),timeout=.01)
        self.assertEqual(called,[])

    def test_positive_ros_stream_is_preferred(self):
        c=ContactBuffer()
        after=time.monotonic()
        for leg in LEGS:
            c.ingest(leg,[(f"radscout::{leg}_shank::foot","ground::floor::floor_collision")])
        self.assertEqual(initial_contact_source(c,lambda _:self.fail("Unexpected fallback"),after,timeout=.01),"ros_stream")

    def test_transient_native_lookup_retry_is_exact_and_world_specific(self):
        missing="Requesting state for world [radscout_standing]...\nNo model named <radscout> was found"
        self.assertTrue(retryable_native_pose_response(missing,"radscout_standing"))
        self.assertTrue(retryable_native_pose_response("","radscout_standing"))
        self.assertFalse(retryable_native_pose_response(missing,"other"))
        self.assertFalse(retryable_native_pose_response(missing.replace("radscout>","other>"),"radscout_standing"))

    def test_scene_model_position_requires_unique_exact_name(self):
        raw=json.dumps({"pose":[{"name":"radscout::body_link","position":{"x":0.}},
                                 {"name":"radscout","position":{"x":.161,"z":.359}}]})
        self.assertEqual(scene_model_position(raw),(.161,0.,.359))
        with self.assertRaises(ValueError):
            scene_model_position('{"pose":[{"name":"radscout::body_link","position":{}}]}')
        with self.assertRaises(ValueError):
            scene_model_position('{"pose":[{"name":"radscout","position":{}},{"name":"radscout","position":{}}]}')

    def test_forward_visual_reference_is_on_positive_x_without_collision(self):
        helper=test_standing_source.StandingSourceTests()
        original=helper.model()
        root=build_standing_world(helper.world(),original,pose_stream=True,walk_course=True,gui_engine="ogre")
        world=root.find("world")
        body=world.find("model[@name='radscout']/link[@name='body_link']")
        self.assertGreater(float(body.findtext("visual[@name='front_blue_face']/pose").split()[0]),0.)
        self.assertEqual(float(body.findtext("visual[@name='centre_roof_line']/pose").split()[0]),0.)
        self.assertFalse(body.findall("collision"))
        course=world.find("model[@name='walking_distance_scale']")
        self.assertEqual(float(course.findtext(".//visual[@name='start_line']/pose").split()[0]),0.)
        self.assertEqual(float(course.findtext(".//visual[@name='goal_line']/pose").split()[0]),.25)
        self.assertEqual(world.findtext("gui/plugin[@filename='MinimalScene']/engine"),"ogre")

    def test_visual_course_has_no_collisions(self):
        helper=test_standing_source.StandingSourceTests()
        root=build_standing_world(helper.world(),helper.model(),pose_stream=True,walk_course=True)
        scale=root.find("world/model[@name='walking_distance_scale']")
        self.assertIsNotNone(scale)
        self.assertEqual(len(scale.findall(".//collision")),0)
        self.assertGreaterEqual(len(scale.findall(".//visual")),9)

    def test_scaled_plan_remains_bounded(self):
        g=load_geometries(model())
        masses={"body_link":(5.,(0,0,0))}
        for l in LEGS:
            for k,v in zip(("hip","thigh","shank","foot"),[(.32,(0,g[l].offset/2,0)),(.60,(0,0,-.1)),(.36,(0,0,-.1)),(.08,(0,0,0))]):
                masses[f"{l}_{k}_link"]=v
        n=json.loads((ROOT/"src/radscout_description/config/nominal_pose.json").read_text())["joint_positions"]
        original=plan_step(g,masses,n)
        faster=scaled_plan(original,n)
        self.assertAlmostEqual(sum(s.points[-1][0] for s in faster),18.)
        self.assertEqual(faster[-1].points[-1][1],original[-1].points[-1][1])
        with self.assertRaises(ValueError):
            scaled_plan(original,n,2.)

    def test_wide_profile_goal_and_world_translation(self):
        from walk_profile import get_profile
        p=get_profile("wide")
        self.assertEqual(p.stride_m,.06)
        self.assertEqual(p.cycles,8)
        self.assertEqual(p.target_m,.50)
        self.assertAlmostEqual(world_cycle_advance((0.,0.,.359),(.060,0.,.359),p.min_cycle_m,p.max_cycle_m),.060)
        for x in (0.,.032,.1):
            with self.assertRaises(RuntimeError):
                world_cycle_advance((0.,0.,.359),(x,0.,.359),p.min_cycle_m,p.max_cycle_m)
        helper=test_standing_source.StandingSourceTests()
        root=build_standing_world(helper.world(),helper.model(),pose_stream=True,walk_course=True,walk_profile="wide")
        scale=root.find("world/model[@name='walking_distance_scale']")
        self.assertEqual(float(scale.findtext(".//visual[@name='goal_line']/pose").split()[0]),p.target_m)
        self.assertEqual(float(scale.findtext(".//visual[@name='goal_post']/pose").split()[0]),p.target_m)
        self.assertIsNotNone(scale.find(".//visual[@name='tick_10']"))
        self.assertFalse(scale.findall(".//collision"))
        with self.assertRaises(ValueError):
            get_profile("unvalidated")

    def test_long_profile_visual_course_and_native_advance(self):
        from walk_profile import get_profile
        p=get_profile("long")
        self.assertEqual((p.stride_m,p.target_m,p.cycles),(.08,1.,12))
        self.assertEqual(p.min_full_m,1.)
        self.assertAlmostEqual(world_cycle_advance((0.,0.,.359),(.085,0.,.359),p.min_cycle_m,p.max_cycle_m),.085)
        for x in (0.,.032,.059,.106):
            with self.assertRaises(RuntimeError):
                world_cycle_advance((0.,0.,.359),(x,0.,.359),p.min_cycle_m,p.max_cycle_m)
        helper=test_standing_source.StandingSourceTests()
        root=build_standing_world(helper.world(),helper.model(),pose_stream=True,walk_course=True,walk_profile=p.name)
        scale=root.find("world/model[@name='walking_distance_scale']")
        for name in ("goal_line","goal_post","tick_20"):
            self.assertEqual(float(scale.findtext(f".//visual[@name='{name}']/pose").split()[0]),1.)
        self.assertFalse(scale.findall(".//collision"))

    def test_twelve_cycle_gate_completes_only_at_limit(self):
        from walk_profile import get_profile
        gate=WalkGate(limit=get_profile("long").cycles)
        gate.set("READY","Ready")
        self.assertTrue(gate.run()[0])
        for cycle in range(1,13):
            done,stopped=gate.cycle_finished()
            self.assertEqual(done,cycle==12)
            self.assertFalse(stopped)
            self.assertEqual(gate.snapshot()["completed"],cycle)
        self.assertEqual(gate.snapshot()["state"],"HOLDING")
        self.assertFalse(gate.run()[0])
