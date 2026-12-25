"""Offline regression for command leases, frame transforms and arena preconditions."""
import math
import unittest
from test_crawl_kinematics import model
import test_quasistatic_step
from leg_kinematics import JOINTS, LEGS
from teleop_core import (DriveGate, Command, decode, encode, local_point, native_metrics,
                         linear_metrics, curved_metrics, can_start_cycle, MOTION_PROFILES, KEYS, held_direction)
from operator_core import SPEEDS, plan_for_speed
from quasistatic_step import plan_step, arc_endpoint, world_point
from walk_profile import get_profile, get_teleop_profile, ARC_PROFILES

class TeleopTests(unittest.TestCase):
    def setUp(self):
        self.now=0.
        self.g=DriveGate(lambda:self.now)
    def ready(self):
        self.g.supported()
        self.assertTrue(self.g.enable()[0])
        self.g.ready()
    def neutral(self):
        self.g.receive(encode(None,"normal"))
    def cmd(self,kind="forward",speed="normal"):
        return self.g.receive(encode(kind,speed))
    def begin(self):
        self.ready();self.neutral();self.cmd()
        self.assertEqual(self.g.next_cycle(),Command("forward","normal"))
    def held(self):
        self.g.finish_cycle()
        self.assertIsNone(self.g.next_cycle())
        self.assertEqual(self.g.snapshot()["state"],"HOLDING")
        self.g.held()

    def test_keyboard_arrow_aliases_match_wasd(self):
        for wasd, arrow, direction in (
            ("w", "Up", "forward"), ("a", "Left", "left"),
            ("s", "Down", "reverse"), ("d", "Right", "right"),
        ):
            with self.subTest(arrow=arrow):
                self.assertEqual(KEYS[wasd], direction)
                self.assertEqual(KEYS[arrow.lower()], direction)
                self.assertEqual(decode(encode(KEYS[arrow.lower()], "normal")),
                                 Command(direction, "normal"))
        self.assertNotIn("space", KEYS)

    def test_keyboard_aliases_release_independently(self):
        pressed = {"w": KEYS["w"], "up": KEYS["up"]}
        self.assertEqual(held_direction(pressed, set()), "forward")
        pressed.pop("w")
        self.assertEqual(held_direction(pressed, set()), "forward")
        pressed.pop("up")
        self.assertIsNone(held_direction(pressed, set()))

    def test_keyboard_conflicts_and_blocked_keys(self):
        pressed = {"up": KEYS["up"], "a": KEYS["a"]}
        self.assertEqual(held_direction(pressed, set()), "forward_left")
        self.assertEqual(held_direction(pressed, {"a"}), "forward")
        self.assertIsNone(held_direction(pressed, set(pressed)))
        self.assertEqual(held_direction({"up": KEYS["up"]}, set(), "right"), "forward_right")
        self.assertEqual(held_direction({"up": KEYS["up"]}, set(), "forward"), "forward")

    def test_four_chords_and_opposing_directions(self):
        for keys,motion in (("wa","forward_left"),("wd","forward_right"),
                            ("sa","reverse_left"),("sd","reverse_right")):
            self.assertEqual(held_direction({k:KEYS[k] for k in keys},set()),motion)
        for keys in (("up","left","down"),("w","a","right"),("w","s"),("a","d")):
            self.assertIsNone(held_direction({k:KEYS[k] for k in keys},set()))
        pressed={"up":KEYS["up"],"left":KEYS["left"]}
        self.assertEqual(held_direction(pressed,set()),"forward_left")
        pressed.pop("left")
        self.assertEqual(held_direction(pressed,set()),"forward")
        pressed.pop("up")
        self.assertIsNone(held_direction(pressed,set()))

    def test_chord_transition_only_at_verified_boundary(self):
        self.begin()
        self.cmd("forward_left")
        self.assertEqual(self.g.snapshot()["active"],"forward")
        self.assertEqual(self.g.snapshot()["requested"],"forward_left")
        self.g.finish_cycle()
        self.assertEqual(self.g.next_cycle(),Command("forward_left","normal"))
        self.cmd("forward")
        self.g.finish_cycle()
        self.assertEqual(self.g.next_cycle(),Command("forward","normal"))
        self.neutral();self.held()
        self.assertFalse(self.cmd("forward_right"))
        self.neutral();self.cmd("forward_right")
        self.assertEqual(self.g.next_cycle(),Command("forward_right","normal"))

    def test_turn_to_arc_and_stop_discards_chord(self):
        self.ready();self.neutral();self.cmd("left")
        self.assertEqual(self.g.next_cycle(),Command("left","normal"))
        self.cmd("reverse_left")
        self.g.finish_cycle()
        self.assertEqual(self.g.next_cycle(),Command("reverse_left","normal"))
        self.cmd("reverse")
        self.g.stop()
        self.assertIsNone(self.g.snapshot()["requested"])
        self.held()
        self.assertFalse(self.cmd("reverse"))

    def test_arc_axis_reversal_and_timeout_latch(self):
        self.begin();self.cmd("forward_left")
        self.g.finish_cycle();self.g.next_cycle()
        self.cmd("forward_right")
        self.assertEqual(self.g.snapshot()["state"],"STOP_PENDING")
        self.held()
        self.neutral();self.cmd("reverse_left")
        self.g.next_cycle()
        self.now=1.01;self.cmd("reverse")
        self.assertEqual(self.g.snapshot()["stop_reason"],"Command timeout")
        self.assertIsNone(self.g.snapshot()["requested"])
        self.held()

    def test_decode_roundtrip_and_bounds(self):
        for direction in MOTION_PROFILES:
            for speed in SPEEDS:
                self.assertEqual(decode(encode(direction,speed)),Command(direction,speed))
        self.assertIsNone(decode((0.,)*6))
        for values in ((.01,0,0,0,0,0),(.002,0,0,0,0,.010),
                       (0,.1,0,0,0,0),(0,0,0,0,0,float("nan")),
                       (0,0,0,0,0,.02),(0,0,0,0,1,0)):
            with self.assertRaises(ValueError):
                decode(values)
    def test_enable_and_neutral_interlock(self):
        self.cmd();self.assertIsNone(self.g.next_cycle())
        self.assertFalse(self.g.enable()[0])
        self.ready();self.assertFalse(self.cmd());self.assertIsNone(self.g.next_cycle())
        self.neutral();self.cmd()
        self.assertEqual(self.g.next_cycle(),Command("forward","normal"))
    def test_continuous_lease_and_stop(self):
        self.begin()
        self.now=.7;self.cmd();self.g.finish_cycle()
        self.assertEqual(self.g.next_cycle(),Command("forward","normal"))
        self.now=1.4;self.neutral()
        self.assertEqual(self.g.snapshot()["state"],"STOP_PENDING")
        self.cmd();self.held()
        self.assertFalse(self.cmd());self.assertIsNone(self.g.next_cycle())
        self.neutral();self.cmd("left")
        self.assertEqual(self.g.next_cycle(),Command("left","normal"))
    def test_timeout_latches_even_if_heartbeat_returns(self):
        self.begin();self.now=1.01
        self.cmd()
        self.assertEqual(self.g.snapshot()["stop_reason"],"Command timeout")
        self.held();self.assertFalse(self.cmd())
        self.neutral();self.cmd("reverse")
        self.assertEqual(self.g.next_cycle(),Command("reverse","normal"))
    def test_idle_expiry_rejects_stale_command(self):
        self.ready();self.neutral();self.cmd()
        self.now=2.;self.assertFalse(self.cmd());self.assertIsNone(self.g.next_cycle())
        self.assertFalse(self.cmd())
    def test_change_and_invalid_and_explicit_stop_latch(self):
        for operation in (lambda:self.cmd("left"),lambda:self.cmd(speed="fast"),
                          lambda:self.g.receive((float("nan"),0,0,0,0,0)),
                          lambda:self.g.stop("Operator stop")):
            self.g=DriveGate(lambda:self.now);self.begin();operation()
            self.assertEqual(self.g.snapshot()["state"],"STOP_PENDING")
            self.held();self.assertFalse(self.cmd())
    def test_arena_guard(self):
        self.begin();self.g.finish_cycle();self.assertIsNone(self.g.next_cycle(False))
        self.assertEqual(self.g.snapshot()["stop_reason"],"Arena boundary")
        self.assertTrue(can_start_cycle((1.,1.,.35)))
        self.assertFalse(can_start_cycle((1.8,0,.35)))
        self.assertFalse(can_start_cycle((math.nan,0,.35)))
    def test_native_forward_after_turn_and_reverse(self):
        p=get_profile("wide")
        for yaw in (0.,math.pi/2,math.pi-.01,-math.pi+.01):
            start=((.2,.3,.36),yaw)
            end=((.2+.064*math.cos(yaw),.3+.064*math.sin(yaw),.36),yaw)
            m=native_metrics(p,start,end)
            self.assertAlmostEqual(m["native_advance_m"],.064)
            with self.assertRaises(RuntimeError):
                native_metrics(p,start,(start[0],yaw))
            rev=((.2-.064*math.cos(yaw),.3-.064*math.sin(yaw),.36),yaw)
            self.assertAlmostEqual(native_metrics(get_profile("reverse"),start,rev)["native_advance_m"],.064)
        self.assertAlmostEqual(native_metrics(get_profile("left"),((0,0,.36),math.radians(175)),
            ((0,0,.36),math.radians(-175)))["native_turn_deg"],10.)
    def test_projected_measured_feet_and_heading(self):
        p=get_profile("wide")
        test=test_quasistatic_step.StepTests();test.setUp()
        q=test.nominal
        xyz=(1.,0.,.36); yaw=math.pi/2
        feet={l:(1.,.2,.028) for l in LEGS}
        endfeet={l:(1.,.264,.028) for l in LEGS}
        begin=(xyz,(0,0,yaw),feet,None,q)
        end=((1.,.064,.36),(0,0,yaw),endfeet,None,q)
        self.assertAlmostEqual(linear_metrics(p,begin,end,q)["body_advance_m"],.064)
        with self.assertRaises(RuntimeError):
            linear_metrics(p,begin,((1.064,0,.36),(0,0,yaw),endfeet,None,q),q)
    def test_arc_motion_and_feet_at_arbitrary_heading(self):
        t=test_quasistatic_step.StepTests();t.setUp()
        for motion,p in ARC_PROFILES.items():
            stages=plan_step(t.g,t.m,t.nominal,p.direction*p.stride_m,p.turn_rad)
            x,y=arc_endpoint(p.direction*p.stride_m,p.turn_rad)
            for yaw in (0.,math.pi/2,math.pi-.04,-math.pi+.04):
                origin=(.2,-.1,.359375)
                finish=world_point((x,y,0.),origin,(0.,0.,yaw))
                heading=math.atan2(math.sin(yaw+p.turn_rad),math.cos(yaw+p.turn_rad))
                m=native_metrics(p,(origin,yaw),(finish,heading))
                self.assertAlmostEqual(m["native_advance_m"],abs(x))
                self.assertAlmostEqual(m["native_turn_deg"],math.degrees(p.turn_rad))
                feet={leg:world_point(t.g[leg].forward([t.nominal[n] for n in t.g[leg].names]),origin,(0.,0.,yaw)) for leg in LEGS}
                endfeet={leg:world_point(t.g[leg].forward([t.nominal[n] for n in t.g[leg].names]),finish,(0.,0.,heading)) for leg in LEGS}
                begin=(origin,(0.,0.,yaw),feet,None,t.nominal)
                end=(finish,(0.,0.,heading),endfeet,None,t.nominal)
                self.assertAlmostEqual(curved_metrics(p,begin,end,t.nominal)["body_turn_rad"],p.turn_rad)
                for wrong in ((origin,heading),(finish,yaw),(finish,yaw-p.turn_rad)):
                    with self.assertRaises(RuntimeError):
                        native_metrics(p,(origin,yaw),wrong)
                stuck=dict(endfeet);stuck["fl"]=feet["fl"]
                with self.assertRaises(RuntimeError):
                    curved_metrics(p,begin,(finish,(0.,0.,heading),stuck,None,t.nominal),t.nominal)

    def test_all_discrete_plans_preserve_bounds(self):
        t=test_quasistatic_step.StepTests();t.setUp()
        for direction,name in MOTION_PROFILES.items():
            p=get_teleop_profile(name)
            base=plan_step(t.g,t.m,t.nominal,step_m=p.direction*p.stride_m,turn_rad=p.turn_rad)
            for speed in SPEEDS:
                stages,info=plan_for_speed(base,t.nominal,speed)
                self.assertEqual(len(stages),13)
                self.assertLessEqual(info["peak_joint_rad_s"],1.2)
                self.assertLess(math.dist(stages[-1].points[-1][1],tuple(t.nominal[j] for j in JOINTS)),1e-8)
