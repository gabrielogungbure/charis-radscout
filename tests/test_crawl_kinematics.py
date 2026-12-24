"""Offline kinematics, trajectory and measured-feedback regression tests."""
import json
import math
from pathlib import Path
import random
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/radscout_control/scripts"))
from leg_kinematics import JOINTS, LEGS, load_geometries
from crawl_gait import CYCLES, plan_crawl
from crawl_metrics import CrawlTracker


def model(knee_sign=-1):
    robot = ET.Element("robot", name="radscout")

    def joint(name, kind, parent, child, xyz, axis=None, bounds=None):
        j = ET.SubElement(robot, "joint", name=name, type=kind)
        ET.SubElement(j, "parent", link=parent)
        ET.SubElement(j, "child", link=child)
        ET.SubElement(j, "origin", xyz=xyz, rpy="0 0 0")
        if axis:
            ET.SubElement(j, "axis", xyz=axis)
            ET.SubElement(j, "limit", lower=str(bounds[0]), upper=str(bounds[1]), velocity="3")

    joint("body_fixed_joint", "fixed", "base_link", "body_link", "0 0 0")
    for leg in LEGS:
        x = .17 if leg.startswith("f") else -.17
        side = 1 if leg.endswith("l") else -1
        joint(f"{leg}_hip_roll_joint", "revolute", "body_link", f"{leg}_hip_link",
              f"{x} {side*.125} 0", "1 0 0", (-.55, .55))
        joint(f"{leg}_hip_pitch_joint", "revolute", f"{leg}_hip_link", f"{leg}_thigh_link",
              f"0 {side*.06} 0", "0 1 0", (-1., 1.2) if knee_sign < 0 else (-1.2, 1.0))
        joint(f"{leg}_knee_joint", "revolute", f"{leg}_thigh_link", f"{leg}_shank_link",
              "0 0 -.20", "0 1 0", (-2.2, -.05) if knee_sign < 0 else (.05, 2.2))
        joint(f"{leg}_foot_fixed_joint", "fixed", f"{leg}_shank_link", f"{leg}_foot_link", "0 0 -.20")
    return robot


class CrawlTests(unittest.TestCase):
    def setUp(self):
        self.g = load_geometries(model())
        self.nominal = json.loads((ROOT / "src/radscout_description/config/nominal_pose.json").read_text())["joint_positions"]

    def test_nominal_and_mirror(self):
        feet = {leg: g.forward([self.nominal[n] for n in g.names]) for leg, g in self.g.items()}
        self.assertAlmostEqual(feet["fl"][0], .17)
        self.assertAlmostEqual(feet["fl"][2], -.33137475, places=6)
        self.assertAlmostEqual(feet["fl"][1], -feet["fr"][1])
        self.assertAlmostEqual(feet["rl"][0], -feet["fl"][0])
        self.assertAlmostEqual(feet["fr"][2], feet["rl"][2])

    def test_inverse_roundtrip(self):
        rng = random.Random(420)
        for g in self.g.values():
            for _ in range(100):
                q = (rng.uniform(-.3, .3), rng.uniform(.2, .85), rng.uniform(-1.4, -.7))
                answer = g.inverse(g.forward(q))
                self.assertLess(math.dist(q, answer), 1e-9)

    def test_rearward_knee_preserves_feet_and_legacy_branch(self):
        legacy = load_geometries(model(knee_sign=1))
        for leg, g in self.g.items():
            q = tuple(self.nominal[n] for n in g.names)
            old = (q[0], -q[1], -q[2])
            self.assertEqual(g.knee_sign, -1)
            self.assertEqual(legacy[leg].knee_sign, 1)
            self.assertAlmostEqual(g.knee_centre(q)[0] - g.mount[0], -.20 * math.sin(.55))
            self.assertAlmostEqual(legacy[leg].knee_centre(old)[0] - g.mount[0], .20 * math.sin(.55))
            self.assertLess(math.dist(g.forward(q), legacy[leg].forward(old)), 1e-9)
            self.assertLess(math.dist(g.inverse(g.forward(q)), q), 1e-9)
            self.assertLess(math.dist(legacy[leg].inverse(g.forward(q)), old), 1e-9)

    def test_reject_ambiguous_branches(self):
        for lower, upper in ((-.5, .5), (0., 2.), (-2., 0.), (-4., -.1)):
            robot = model()
            limit = robot.find("joint[@name='fl_knee_joint']/limit")
            limit.set("lower", str(lower))
            limit.set("upper", str(upper))
            with self.assertRaises(ValueError):
                load_geometries(robot)

    def test_reject_invalid_targets(self):
        g = self.g["fl"]
        for target in [(math.nan, 0., -.3), (.9, .2, -.3), (.17, .125, .1), g.forward((.7, .55, -1.1))]:
            with self.subTest(target=target), self.assertRaises(ValueError):
                g.inverse(target)

    def test_reject_changed_axes(self):
        root = model()
        root.find("joint[@name='fl_hip_pitch_joint']/axis").set("xyz", "0 -1 0")
        with self.assertRaises(ValueError):
            load_geometries(root)

    def test_plan_properties(self):
        plan, metrics = plan_crawl(self.g, self.nominal)
        self.assertEqual(len(plan), 243)
        self.assertEqual(plan[0].positions, plan[-1].positions)
        self.assertEqual(plan[-1].time_s, 16.)
        self.assertLess(metrics["max_ik_residual_m"], 1e-8)
        self.assertLess(metrics["max_planned_joint_speed_rad_s"], 1.5)
        for point in plan:
            self.assertLessEqual(len(point.swing), 1)
            for i, leg in enumerate(LEGS):
                self.assertLess(math.dist(self.g[leg].forward(point.positions[i*3:i*3+3]), point.feet[leg]), 1e-8)
        for leg in LEGS:
            self.assertAlmostEqual(max(p.feet[leg][0] for p in plan) - min(p.feet[leg][0] for p in plan), .08)
            self.assertAlmostEqual(max(p.feet[leg][2] for p in plan) - plan[0].feet[leg][2], .04)

    def test_feedback_cycle_accounting(self):
        plan, _ = plan_crawl(self.g, self.nominal)
        tracker = CrawlTracker(self.g, self.nominal)
        # Interpolated ideal feedback at 20 Hz, including transition intervals.
        for start, end in zip(plan, plan[1:]):
            count = round((end.time_s - start.time_s)/.05)
            for i in range(count):
                u = i/count
                q = tuple(a+(b-a)*u for a,b in zip(start.positions,end.positions))
                tracker.record(start.time_s + (end.time_s-start.time_s)*u, JOINTS, q, q)
        tracker.record(plan[-1].time_s, JOINTS, plan[-1].positions, plan[-1].positions)
        report = tracker.summary(CYCLES)
        self.assertEqual(report["feedback_records"], 321)
        self.assertEqual(report["max_measured_joint_tracking_error_rad"], 0.)
        self.assertTrue(all(v["observed_lifts"] == CYCLES for v in report["feet"].values()))

    def test_feedback_failures(self):
        tracker = CrawlTracker(self.g, self.nominal)
        q = tuple(self.nominal[n] for n in JOINTS)
        with self.assertRaises(ValueError):
            tracker.summary(CYCLES)
        with self.assertRaises(ValueError):
            tracker.record(0., JOINTS, q, (q[0]+.2, *q[1:]))
        with self.assertRaises(ValueError):
            tracker.record(0., JOINTS[:-1], q, q)
