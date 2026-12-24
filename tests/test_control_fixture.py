"""Offline fixture generation, topology and configuration regression checks."""
import importlib.util
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "src/radscout_control"
SPEC = importlib.util.spec_from_file_location("fixture_builder", PKG / "scripts/build_fixture.py")
builder = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(builder)
NOMINAL = json.loads((ROOT / "src/radscout_description/config/nominal_pose.json").read_text())["joint_positions"]


class FixtureSourceTests(unittest.TestCase):
    def robot(self):
        robot = ET.Element("robot", name="radscout")
        for name in builder.JOINTS:
            joint = ET.SubElement(robot, "joint", name=name, type="revolute")
            bounds = ("-.55", ".55") if "roll" in name else ("-1.0", "1.2") if "pitch" in name else ("-2.2", "-.05")
            ET.SubElement(joint, "limit", lower=bounds[0], upper=bounds[1])
        return robot

    def model(self):
        sdf = ET.Element("sdf", version="1.11")
        model = ET.SubElement(sdf, "model", name="radscout")
        body = ET.SubElement(model, "link", name="body_link")
        ET.SubElement(ET.SubElement(body, "inertial"), "mass").text = "5.0"
        for name in builder.JOINTS:
            ET.SubElement(model, "joint", name=name, type="revolute")
        ET.SubElement(model, "plugin", name="gz_ros2_control::GazeboSimROS2ControlPlugin")
        return sdf

    def baseline(self):
        return ET.parse(ROOT / "src/radscout_gazebo/worlds/baseline.sdf").getroot()

    def test_control_interfaces_and_initial_pose(self):
        robot = builder.build_control_urdf(self.robot(), NOMINAL, PKG / "config/fixture_controllers.yaml")
        system = robot.find("ros2_control")
        self.assertEqual(system.findtext("hardware/plugin"), "gz_ros2_control/GazeboSimSystem")
        self.assertEqual([j.get("name") for j in system.findall("joint")], list(builder.JOINTS))
        for j in system.findall("joint"):
            self.assertEqual(j.find("command_interface").get("name"), "position")
            self.assertEqual({i.get("name") for i in j.findall("state_interface")}, {"position", "velocity"})
            self.assertEqual(float(j.findtext("state_interface[@name='position']/param")), NOMINAL[j.get("name")])
        self.assertEqual(robot.findtext("gazebo/plugin/hold_joints"), "true")

    def test_bad_initial_pose_fails(self):
        invalid = dict(NOMINAL)
        invalid[builder.JOINTS[0]] = 10
        with self.assertRaises(ValueError):
            builder.build_control_urdf(self.robot(), invalid, "controller.yaml")

    def test_anchor_and_original_geometry_preservation(self):
        world = builder.build_fixture_world(self.baseline(), self.model()).find("world")
        self.assertEqual(world.get("name"), builder.WORLD)
        model = world.find("model[@name='radscout']")
        joint = model.find("joint[@name='fixture_world_anchor']")
        self.assertEqual(joint.get("type"), "fixed")
        self.assertEqual(joint.findtext("parent"), "world")
        self.assertEqual(joint.findtext("child"), "body_link")
        self.assertAlmostEqual(float(model.findtext("pose").split()[2]), .60)
        self.assertEqual(len(model.findall("joint[@type='revolute']")), 12)
        self.assertIsNotNone(world.find("model[@name='ground']"))

    def test_missing_plugin_refuses_running_fixture(self):
        source = self.model()
        source.find("model").remove(source.find("model/plugin"))
        with self.assertRaises(ValueError):
            builder.build_fixture_world(self.baseline(), source)

    def test_joint_configuration_order(self):
        yaml_text = (PKG / "config/fixture_controllers.yaml").read_text()
        names = [line.strip()[2:] for line in yaml_text.splitlines()
                 if line.strip().startswith("- ") and line.strip().endswith("_joint")]
        self.assertEqual(names, list(builder.JOINTS))
        self.assertIn("joint_trajectory_controller/JointTrajectoryController", yaml_text)


    def test_harmonic_pose_format_and_anchor(self):
        message = ("Requesting state for world [radscout_fixture]...\n"
                   "Model: [8]\n  - Name: radscout\n"
                   "  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n"
                   "    [0.000000 0.000000 0.600000]\n"
                   "    [0.000000 -0.000000 0.000000]\n")
        self.assertEqual(builder.parse_fixture_pose(message)[0], [0., 0., .6])
        pipes = message.replace("0.000000 0.000000 0.600000", "0.000000 | 0.000000 | 0.600000")
        self.assertEqual(builder.parse_fixture_pose(pipes)[0], [0., 0., .6])
        for bad in [message.replace("0.600000", "0.400000"),
                    message.replace("0.600000", "nan"),
                    message.replace("radscout_fixture", "other_world"),
                    message.replace("- Name: radscout", "- Name: other_robot")]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                builder.parse_fixture_pose(bad)
