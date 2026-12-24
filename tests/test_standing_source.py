"""Verify generated support topology, four actual foot collisions and pose guard."""
import sys
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/radscout_control/scripts"))
from build_fixture import JOINTS, parse_model_pose
from build_standing import build_standing_world, LEGS, RELEASE, WORLD, HEIGHT, resolve_contact_topics


class StandingSourceTests(unittest.TestCase):
    def world(self):
        return ET.parse(ROOT / "src/radscout_gazebo/worlds/baseline.sdf").getroot()

    def model(self):
        sdf = ET.Element("sdf", version="1.11")
        robot = ET.SubElement(sdf, "model", name="radscout")
        body = ET.SubElement(robot, "link", name="body_link")
        ET.SubElement(ET.SubElement(body, "inertial"), "mass").text = "5"
        for name in JOINTS:
            ET.SubElement(robot, "joint", name=name, type="revolute")
        for leg in LEGS:
            link = ET.SubElement(robot, "link", name=leg + "_shank_link")
            collision = ET.SubElement(link, "collision", name=leg + "_sphere")
            ET.SubElement(ET.SubElement(collision, "geometry"), "sphere")
        ET.SubElement(robot, "plugin", name="gz_ros2_control::GazeboSimROS2ControlPlugin")
        return sdf

    def test_support_is_detachable_not_permanent(self):
        world = build_standing_world(self.world(), self.model()).find("world")
        self.assertEqual(world.get("name"), WORLD)
        robot = world.find("model[@name='radscout']")
        self.assertEqual(len(robot.findall("joint")), 12)
        self.assertIsNone(robot.find("joint[@name='fixture_world_anchor']"))
        self.assertAlmostEqual(float(robot.findtext("pose").split()[2]), HEIGHT)
        support = world.find("model[@name='standing_support']")
        self.assertEqual(support.findtext("static"), "true")
        self.assertFalse(support.findall(".//collision"))
        plugin = support.find("plugin")
        self.assertEqual(plugin.findtext("child_model"), "radscout")
        self.assertEqual(plugin.findtext("child_link"), "body_link")
        self.assertEqual(plugin.findtext("detach_topic"), RELEASE)

    def test_teleop_world_has_home_but_no_course(self):
        world = build_standing_world(self.world(),self.model(),pose_stream=True,teleop=True).find("world")
        self.assertIsNone(world.find("model[@name='walking_distance_scale']"))
        home=world.find("model[@name='teleop_home']")
        self.assertIsNotNone(home)
        self.assertFalse(home.findall(".//collision"))
        body=world.find("model[@name='radscout']/link[@name='body_link']")
        self.assertIsNotNone(body.find("visual[@name='front_blue_face']"))
        with self.assertRaises(ValueError):
            build_standing_world(self.world(),self.model(),teleop=True)
        with self.assertRaises(ValueError):
            build_standing_world(self.world(),self.model(),pose_stream=True,walk_course=True,teleop=True)

    def test_contact_sensors_bind_to_each_actual_foot(self):
        world = build_standing_world(self.world(), self.model()).find("world")
        self.assertIsNotNone(world.find("plugin[@filename='gz-sim-contact-system']"))
        model = world.find("model[@name='radscout']")
        self.assertEqual(len(model.findall(".//sensor[@type='contact']")), 4)
        for leg in LEGS:
            link = model.find(f"link[@name='{leg}_shank_link']")
            sensor = link.find("sensor")
            self.assertEqual(sensor.findtext("contact/collision"), leg + "_sphere")
            self.assertEqual(sensor.get("name"), f"{leg}_foot_contact")

    def test_missing_foot_refuses_world_generation(self):
        converted = self.model()
        model = converted.find("model")
        model.remove(model.find("link[@name='fl_shank_link']"))
        with self.assertRaises(ValueError):
            build_standing_world(self.world(), converted)

    def test_pose_parser_rejects_wrong_world(self):
        report = ("Requesting state for world [radscout_standing]...\n"
                  "Model: [8]\n - Name: radscout\n - Pose [ XYZ (m) ] [ RPY (rad) ]:\n"
                  " [0.000000 0.000000 0.358000]\n [0.000000 0.000000 0.000000]\n")
        self.assertEqual(parse_model_pose(report, WORLD)[0], [0., 0., .358])
        with self.assertRaises(ValueError):
            parse_model_pose(report, "radscout_fixture")


    def test_harmonic_scoped_contact_topic_discovery(self):
        paths = [f"/world/{WORLD}/model/radscout/link/{leg}_shank_link/sensor/{leg}_foot_contact/contact"
                 for leg in LEGS]
        self.assertEqual(resolve_contact_topics("\n".join(paths)), dict(zip(LEGS, paths)))
        with self.assertRaises(ValueError):
            resolve_contact_topics("\n".join(paths[:-1]))
        with self.assertRaises(ValueError):
            resolve_contact_topics("\n".join(paths + [paths[0].replace("shank", "other")]))
