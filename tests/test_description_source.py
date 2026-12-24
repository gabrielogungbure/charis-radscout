"""ROS-independent checks for the quadruped description package's source files."""
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src/radscout_description"


class DescriptionSourceTests(unittest.TestCase):
    def test_manifest_and_build_type(self):
        package = ET.parse(PACKAGE / "package.xml").getroot()
        self.assertEqual(package.findtext("name"), "radscout_description")
        self.assertEqual(package.findtext("license"), "MIT")
        self.assertEqual(package.findtext("export/build_type"), "ament_cmake")
        declared = {item.text for item in package.findall("exec_depend")}
        self.assertTrue({"xacro", "robot_state_publisher", "rviz2", "launch_ros", "joint_state_publisher_gui"} <= declared)

    def test_xacro_source_is_well_formed(self):
        robot = ET.parse(PACKAGE / "urdf/radscout.urdf.xacro").getroot()
        self.assertEqual(robot.tag, "robot")
        self.assertEqual(robot.get("name"), "radscout")
        self.assertIsNotNone(robot.find("link[@name='base_link']"))
        self.assertIsNotNone(robot.find("link[@name='body_link']/inertial"))
        self.assertIsNotNone(robot.find("joint[@name='body_fixed_joint']"))
        ns = {"xacro": "http://www.ros.org/wiki/xacro"}
        leg_calls = robot.findall("xacro:radscout_leg", ns)
        self.assertEqual(len(leg_calls), 4)
        self.assertEqual({call.get("prefix") for call in leg_calls}, {"fl", "fr", "rl", "rr"})
        macro = ET.parse(PACKAGE / "urdf/leg.xacro").getroot()
        self.assertIsNotNone(macro.find("xacro:macro[@name='radscout_leg']", ns))

    def test_install_resources_exist(self):
        for name in (
            "urdf/radscout.urdf.xacro",
            "urdf/leg.xacro",
            "launch/display.launch.py",
            "rviz/description.rviz",
            "config/nominal_pose.json",
        ):
            with self.subTest(resource=name):
                self.assertTrue((PACKAGE / name).is_file())


    def test_nominal_pose_defines_twelve_joints(self):
        pose = json.loads((PACKAGE / "config/nominal_pose.json").read_text())
        self.assertEqual(pose["units"], "rad")
        positions = pose["joint_positions"]
        expected = {f"{leg}_{joint}_joint" for leg in ("fl", "fr", "rl", "rr")
                    for joint in ("hip_roll", "hip_pitch", "knee")}
        self.assertEqual(set(positions), expected)
        for leg in ("fl", "fr", "rl", "rr"):
            self.assertAlmostEqual(positions[f"{leg}_hip_pitch_joint"], .55)
            self.assertAlmostEqual(positions[f"{leg}_knee_joint"], -1.10)
        macro = ET.parse(PACKAGE / "urdf/leg.xacro").getroot().find(
            "{http://www.ros.org/wiki/xacro}macro[@name='radscout_leg']")
        for suffix, low, high in (("hip_pitch", -1., 1.2), ("knee", -2.2, -.05)):
            joint = macro.find(f"joint[@name='${{prefix}}_{suffix}_joint']")
            self.assertEqual(joint.find("axis").get("xyz"), "0 1 0")
            self.assertEqual(float(joint.find("limit").get("lower")), low)
            self.assertEqual(float(joint.find("limit").get("upper")), high)
        for left, right in (("fl", "fr"), ("rl", "rr")):
            self.assertEqual(positions[f"{left}_hip_roll_joint"], -positions[f"{right}_hip_roll_joint"])
            for joint in ("hip_pitch", "knee"):
                self.assertEqual(positions[f"{left}_{joint}_joint"], positions[f"{right}_{joint}_joint"])


if __name__ == "__main__":
    unittest.main()
