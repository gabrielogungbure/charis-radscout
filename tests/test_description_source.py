"""ROS-independent checks for the first description package's source files."""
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
        self.assertTrue({"xacro", "robot_state_publisher", "rviz2", "launch_ros"} <= declared)

    def test_xacro_source_is_well_formed(self):
        robot = ET.parse(PACKAGE / "urdf/radscout.urdf.xacro").getroot()
        self.assertEqual(robot.tag, "robot")
        self.assertEqual(robot.get("name"), "radscout")
        self.assertIsNotNone(robot.find("link[@name='base_link']"))
        self.assertIsNotNone(robot.find("link[@name='body_link']/inertial"))
        self.assertIsNotNone(robot.find("joint[@name='body_fixed_joint']"))

    def test_install_resources_exist(self):
        for name in (
            "urdf/radscout.urdf.xacro",
            "launch/display.launch.py",
            "rviz/description.rviz",
        ):
            with self.subTest(resource=name):
                self.assertTrue((PACKAGE / name).is_file())


if __name__ == "__main__":
    unittest.main()
