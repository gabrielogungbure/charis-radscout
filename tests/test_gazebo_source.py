"""Source-level baseline world and package checks, independent of ROS."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "src/radscout_gazebo"


class GazeboSourceTests(unittest.TestCase):
    def test_minimal_world(self):
        root = ET.parse(PKG / "worlds/baseline.sdf").getroot()
        self.assertEqual(root.tag, "sdf")
        world = root.find("world")
        self.assertEqual(world.get("name"), "radscout_baseline")
        self.assertEqual(world.findtext("gravity"), "0 0 -9.81")
        self.assertEqual(world.findtext("model[@name='ground']/static"), "true")
        self.assertIsNotNone(world.find("model/link/collision/geometry/box"))
        self.assertEqual({p.get("name") for p in world.findall("plugin")}, {
            "gz::sim::systems::Physics", "gz::sim::systems::UserCommands",
            "gz::sim::systems::SceneBroadcaster",
        })
        self.assertFalse(world.findall(".//include"), "No external model downloads")
        self.assertFalse(world.findall(".//sensor"), "No rendering sensors in import gate")

    def test_gui_defined_independently_of_local_preferences(self):
        world = ET.parse(PKG / "worlds/baseline.sdf").getroot().find("world")
        gui = world.find("gui")
        self.assertIsNotNone(gui)
        plugins = {p.get("filename"): p for p in gui.findall("plugin")}
        self.assertEqual(set(plugins), {
            "MinimalScene", "GzSceneManager", "InteractiveViewControl", "EntityTree",
        })
        self.assertEqual(plugins["MinimalScene"].findtext("engine"), "ogre2")
        self.assertEqual(len(plugins["MinimalScene"].findtext("camera_pose").split()), 6)
        self.assertNotIn("WorldControl", plugins, "No motion controls during import gate")

    def test_package_and_resources(self):
        package = ET.parse(PKG / "package.xml").getroot()
        self.assertEqual(package.findtext("name"), "radscout_gazebo")
        self.assertEqual(package.findtext("license"), "MIT")
        self.assertTrue({"radscout_description", "ros_gz_sim", "xacro"} <=
                        {p.text for p in package.findall("exec_depend")})
        for relative in ("worlds/baseline.sdf", "launch/baseline.launch.py", "scripts/spawn_paused.py"):
            with self.subTest(relative=relative):
                self.assertTrue((PKG / relative).is_file())
