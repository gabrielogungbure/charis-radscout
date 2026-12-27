"""Prevent the parent panel option being overwritten by the child teleop launch."""
import ast
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]
class MissionLaunchTests(unittest.TestCase):
    def test_parent_resolves_panel_before_nested_launch_executes(self):
        tree=ast.parse((ROOT/"src/radscout_control/launch/mission.launch.py").read_text())
        configure=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=="configure")
        capture=next(n for n in configure.body if isinstance(n,ast.Assign) and
                     any(isinstance(t,ast.Name) and t.id=="show_panel" for t in n.targets))
        self.assertIn('LaunchConfiguration("panel").perform(context)',ast.unparse(capture).replace("'",'"'))
        branch=next(n for n in configure.body if isinstance(n,ast.If) and ast.unparse(n.test)=="show_panel")
        self.assertGreater(branch.lineno,capture.lineno)
        nodes=[n for n in ast.walk(branch) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=="Node"]
        self.assertEqual(len(nodes),1)
        self.assertFalse(any(k.arg=="condition" for k in nodes[0].keywords))
        self.assertIn("mission_panel.py",ast.unparse(nodes[0]))
        self.assertTrue(any(isinstance(n,ast.Call) and ast.unparse(n)=="actions.append(panel)" for n in ast.walk(branch)))
    def test_gui_acceptance_requires_visibility_marker(self):
        s=(ROOT/"scripts/check_mission.sh").read_text()
        self.assertIn("MISSION PANEL VISIBLE: read-only",s)
        self.assertIn('if [[ "$GUI" == true ]]; then',s)
if __name__=="__main__":unittest.main()
