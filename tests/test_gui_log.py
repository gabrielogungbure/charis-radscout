"""Regression coverage for Gazebo colour codes and false-positive messages."""
import unittest

from scripts.check_gui_log import REQUIRED_PLUGINS, missing_gui_plugins


class GuiLogTests(unittest.TestCase):
    def test_colour_formatted_harmonic_log(self):
        lines = [
            f"[radscout_gazebo-1] \x1b[1;32m[GUI] \x1b[0m\x1b[1;32m[Msg] "
            f"\x1b[0m\x1b[1;32mLoaded plugin [\x1b[0m\x1b[1;32m{name}"
            f"\x1b[0m\x1b[1;32m] from path [\x1b[0m/lib/lib{name}.so]"
            for name in REQUIRED_PLUGINS
        ]
        self.assertEqual(missing_gui_plugins("\n".join(lines)), ())

    def test_plain_log(self):
        lines = [f"[GUI] [Msg] Loaded plugin [{name}] from path [/lib/lib{name}.so]"
                 for name in REQUIRED_PLUGINS]
        self.assertEqual(missing_gui_plugins("\n".join(lines)), ())

    def test_missing_plugin_and_attempt_not_success(self):
        lines = [f"[GUI] [Msg] Loaded plugin [{name}] from path [/lib/lib{name}.so]"
                 for name in REQUIRED_PLUGINS if name != "EntityTree"]
        lines.extend(("[GUI] [Dbg] Loading plugin [EntityTree]",
                      "[GUI] [Err] Failed to load plugin [EntityTree]"))
        self.assertEqual(missing_gui_plugins("\n".join(lines)), ("EntityTree",))

    def test_empty_log_is_not_a_pass(self):
        self.assertEqual(missing_gui_plugins(""), REQUIRED_PLUGINS)
