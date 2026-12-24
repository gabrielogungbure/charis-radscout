"""Deterministic regressions for local startup guard and owned process shutdown."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "src/radscout_control/scripts"
sys.path.insert(0, str(SCRIPTS))
from session_guard import acquire, conflicts, _LOCKS
from hardware_ready import readiness, JOINTS


class StartupTests(unittest.TestCase):
    def fake_proc(self, root, pid, cmd, env):
        path = root / str(pid)
        path.mkdir()
        (path / "cmdline").write_bytes(b"\0".join(x.encode() for x in cmd))
        (path / "environ").write_bytes(b"\0".join(f"{k}={v}".encode() for k,v in env.items()))

    def test_stale_servers_detected_without_global_kill(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            self.fake_proc(root, 22284, ["gz sim server"], {"GZ_PARTITION":"radscout_standing"})
            self.fake_proc(root, 25437, ["gz sim server"], {"ROS_DOMAIN_ID":"78"})
            self.fake_proc(root, 25628, ["gz sim server"], {"GZ_PARTITION":"unrelated"})
            self.fake_proc(root, 25629, ["robot_state_publisher"], {"ROS_DOMAIN_ID":"78"})
            self.fake_proc(root, 25630, [], {"ROS_DOMAIN_ID":"78"})
            self.fake_proc(root, 25631, ["gz sim server"], {"GZ_PARTITION":"radscout_fixture","ROS_DOMAIN_ID":"77"})
            self.assertEqual([pid for pid,_ in conflicts(root,"78","radscout_standing",os.getuid())],
                             [22284,25437,25629])
            self.assertEqual([pid for pid,_ in conflicts(root,"77","radscout_fixture",os.getuid())], [25631])

    def test_guard_blocks_stale_and_releases_failed_lock(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d); proc = root/"proc"; proc.mkdir()
            self.fake_proc(proc,22284,["gz sim server"],{"GZ_PARTITION":"radscout_standing"})
            with self.assertRaisesRegex(RuntimeError, "PID 22284"):
                acquire("78","radscout_standing",proc=proc,lock_root=root)
            # Failure closes its lock; a new launch may pass after cleanup.
            (proc/"22284"/"cmdline").write_bytes(b"")
            fd = acquire("78","radscout_standing",proc=proc,lock_root=root)
            try:
                with self.assertRaisesRegex(RuntimeError,"another launch owns"):
                    acquire("78","radscout_standing",proc=proc,lock_root=root)
                other = acquire("77","radscout_fixture",proc=proc,lock_root=root)
                _LOCKS.remove(other); os.close(other)
            finally:
                _LOCKS.remove(fd); os.close(fd)

    def response(self):
        def item(name):
            return SimpleNamespace(name=name,is_available=True,is_claimed=False)
        return SimpleNamespace(command_interfaces=[item(j+"/position") for j in JOINTS],
            state_interfaces=[item(j+"/"+kind) for j in JOINTS for kind in ("position","velocity")])

    def test_hardware_readiness_requires_all_interfaces_unclaimed(self):
        r = self.response()
        self.assertTrue(readiness(r)[0])
        r.command_interfaces[0].is_available = False
        self.assertFalse(readiness(r)[0])
        r = self.response(); r.state_interfaces.pop()
        self.assertFalse(readiness(r)[0])
        r = self.response(); r.command_interfaces[0].is_claimed=True
        self.assertIn("preclaimed",readiness(r)[1])
        self.assertFalse(readiness(r)[0])
        r = self.response(); r.command_interfaces[0].name="wrong_joint/position"
        self.assertFalse(readiness(r)[0])

    @unittest.skipUnless(sys.platform.startswith("linux"),"Linux process groups")
    def test_managed_shutdown_of_owned_group(self):
        with tempfile.TemporaryDirectory() as d:
            ready = Path(d)/"pids"
            program = ("import os,signal,time,sys,pathlib; "
                       "signal.signal(signal.SIGINT,signal.SIG_IGN); "
                       "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                       "pid=os.fork(); "
                       "pathlib.Path(sys.argv[1]).write_text(f'{os.getpid()} {pid}') if pid else None; "
                       "time.sleep(60)")
            wrapper = subprocess.Popen([sys.executable,str(SCRIPTS/"managed_gazebo.py"),
                                         sys.executable,"-c",program,str(ready)])
            pids=[]
            try:
                end=time.monotonic()+5
                while not ready.exists() and time.monotonic()<end:
                    time.sleep(.05)
                self.assertTrue(ready.exists())
                pids=list(map(int,ready.read_text().split()))
                self.assertEqual(len(pids),2)
                wrapper.send_signal(signal.SIGTERM)
                self.assertEqual(wrapper.wait(timeout=7),0)
                for pid in pids:
                    try:
                        state=Path(f"/proc/{pid}/stat").read_text().rsplit(")",1)[1].split()[0]
                        self.assertEqual(state,"Z",f"PID {pid} still running")
                    except FileNotFoundError:
                        pass
            finally:
                if wrapper.poll() is None:
                    wrapper.kill();wrapper.wait()
                for pid in pids:
                    try: os.kill(pid,signal.SIGKILL)
                    except ProcessLookupError: pass


if __name__ == "__main__":
    unittest.main()
