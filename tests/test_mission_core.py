"""Pure FSM regression using independently constructed verified boundary telemetry."""
import unittest
import ast
from pathlib import Path
import test_quasistatic_step as _fixtures
from mission_core import Mission, boundary, DWELL_S
from navigation_core import Mapper, BLOCKED_GOAL, SAFE_GOAL
from survey_core import field_index

def standing(cycle=0,x=0.,stamp=10000000000,neutral=True,grid=None):
    xyz=[x,0.,.359]
    n=Mapper().record(0,stamp,xyz,0,xyz,0)
    n["cycle"]=cycle
    if grid is not None:n["grid"]=grid
    return {"state":"READY" if cycle==0 else "STOPPED","cycles":cycle,"neutral":neutral,
            "executing_cycle":None,"xyz":xyz,"native":{"xyz":xyz},
            "pose_stamp_ns":stamp,"navigation":n,
            "survey":{"latest":{"cycle":cycle,"synthetic_index":field_index(x,0)}}}
def running(data,next_cycle):
    return {**data,"state":"RUNNING","executing_cycle":next_cycle}

class MissionTests(unittest.TestCase):
    def test_ros_node_reserved_public_properties_not_assigned(self):
        root=Path(__file__).resolve().parents[1]
        reserved={"clients","services","publishers","subscriptions","timers","guards","context","executor","default_callback_group"}
        for name in ("src/radscout_control/scripts/mission_supervisor.py","src/radscout_control/scripts/mission_panel.py","scripts/drive_mission_test.py"):
            for node in ast.walk(ast.parse((root/name).read_text())):
                if isinstance(node,ast.Attribute) and isinstance(node.ctx,ast.Store) and isinstance(node.value,ast.Name) and node.value.id=="self":
                    self.assertNotIn(node.attr,reserved,name)
    def test_start_only_after_explicit_lease(self):
        f=Mission();d=standing()
        self.assertEqual(f.tick(d,0,True,True),(None,False))
        self.assertFalse(f.start(d,False)[0])
        self.assertTrue(f.start({"state":"SUPPORTED","cycles":0},True)[0])
        self.assertEqual(f.tick({"state":"SUPPORTED"},0,True,True),(None,True))
        self.assertEqual(f.tick({"state":"SUPPORTED"},.1,True,True),(None,False))
        self.assertEqual(f.tick(d,.2,True,True),(None,False))
        self.assertEqual(f.state,"OUTBOUND")
    def test_blocked_goal_and_unobserved_map(self):
        f=Mission();d=standing()
        self.assertTrue(f.start(d,True,BLOCKED_GOAL)[0])
        self.assertEqual(f.tick(d,0,True,True),(None,False))
        self.assertEqual(f.state,"BLOCKED")
        self.assertIn("Obstacle",f.detail)
        q=Mission();u=standing(grid=[-1]*10000)
        self.assertTrue(q.start(u,True)[0])
        self.assertEqual(q.tick(u,0,True,True),(None,False))
        self.assertEqual(q.state,"BLOCKED")
    def test_exact_one_cycle_neutral_and_verified_stop(self):
        f=Mission();d=standing()
        f.start(d,True)
        self.assertEqual(f.tick(d,0,True,True),("forward",False))
        self.assertEqual(f.tick(running(d,1),.1,True,True),(None,False))
        self.assertEqual(f.tick(running(d,1),5,True,True),(None,False))
        n=standing(1,.086,20000000000)
        self.assertEqual(f.tick(n,20,True,True),(None,False))
        self.assertEqual(f.tick(n,20.1,True,True),("forward",False))
        self.assertEqual([e["event"] for e in f.events].count("cycle_verified"),1)
    def test_pause_resume_and_abort_do_not_restart(self):
        f=Mission();d=standing();f.start(d,True)
        f.tick(d,0,True,True);r=running(d,1);f.tick(r,.1,True,True)
        self.assertTrue(f.halt("PAUSING","pause",r,.2)[0])
        self.assertEqual(f.tick(r,1,True,True),(None,False))
        n=standing(1,.086,20000000000)
        f.tick(n,20,True,True);f.tick(n,21,True,True)
        self.assertEqual(f.state,"PAUSED")
        self.assertEqual(f.tick(n,22,True,True),(None,False))
        self.assertTrue(f.resume(n,True)[0])
        self.assertEqual(f.tick(n,23,True,True),("forward",False))
        r=running(n,2);f.tick(r,23.1,True,True);f.halt("ABORTING","abort",r,23.2)
        n2=standing(2,.172,30000000000)
        f.tick(n2,40,True,True);f.tick(n2,41,True,True)
        self.assertEqual(f.state,"ABORTED")
        self.assertEqual(f.tick(n2,42,True,True),(None,False))
        self.assertTrue(f.return_home(n2,True)[0])
        self.assertEqual(f.tick(n2,43,True,True),("reverse",False))
    def test_dwell_then_return_requires_sim_time_and_home(self):
        f=Mission();d=standing();f.start(d,True)
        n=standing(3,.259,20000000000)
        self.assertEqual(f.tick(n,30,True,True),(None,False))
        self.assertEqual(f.state,"DWELL")
        f.tick(n,31,True,True)
        self.assertEqual(f.state,"DWELL")
        f.tick(n,999,True,True)
        self.assertEqual(f.state,"DWELL")  # wall time is not dwell time
        n["pose_stamp_ns"]+=int(DWELL_S*1e9)
        f.tick(n,1000,True,True)
        self.assertEqual(f.state,"RETURN")
        self.assertEqual(f.tick(n,1001,True,True),("reverse",False))
        self.assertTrue(any(e["event"]=="dwell_verified" for e in f.events))
    def test_lost_heartbeat_and_telemetry_neutral(self):
        for lease,telem in ((False,True),(True,False)):
            f=Mission();d=standing();f.start(d,True)
            f.tick(d,0,True,True);r=running(d,1);f.tick(r,.1,True,True)
            self.assertEqual(f.tick(r,1,lease,telem),(None,False))
            self.assertEqual(f.state,"ABORTING")
            n=standing(1,.086,20000000000)
            f.tick(n,20,True,True);f.tick(n,21,True,True)
            self.assertEqual(f.state,"ABORTED")
            self.assertEqual(f.tick(n,22,True,True),(None,False))
    def test_no_stale_or_mismatched_endpoint_admission(self):
        d=standing()
        for bad in ({**d,"pose_stale":True},{**d,"pose_stamp_ns":0},{**d,"cycles":1},
                    {**d,"xyz":[.2,0,.359]},{**d,"survey":{"latest":{"cycle":4}}}):
            self.assertIsNone(boundary(bad))
            self.assertFalse(Mission().start(bad,True)[0])
    def test_dwell_posture_and_unexpected_cycle_failed(self):
        f=Mission();d=standing();f.start(d,True);n=standing(3,.259,20000000000)
        f.tick(n,0,True,True);f.tick(n,.1,True,True)
        f.tick({**n,"xyz":[.3,0,.359]},.2,True,True)
        self.assertEqual(f.state,"FAILED")
        q=Mission();q.start(d,True);q.tick(d,0,True,True)
        q.tick(standing(2,.172,20000000000),10,True,True)
        self.assertEqual(q.state,"FAILED")
if __name__=="__main__":unittest.main()
