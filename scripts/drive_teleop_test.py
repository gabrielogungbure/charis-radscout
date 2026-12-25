#!/usr/bin/env python3
"""Headless ROS publisher test: continuous motion, timeout, resume and relative heading."""
import json
import math
import sys
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from teleop_core import encode

class Driver(Node):
    def __init__(self):
        super().__init__("radscout_teleop_acceptance")
        self.data={}
        self.pub=self.create_publisher(Twist,"/cmd_vel",1)
        self.sub=self.create_subscription(String,"/radscout/teleop/telemetry",self.on_data,10)
        self.enable=self.create_client(Trigger,"/radscout/teleop/enable")
        self.stop=self.create_client(Trigger,"/radscout/teleop/stop")
    def on_data(self,msg):self.data=json.loads(msg.data)
    def send(self,motion=None,speed="normal"):
        v=encode(motion,speed);m=Twist();m.linear.x=v[0];m.angular.z=v[5];self.pub.publish(m)
    def await_state(self,predicate,timeout=150,motion=None,publish=True,speed="normal"):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if publish:self.send(motion,speed)
            rclpy.spin_once(self,timeout_sec=.10)
            if self.data.get("state")=="FAILED":
                raise RuntimeError(self.data)
            if predicate(self.data):return self.data
            time.sleep(.05)
        raise RuntimeError(f"Timeout: {self.data}")
    def call(self,client):
        if not client.wait_for_service(timeout_sec=30):raise RuntimeError("Service absent")
        future=client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self,future,timeout_sec=10)
        if not future.done() or not future.result().success:raise RuntimeError("Service failed")
    def neutral(self):
        self.await_state(lambda d:d.get("state") in ("READY","STOPPED") and d.get("neutral"),timeout=15)
    def drive(self,motion,speed="normal"):
        self.await_state(lambda d:d.get("state")=="RUNNING" and d.get("active")==motion and d.get("executing_cycle") is not None,motion=motion,speed=speed)
    def stopped(self,n,publish=True):
        return self.await_state(lambda d:d.get("state")=="STOPPED" and d.get("cycles")==n,publish=publish)

def main():
    out=Path(sys.argv[1])
    gait=sys.argv[2] if len(sys.argv)>2 else "compact"
    rclpy.init()
    d=Driver()
    try:
        d.await_state(lambda s:s.get("state")=="SUPPORTED",timeout=150)
        d.call(d.enable)
        d.await_state(lambda s:s.get("state")=="READY")
        arming=[json.loads(x) for x in (out/"arming.jsonl").read_text().splitlines()]
        requests=[row for row in arming if row["event"]=="detach_request"]
        settled=[row for row in arming if row["event"]=="settled"]
        assert 1<=len(requests)<=5 and len(settled)==1
        assert settled[0]["release_observed"] and .34<=settled[0]["xyz"][2]<=.38
        assert max(map(abs,settled[0]["rpy"]))<=.05 and settled[0]["joint_error_rad"]<=.08
        print("PASS: measured detach transition and settled nominal pose before drive.",flush=True)
        d.neutral()
        # Hold forward past the first cycle and into a second. Then simulate
        # genuine publisher loss by ceasing all nonzero AND neutral traffic.
        d.drive("forward")
        d.await_state(lambda s:s.get("state")=="RUNNING" and s.get("cycles")==1 and s.get("executing_cycle")==2,motion="forward")
        # The next cycle is already admitted in the same runtime loop.
        d.stopped(2,publish=False)
        assert d.data["stop_reason"]=="Command timeout",d.data
        print("PASS: uninterrupted two-cycle walk and watchdog stop.",flush=True)
        # A resumed stale nonzero command must not initiate gait before neutral.
        deadline=time.monotonic()+2.
        while time.monotonic()<deadline:
            d.send("forward");rclpy.spin_once(d,timeout_sec=.1);time.sleep(.05)
            assert d.data.get("cycles")==2 and d.data.get("state")=="STOPPED",d.data
        d.neutral();d.drive("left")
        # Explicit stop service while turning; no new cycle after request.
        d.call(d.stop)
        d.stopped(3,publish=False)
        assert d.data["stop_reason"]=="Operator stop",d.data
        d.neutral();d.drive("forward","fast");d.stopped(4)
        d.neutral();d.drive("reverse");d.stopped(5)
        d.neutral();d.drive("right");d.stopped(6)
        # A continuous chord runs two measured arc cycles, then dropping just
        # the yaw axis transitions to straight walking at the next boundary.
        d.neutral();d.drive("forward_left")
        d.await_state(lambda s:s.get("state")=="RUNNING" and s.get("cycles")==7 and
                      s.get("executing_cycle")==8 and s.get("active")=="forward_left",
                      motion="forward_left")
        d.await_state(lambda s:s.get("state")=="RUNNING" and s.get("cycles")==8 and
                      s.get("executing_cycle")==9 and s.get("active")=="forward",
                      motion="forward")
        d.stopped(9)
        for n,motion in ((10,"forward_right"),(11,"reverse_left"),(12,"reverse_right")):
            d.neutral();d.drive(motion);d.stopped(n)
        # Verify persisted native world measurements, including a forward cycle
        # after a nonzero heading, instead of accepting telemetry alone.
        rows=[json.loads(x) for x in (out/"cycles.jsonl").read_text().splitlines()]
        events=[json.loads(x) for x in (out/"events.jsonl").read_text().splitlines()]
        assert [r["command"] for r in rows]==["forward","forward","left","forward","reverse","right",
              "forward_left","forward_left","forward","forward_right","reverse_left","reverse_right"]
        if gait=="adaptive":
            assert all(r["adaptive_feedback_updates"]>=3 and r["adaptive_min_planned_margin_m"]>=.025
                       and r["adaptive_max_joint_speed_rad_s"]<=1.2
                       and r["adaptive_final_trim_rad"]==[0.,0.] for r in rows)
            assert all(len(st["action_imu_samples"])>=1 and len(st["imu_after_rad"])==2
                       for r in rows for st in r["stages"])
            q=rows[0]["qualification_result"]
            assert q["initial_tilt_rad"]>=.022 and q["recovered_tilt_rad"]<=.018 and q["reduction_percent"]>=45.
            assert sum("qualification_result" in r for r in rows)==1
            assert all(st["trim_start_rad"]==st["trim_target_rad"] for r in rows for st in r["stages"] if st["kind"] in ("lift","place"))
            print(f"PASS: IMU adaptive walking recovery; measured reduction {q['reduction_percent']:.1f}%; all eight directions.",flush=True)
        assert rows[3]["speed"]=="fast"
        assert all(r["gait"]==gait and r["sim_s"]>0 and r["planned_cycle_s"]>0
                   and math.isfinite(r["measured_sway_m"]) for r in rows)
        for row in (rows[0],rows[1],rows[3],rows[8]):
            assert row["native_advance_m"] >= (.060 if gait in ("compact","adaptive") else .045)
            assert abs(row["verified_translation_mps"]-row["native_advance_m"]/row["sim_s"])<1e-9
        print(f"METRICS: {gait} normal forward: {rows[0]['verified_translation_mps']:.4f} m/s; fast: {rows[3]['verified_translation_mps']:.4f} m/s",flush=True)
        assert all(r["lifts"]==r["placements"]==4 and len(r["stages"])==13 for r in rows)
        assert rows[2]["native_turn_deg"]>=5 and rows[5]["native_turn_deg"]<=-5
        a=rows[3];yaw=a["start_yaw_rad"];dx=a["finish_xyz"][0]-a["start_xyz"][0];dy=a["finish_xyz"][1]-a["start_xyz"][1]
        assert abs(yaw)>=math.radians(5) and dx*math.cos(yaw)+dy*math.sin(yaw)>=.045
        assert abs(a["native_advance_m"]-(dx*math.cos(yaw)+dy*math.sin(yaw)))<1e-6
        assert rows[4]["native_advance_m"]>=.040
        for row in (rows[6],rows[7],*rows[9:12]):
            motion=row["command"]
            turn_sign=1 if motion.endswith("_left") else -1
            linear_sign=-1 if motion.startswith("reverse") else 1
            yaw=row["start_yaw_rad"]
            dx=row["finish_xyz"][0]-row["start_xyz"][0]
            dy=row["finish_xyz"][1]-row["start_xyz"][1]
            assert linear_sign*(math.cos(yaw)*dx+math.sin(yaw)*dy)>=.025
            assert turn_sign*row["native_turn_deg"]>=3.
            assert row["native_arc_target_error_m"]<=.025
        assert [e["cycles"] for e in events if e["event"]=="stopped"]==[2,3,4,5,6,9,10,11,12]
        assert all(e["hold"]["duration_s"]>=10. for e in events)
        print("PASS: all directions, relative advance after turning, stable holds, neutral re-arm and speed selection.",flush=True)
        print("PASS: all four curved commands translate and turn; continuous left arc and chord release into straight gait verified.",flush=True)
    finally:
        d.send();d.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":main()
