#!/usr/bin/env python3
"""Exercise the exact panel command API against live Gazebo, isolated per test."""
import json
import math
import sys
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from dynamic_drive_core import CMD_TOPIC,PREFIX,encode

class Driver(Node):
    def __init__(self):
        super().__init__("radscout_dynamic_acceptance")
        self.data={};self.pub=self.create_publisher(Twist,CMD_TOPIC,1)
        self.create_subscription(String,PREFIX+"/telemetry",self.on_data,1)
        self.enable=self.create_client(Trigger,PREFIX+"/enable")
        self.stop=self.create_client(Trigger,PREFIX+"/stop")
    def on_data(self,msg):self.data=json.loads(msg.data)
    def send(self,motion=None,speed="fast"):
        v=encode(motion,speed);msg=Twist();msg.linear.x=v[0];msg.angular.z=v[5];self.pub.publish(msg)
    def wait(self,predicate,timeout=180,motion=None,speed="fast",publish=True):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if publish:self.send(motion,speed)
            rclpy.spin_once(self,timeout_sec=.10)
            if self.data.get("state")=="FAILED":raise RuntimeError(self.data)
            if predicate(self.data):return self.data
            time.sleep(.05)
        raise RuntimeError(f"Timeout: {self.data}")
    def call(self,client):
        if not client.wait_for_service(timeout_sec=30):raise RuntimeError("Service unavailable")
        f=client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self,f,timeout_sec=10)
        if not f.done() or not f.result().success:raise RuntimeError("Service failed")
    def neutral(self):
        self.wait(lambda s:s.get("state") in ("READY","STOPPED") and s.get("neutral"),timeout=20)
    def run(self,direction,speed="fast",duration=9.0,stop="neutral",change=None,min_lifts=4):
        self.neutral();session=self.data.get("session",0)+1
        def elapsed(d):
            return d.get("session")==session and d.get("state")=="RUNNING" and d.get("metrics",{}).get("session_sim_s",0)>=duration
        if change:
            self.wait(lambda s:s.get("session")==session and s.get("state")=="RUNNING" and s.get("metrics",{}).get("session_sim_s",0)>=4.8,
                motion=direction,speed=speed)
            direction,speed=change
        self.wait(elapsed,motion=direction,speed=speed)
        if stop=="service":self.call(self.stop)
        self.wait(lambda s:s.get("session")==session and s.get("state")=="STOPPED",publish=(stop=="neutral"))
        # Explicit no-restart check: an old nonneutral command cannot re-arm.
        limit=time.monotonic()+1.
        while time.monotonic()<limit:
            if stop!="neutral":self.send(direction,speed)
            rclpy.spin_once(self,timeout_sec=.1)
            if self.data.get("state")!="STOPPED":raise RuntimeError("Uncommanded restart")
        rows=[json.loads(x) for x in (OUT/"sessions.jsonl").read_text().splitlines()]
        row=next(r for r in rows if r["session"]==session)
        if row["status"]!="pass" or row["paired_lifts"]<min_lifts or row["hold"]["duration_s"]<2. or row["max_tracking_error_rad"]>.20 or row["max_joint_pose_skew_s"]>.025001:
            raise RuntimeError(f"Unqualified motion: {row}")
        print("VERIFIED",json.dumps(row),flush=True)
        return row

def check(condition,detail):
    if not condition:raise RuntimeError(detail)

def main():
    mode=sys.argv[2] if len(sys.argv)>2 else "all"
    rclpy.init();d=Driver()
    try:
        d.wait(lambda s:s.get("state")=="SUPPORTED",timeout=150)
        d.call(d.enable)
        d.wait(lambda s:s.get("state")=="READY",timeout=180)
        results=[]
        if mode in ("all","translation"):
            # Reproduce the owner's manual sequence: a brief fast input, a
            # verified standing stop, then a sustained fast restart.
            short=d.run("forward",duration=.35,min_lifts=0)
            check(short["stop_reason"]=="Neutral command" and short["sim_s"]<6.
                  and abs(short["forward_m"])<.12 and short["steady_speed_mps"] is None,
                  f"Interrupted fast start: {short}")
            print("PASS: short fast input and stable stop; qualifying sustained restart.",flush=True)
            results.append(short)
            a=d.run("forward",stop="watchdog")
            check(a["forward_m"]>.30 and a["steady_speed_mps"]>=.05 and abs(a["native_heading_delta_rad"])<.10 and a["stop_reason"]=="Command timeout",f"Forward speed/watchdog: {a}")
            results.append(a)
            b=d.run("reverse",speed="normal",stop="neutral")
            check(b["forward_m"]<-.18 and abs(b["native_heading_delta_rad"])<.12,f"Reverse displacement: {b}")
            results.append(b)
            c=d.run("forward",speed="slow",change=("forward","fast"),duration=10.0,stop="service")
            check(c["forward_m"]>.20 and set(c["speed_presets"])=={"slow","fast"} and c["stop_reason"]=="Operator stop",f"Speed transition: {c}")
            results.append(c)
        if mode in ("all","steering"):
            a=d.run("left",duration=8.0)
            check(a["native_heading_delta_rad"]>.15 and math.hypot(a["forward_m"],a["lateral_m"])<.18,f"Left turn: {a}")
            results.append(a)
            b=d.run("right",duration=8.0)
            check(b["native_heading_delta_rad"]<-.15 and math.hypot(b["forward_m"],b["lateral_m"])<.18,f"Right turn: {b}")
            results.append(b)
            c=d.run("forward_left",duration=9.)
            check(c["forward_m"]>.15 and c["native_heading_delta_rad"]>.10,f"Curved forward: {c}")
            results.append(c)
            a=d.run("reverse_right",duration=8.)
            check(a["forward_m"]<-.12 and a["native_heading_delta_rad"]<-.10,f"Curved reverse: {a}")
            results.append(a)
        check(bool(results),"No test scenarios selected")
        # Verify a longer final standing hold by live pose and state, without commands.
        reference=d.data["xyz"];yaw=d.data["yaw_deg"];begin=d.data["sim_s"]
        def stable(s):
            check(s.get("state")=="STOPPED","Unexpected motion after verified stop")
            check(math.dist(s["xyz"],reference)<.015 and abs(math.atan2(math.sin(math.radians(s["yaw_deg"]-yaw)),math.cos(math.radians(s["yaw_deg"]-yaw))))<.025,"Final standing drift")
            return s["sim_s"]-begin>=10.
        d.wait(stable,publish=False,timeout=100)
        (OUT/"driver_summary.json").write_text(json.dumps({"status":"pass","scenarios":results,"final_hold_sim_s":d.data["sim_s"]-begin},indent=2)+"\n")
        print(f"PASS: interactive dynamic drive {mode}; {len(results)} qualified command sessions and 10 s final standing.",flush=True)
    finally:
        d.send();d.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":
    OUT=Path(sys.argv[1]);main()
