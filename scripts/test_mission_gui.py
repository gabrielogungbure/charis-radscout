#!/usr/bin/env python3
"""No-walking GUI smoke test of the real launch and Tk event loop under X11."""
import argparse
import json
import subprocess
import sys
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

PREFIX="/radscout/mission"

class Smoke(Node):
    def __init__(self):
        super().__init__("radscout_gui_smoke")
        self.status={};self.drive={}
        self.ss=self.create_subscription(String,PREFIX+"/status",self.on_status,5)
        self.ds=self.create_subscription(String,"/radscout/teleop/telemetry",self.on_drive,1)
        self.block_client=self.create_client(Trigger,PREFIX+"/start_blocked")
    def on_status(self,msg):self.status=json.loads(msg.data)
    def on_drive(self,msg):self.drive=json.loads(msg.data)
    def wait_for(self,predicate,timeout=150):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.10)
            if self.status.get("state")=="FAILED" or self.drive.get("state")=="FAILED":
                raise RuntimeError(f"Backend failed: {self.status} / {self.drive.get('detail')}")
            if predicate():return
        raise RuntimeError(f"GUI readiness timeout: {self.status}; drive={self.drive.get('state')}")
    def visible(self):
        p=subprocess.run(["xdotool","search","--onlyvisible","--name","^RadScout \\| Mission control$"],
                         capture_output=True,text=True,timeout=5)
        return p.returncode==0 and bool(p.stdout.strip())

def require(ok,reason):
    if not ok:raise RuntimeError(reason)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("mode",choices=["interactive","read-only"])
    args=p.parse_args()
    rclpy.init();node=Smoke()
    try:
        interactive=args.mode=="interactive"
        node.wait_for(lambda:node.status.get("state")=="IDLE" and
            node.drive.get("state")=="SUPPORTED" and node.status.get("telemetry_live"))
        node.wait_for(lambda:node.visible(),timeout=20)
        node.wait_for(lambda:node.count_publishers(PREFIX+"/heartbeat")==int(interactive) and
            node.status.get("supervision_live")==interactive,timeout=20)
        require(node.count_publishers("/cmd_vel")==1,"Multiple drive command publishers")
        require(node.drive.get("cycles")==0,"Movement before explicit request")
        if interactive:
            # Request the same safe blocked-goal service used by the button.
            # The GUI alone owns the lease; no tester heartbeat or Twist.
            require(node.block_client.wait_for_service(timeout_sec=10),"Mission service unavailable")
            fut=node.block_client.call_async(Trigger.Request())
            node.wait_for(lambda:fut.done(),timeout=10)
            require(fut.result().success,"Interactive blocked-goal request refused unexpectedly")
            node.wait_for(lambda:node.status.get("state")=="BLOCKED" and
                node.drive.get("state") in ("READY","STOPPED") and
                (node.drive.get("navigation") or {}).get("cycle")==0)
            require(node.drive.get("cycles")==0,"Blocked goal moved robot")
            # Allow Tk to render the observed map and confirm the window/lease
            # survive several update cycles.
            deadline=time.monotonic()+3.
            while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.10)
            require(node.visible() and node.status.get("supervision_live") and node.drive.get("cycles")==0,
                    "Interactive map display or heartbeat failed")
        else:
            # The automated console must be visible without owning a lease.
            deadline=time.monotonic()+2.
            while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.10)
            require(node.visible() and node.count_publishers(PREFIX+"/heartbeat")==0 and
                    not node.status.get("supervision_live") and node.drive.get("cycles")==0,
                    "Observation-only display unexpectedly commanded or disappeared")
        print(f"PASS: {args.mode} mission console window visible, correct supervision ownership, no walking.",flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
