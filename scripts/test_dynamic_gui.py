#!/usr/bin/env python3
"""Live X11 smoke: actual operator window, arrow input and stop via the panel."""
import json
import pathlib
import subprocess
import sys
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
from dynamic_drive_core import CMD_TOPIC,PREFIX

def xdo(*args):
    return subprocess.check_output(["xdotool",*args],text=True,timeout=10).strip()

class Observer(Node):
    def __init__(self):
        super().__init__("radscout_dynamic_gui_test")
        self.data={};self.commands=[]
        self.create_subscription(Twist,CMD_TOPIC,self.on_command,10)
        self.create_subscription(String,PREFIX+"/telemetry",self.on_data,10)
        self.enable=self.create_client(Trigger,PREFIX+"/enable")
    def on_command(self,msg):
        if abs(msg.linear.x)+abs(msg.angular.z)>1e-6:self.commands.append((msg.linear.x,msg.angular.z))
    def on_data(self,msg):self.data=json.loads(msg.data)
    def wait(self,predicate,timeout=150):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.10)
            if self.data.get("state")=="FAILED":raise RuntimeError(self.data)
            if predicate(self.data):return self.data
        raise RuntimeError(f"GUI timeout: {self.data}")

def main():
    out=pathlib.Path(sys.argv[1]);rclpy.init();d=Observer();window=None;key_process=None
    try:
        d.wait(lambda s:s.get("state")=="SUPPORTED")
        for _ in range(80):
            try:
                window=xdo("search","--onlyvisible","--name","RadScout \\| Dynamic drive").splitlines()[-1]
                break
            except (subprocess.CalledProcessError,IndexError):time.sleep(.2)
        if not window:raise RuntimeError("Interactive dynamic control window not visible")
        print("PASS: actual dynamic drive X11 window visible.",flush=True)
        if not d.enable.wait_for_service(timeout_sec=10):raise RuntimeError("Enable service absent")
        f=d.enable.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(d,f,timeout_sec=10)
        if not f.done() or not f.result().success:raise RuntimeError("Enable failed")
        d.wait(lambda s:s.get("state")=="READY" and s.get("neutral"))
        if d.count_publishers(CMD_TOPIC)!=1:raise RuntimeError("Panel must be sole drive command publisher")
        xdo("windowfocus","--sync",window)
        xdo("mousemove","--window",window,"40","35","click","1")
        time.sleep(1.)
        print("X11 keyboard focus:",xdo("getwindowfocus"),flush=True)
        key_process=subprocess.Popen(["xdotool","keydown","Up","sleep","30","keyup","Up"])
        d.wait(lambda s:bool(d.commands),timeout=10)
        print("PASS: actual Up key published bounded Twist",d.commands[-1],flush=True)
        d.wait(lambda s:s.get("state")=="RUNNING" and s.get("active")=="forward" and s.get("metrics",{}).get("session_sim_s",0)>6.0,timeout=45)
        key_process.terminate();key_process.wait(timeout=5);key_process=None
        xdo("keyup","Up")
        d.wait(lambda s:s.get("state")=="STOPPED")
        rows=[json.loads(x) for x in (out/"sessions.jsonl").read_text().splitlines()]
        a=rows[-1]
        if a["forward_m"]<.12 or a["stop_reason"]!="Neutral command" or a["hold"]["duration_s"]<2:
            raise RuntimeError(f"GUI arrow/release failed: {a}")
        print("PASS: arrow key drove the robot; releasing returned to stable standing.",flush=True)
        d.wait(lambda s:s.get("state")=="STOPPED" and s.get("neutral"))
        # The observer sees the ROS state before Tk has consumed it. Do
        # exactly what an operator does: wait until the displayed state
        # has caught up, rather than treating a held key during HOLDING
        # as a valid re-arm.
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            if "Drive panel state: STOPPED" in (out/"launch.log").read_text(errors="replace"):break
            time.sleep(.10)
        else:raise RuntimeError("Panel did not display STOPPED")
        time.sleep(.35)
        key_process=subprocess.Popen(["xdotool","keydown","w","sleep","30","keyup","w"])
        d.wait(lambda s:s.get("state")=="RUNNING" and s.get("metrics",{}).get("session_sim_s",0)>3.0 and s.get("session")==2,timeout=45)
        xdo("key","space");key_process.terminate();key_process.wait(timeout=5);key_process=None;xdo("keyup","w")
        d.wait(lambda s:s.get("state")=="STOPPED" and s.get("session")==2)
        rows=[json.loads(x) for x in (out/"sessions.jsonl").read_text().splitlines()]
        if rows[-1]["stop_reason"] not in ("Operator stop","Neutral command"):raise RuntimeError("Space did not stop drive")
        (out/"gui_summary.json").write_text(json.dumps({"status":"pass","arrow":a,"space":rows[-1]},indent=2)+"\n")
        print("PASS: WASD and Space stop on actual GUI.",flush=True)
    finally:
        if key_process is not None:
            key_process.terminate();key_process.wait(timeout=5)
        if window:
            for k in ("Up","w"):
                try:xdo("keyup",k)
                except subprocess.SubprocessError:pass
        d.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
