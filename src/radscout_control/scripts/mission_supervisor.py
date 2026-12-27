#!/usr/bin/env python3
"""Single ROS command publisher for the supervised simulation mission."""
import argparse
import json
import os
from pathlib import Path
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Empty
from std_srvs.srv import Trigger
from mission_core import Mission, ContinuousMission, DynamicMission, SurveyMission, ACTIVE, IDLE_STATES
from navigation_core import SAFE_GOAL, BLOCKED_GOAL
from teleop_core import encode
from dynamic_drive_core import encode as encode_dynamic, CMD_TOPIC as DYNAMIC_CMD, PREFIX as DYNAMIC_PREFIX

from route_core import TARGET_TOPIC,wire_target

PREFIX="/radscout/mission"
LEASE_S=2.
TELEMETRY_S=1.2

class Supervisor(Node):
    def __init__(self,out,mobility="standard"):
        super().__init__("radscout_mission_supervisor")
        self.route=mobility=="survey"
        self.dynamic=mobility in ("dynamic","survey")
        self.fsm=SurveyMission() if self.route else DynamicMission() if self.dynamic else Mission() if mobility=="standard" else ContinuousMission();self.data={};self.received=-1e9;self.heartbeat=-1e9
        self.out=Path(out);self.out.mkdir(parents=True,exist_ok=True)
        self.log=self.out/"mission_events.jsonl"
        self.log.touch(exist_ok=False)
        self.event_index=0;self.last_print=None;self.last_saved=None;self.enable_future=None
        self.command_topic=DYNAMIC_CMD if self.dynamic else "/cmd_vel"
        self.drive_prefix=DYNAMIC_PREFIX if self.dynamic else "/radscout/teleop"
        self.pub=self.create_publisher(Twist,self.command_topic,1)
        self.target_pub=self.create_publisher(String,TARGET_TOPIC,1) if self.route else None
        self.status=self.create_publisher(String,PREFIX+"/status",5)
        self.sub=self.create_subscription(String,self.drive_prefix+"/telemetry",self.on_data,1)
        self.lease_sub=self.create_subscription(Empty,PREFIX+"/heartbeat",self.on_heartbeat,1)
        self.enable=self.create_client(Trigger,self.drive_prefix+"/enable")
        self.mission_services=[]
        for action in ("start","start_blocked","pause","resume","abort","return_home"):
            self.mission_services.append(self.create_service(Trigger,PREFIX+"/"+action,
                lambda req,res,action=action:self.request(action,res)))
        self.create_timer(.10,self.update)
    def on_data(self,msg):
        try:
            d=json.loads(msg.data)
            if isinstance(d,dict):self.data=d;self.received=time.monotonic()
        except ValueError:pass
    def on_heartbeat(self,msg):self.heartbeat=time.monotonic()
    def lease_ok(self,now):
        return now-self.heartbeat<=LEASE_S and self.count_publishers(PREFIX+"/heartbeat")==1
    def telemetry_ok(self,now):
        return now-self.received<=TELEMETRY_S and self.count_publishers(self.drive_prefix+"/telemetry")==1 and not self.data.get("pose_stale")
    def request(self,action,response):
        now=time.monotonic();lease=self.lease_ok(now);data=self.data
        if action=="abort":
            ok,detail=self.fsm.halt("ABORTING","Operator abort requested",data,now)
        elif action=="pause":
            ok,detail=self.fsm.halt("PAUSING","Operator pause requested",data,now)
        elif not self.telemetry_ok(now):
            ok,detail=False,"Fresh drive telemetry required"
        elif action in ("start","start_blocked"):
            ok,detail=self.fsm.start(data,lease,SAFE_GOAL if action=="start" else BLOCKED_GOAL)
        elif action=="resume":ok,detail=self.fsm.resume(data,lease)
        elif action=="return_home":ok,detail=self.fsm.return_home(data,lease)
        else:ok,detail=False,"Unsupported action"
        response.success=ok;response.message=detail
        self.flush()
        return response
    def send(self,direction=None):
        values=(encode_dynamic if self.dynamic else encode)(direction,"fast");m=Twist();m.linear.x=values[0];m.angular.z=values[5]
        self.pub.publish(m)
    def flush(self):
        events=self.fsm.events
        if len(events)>self.event_index:
            with self.log.open("a") as f:
                for e in events[self.event_index:]:f.write(json.dumps(e,allow_nan=False)+"\n")
            self.event_index=len(events)
    def update(self):
        now=time.monotonic()
        if self.enable_future is not None and self.enable_future.done():
            try:
                if not self.enable_future.result().success:raise RuntimeError("Drive enable rejected")
            except Exception as e:self.fsm.fail(str(e),self.data)
            self.enable_future=None
        if self.count_publishers(self.command_topic)!=1 and self.fsm.state in ACTIVE:
            self.fsm.halt("ABORTING","Multiple or missing drive command publishers",self.data,now)
        command,enable=self.fsm.tick(self.data,now,self.lease_ok(now),self.telemetry_ok(now))
        if enable:
            if not self.enable.service_is_ready():
                self.fsm.fail("Drive enable service unavailable",self.data)
            else:self.enable_future=self.enable.call_async(Trigger.Request())
        if self.route:
            target=self.fsm.target_packet()
            self.target_pub.publish(String(data=wire_target(target)))
            # Never dispatch a Twist until the driver confirms the target
            # for exactly this segment. No target changes can redirect an
            # admitted segment (the driver has already latched its goal).
            ack=self.data.get("route_ack")
            if command and (not target or ack!=list(target)):command=None
        self.send(command);self.flush()
        status=self.fsm.snapshot(self.data)
        status["supervision_live"]=self.lease_ok(now)
        status["telemetry_live"]=self.telemetry_ok(now)
        self.status.publish(String(data=json.dumps(status,allow_nan=False)))
        if (status["mission_id"],status["state"])!=self.last_print:
            self.last_print=(status["mission_id"],status["state"])
            print(f"MISSION {status['mission_id']} {status['state']}: {status['detail']}",flush=True)
        # Final/paused states retain an auditable report. No motor command is
        # generated by a status consumer.
        if status["state"] in IDLE_STATES|{"PAUSED","FAILED"} and self.last_saved!=(status["mission_id"],status["state"],status["mode"],len(self.fsm.events)):
            self.last_saved=(status["mission_id"],status["state"],status["mode"],len(self.fsm.events))
            path=self.out/"mission_status.json"
            # Replace atomically: readers cannot see a partial JSON.
            tmp=path.with_suffix(".tmp");tmp.write_text(json.dumps(status,indent=2,allow_nan=False)+"\n");tmp.replace(path)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--report-dir",required=True);p.add_argument("--mobility",choices=("standard","continuous","continuous-baseline","dynamic","survey"),default="standard")
    args=p.parse_args(remove_ros_args(sys.argv)[1:])
    if os.environ.get("ROS_DOMAIN_ID")!="78" or os.environ.get("GZ_PARTITION")!="radscout_standing":
        raise SystemExit("Use isolated mission launch")
    rclpy.init();node=Supervisor(args.report_dir,args.mobility)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():
            node.send();node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
