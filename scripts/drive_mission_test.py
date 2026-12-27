#!/usr/bin/env python3
"""Exercise mission services, supervision lease, survey and independent endpoints."""
import csv
import json
import math
from pathlib import Path
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from navigation_core import BEAMS, SIZE, SENSOR_FRAME, MAP_FRAME, WAYPOINT_STOP
from mission_core import DWELL_S, HOME_TOL
from survey_core import field_index, FRAME

PREFIX="/radscout/mission"
def require(condition,reason):
    if not condition:raise RuntimeError(reason)

class Tester(Node):
    def __init__(self,dynamic=False):
        super().__init__("radscout_mission_acceptance")
        self.status={};self.drive={};self.scan=None;self.map=None
        self.heartbeat=self.create_publisher(Empty,PREFIX+"/heartbeat",1)
        self.ss=self.create_subscription(String,PREFIX+"/status",self.on_status,5)
        self.ds=self.create_subscription(String,"/radscout/dynamic/telemetry" if dynamic else "/radscout/teleop/telemetry",self.on_drive,1)
        self.ls=self.create_subscription(LaserScan,"/radscout/navigation/scan",self.on_scan,10)
        self.ms=self.create_subscription(OccupancyGrid,"/radscout/navigation/map",self.on_map,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mission_clients={a:self.create_client(Trigger,PREFIX+"/"+a) for a in
            ("start","start_blocked","pause","resume","abort","return_home")}
    def on_status(self,msg):self.status=json.loads(msg.data)
    def on_drive(self,msg):self.drive=json.loads(msg.data)
    def on_scan(self,msg):self.scan=msg
    def on_map(self,msg):self.map=msg
    def spin(self,heartbeat=True):
        if heartbeat:self.heartbeat.publish(Empty())
        rclpy.spin_once(self,timeout_sec=.10)
    def await_(self,predicate,timeout=170,heartbeat=True):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            self.spin(heartbeat)
            if self.status.get("state")=="FAILED" or self.drive.get("state")=="FAILED":
                raise RuntimeError(f"Mission failed: {self.status}; drive={self.drive.get('detail')}")
            if predicate(self.status,self.drive):return self.status
            time.sleep(.035)
        raise RuntimeError(f"Mission wait timeout: {self.status}; drive={self.drive.get('state')}, {self.drive.get('detail')}")
    def call(self,action):
        self.await_(lambda s,d:s.get("supervision_live") and s.get("telemetry_live"),timeout=15)
        client=self.mission_clients[action]
        require(client.wait_for_service(timeout_sec=10),f"Missing service {action}")
        future=client.call_async(Trigger.Request())
        deadline=time.monotonic()+10
        while not future.done() and time.monotonic()<deadline:self.spin()
        require(future.done() and future.result().success,f"Service {action} refused: {future.result().message if future.done() else 'timeout'}")
    def state(self,expected,mission_id=None,heartbeat=True):
        return self.await_(lambda s,d:s.get("state")==expected and (mission_id is None or s.get("mission_id")==mission_id),heartbeat=heartbeat)
    def prove_idle(self,expected,cycle,duration=1.5):
        until=time.monotonic()+duration
        while time.monotonic()<until:
            self.spin();time.sleep(.04)
            require(self.status.get("state")==expected and self.drive.get("cycles")==cycle and self.drive.get("state") in ("READY","STOPPED"),
                    "Mission moved after verified halt")
    @staticmethod
    def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    def corroborate(self,cycle):
        self.await_(lambda s,d:d.get("state") in ("READY","STOPPED") and d.get("cycles")==cycle and
            (d.get("navigation") or {}).get("cycle")==cycle and self.scan is not None and self.map is not None and
            self.stamp(self.scan)==self.stamp(self.map)==d["navigation"]["stamp_ns"],timeout=25)
        n=self.drive["navigation"]
        require(self.scan.header.frame_id==SENSOR_FRAME and self.map.header.frame_id==MAP_FRAME and
                len(self.scan.ranges)==BEAMS and self.map.info.width==self.map.info.height==SIZE and
                list(self.map.data)==n["grid"],"ROS range/map evidence inconsistent")
        require(all((a is None and math.isinf(b)) or (a is not None and abs(a-b)<1e-6)
                    for a,b in zip(n["ranges"],self.scan.ranges)),"Range message mismatch")
        return n

def main():
    out=Path(sys.argv[1]);mobility=sys.argv[2] if len(sys.argv)>2 else "standard";rclpy.init();d=Tester()
    try:
        d.await_(lambda s,t:s.get("state")=="IDLE" and t.get("state")=="SUPPORTED" and
                 s.get("supervision_live") and s.get("telemetry_live"),timeout=170)
        d.call("start_blocked");d.state("BLOCKED",1)
        n=d.corroborate(0);home=n["xyz"][:2];initial_range=n["ranges"][BEAMS//2]
        require(d.status["detail"]=="Obstacle in planned corridor" and .74<initial_range<.82 and
                all(v in n["grid"] for v in (-1,0,100)),"Blocked target was not refused from observed map")
        d.prove_idle("BLOCKED",0)
        print("PASS: blocked mission refused without a walking cycle; ROS scan/map corroborated.",flush=True)
        d.call("start")
        d.await_(lambda s,t:s.get("state")=="OUTBOUND" and s.get("mission_id")==2 and
                  t.get("executing_cycle")==1 and t.get("state") in ("RUNNING","STOP_PENDING"))
        d.call("pause");d.state("PAUSED",2);d.corroborate(1);d.prove_idle("PAUSED",1)
        print("PASS: pause finished only the active cycle and held verified standing.",flush=True)
        d.call("resume")
        d.await_(lambda s,t:s.get("state")=="DWELL" and s.get("mission_id")==2)
        d.await_(lambda s,t:s.get("state")=="RETURN" and s.get("mission_id")==2)
        d.state("COMPLETE",2)
        nominal=dict(d.status);count=nominal["cycles"]
        n=d.corroborate(count)
        require(nominal["arrival_cycle"]==3 and .225<=nominal["outbound_m"]<=.285 and
                nominal["dwell_sim_s"]>=DWELL_S and nominal["home_error_m"]<=HOME_TOL,"Nominal mission evidence invalid")
        print(f"PASS: inspection at {nominal['outbound_m']:.3f} m, dwell {nominal['dwell_sim_s']:.2f} sim s, return error {nominal['home_error_m']*100:.1f} cm.",flush=True)
        # A separate mission exercises explicit operator abort, followed by
        # intentional heartbeat loss during its recovery. Neither can start
        # another cycle or silently resume after the halt.
        d.call("start")
        d.await_(lambda s,t:s.get("mission_id")==3 and s.get("state")=="OUTBOUND" and
                  t.get("executing_cycle")==count+1 and t.get("state") in ("RUNNING","STOP_PENDING"))
        d.call("abort");d.state("ABORTED",3);d.corroborate(count+1);d.prove_idle("ABORTED",count+1)
        print("PASS: operator abort completed one active cycle, then held; no automatic restart.",flush=True)
        d.call("return_home")
        d.await_(lambda s,t:s.get("state")=="RETURN" and s.get("mode")=="recovery" and
                  t.get("executing_cycle")==count+2 and t.get("state") in ("RUNNING","STOP_PENDING"))
        d.state("ABORTED",3,heartbeat=False)
        require(d.status["cycles"]==count+2 and not d.status["supervision_live"],"Lost lease did not stop after active cycle")
        d.corroborate(count+2);d.prove_idle("ABORTED",count+2)
        print("PASS: supervision heartbeat loss aborted recovery and did not resume on reconnect.",flush=True)
        d.call("return_home");d.state("COMPLETE",3)
        final=dict(d.status);total=final["cycles"];d.corroborate(total)
        require(final["home_error_m"]<=HOME_TOL and final["mode"]=="recovery","Recovery return not verified")
        events=[json.loads(x) for x in (out/"mission_events.jsonl").read_text().splitlines()]
        cycles=[json.loads(x) for x in (out/"cycles.jsonl").read_text().splitlines()]
        scans=[json.loads(x) for x in (out/"navigation.jsonl").read_text().splitlines()]
        drive_events=[json.loads(x) for x in (out/"events.jsonl").read_text().splitlines()]
        with (out/"survey.csv").open() as f:samples=list(csv.DictReader(f))
        transitions=[e for e in events if e["event"]=="transition"]
        dwell=[e for e in events if e["event"]=="dwell_verified"]
        require(len(dwell)==1 and dwell[0]["mission_id"]==2 and dwell[0]["sim_s"]>=DWELL_S,"Dwell not verified exactly once")
        require(any(e["state"]=="ABORTING" and "Supervision" in e.get("detail","") for e in transitions),"Lease loss not logged")
        require([e["state"] for e in transitions if e["mission_id"]==1]==["ARMING","OUTBOUND","BLOCKED"],"Blocked mission transition mismatch")
        require([e["state"] for e in transitions if e["mission_id"]==2]==["OUTBOUND","PAUSING","PAUSED","OUTBOUND","DWELL","RETURN","COMPLETE"],"Inspection phase sequence mismatch")
        require(len(cycles)==total and len(scans)==len(samples)==total+1,"Incomplete survey/scan/cycle coverage")
        require([c["command"] for c in cycles[:count]]==["forward"]*3+["reverse"]*(count-3),"Unexpected nominal motion")
        require(cycles[count]["command"]=="forward" and all(c["command"]=="reverse" for c in cycles[count+1:]),"Unexpected recovery motion")
        require(all(c["lifts"]==c["placements"]==4 for c in cycles),"Incomplete foot placement")
        holds=[e for e in drive_events if e["event"]=="stopped"]
        require(all(h["hold"]["duration_s"]>=10 for h in holds),"Stable cycle holds incomplete")
        if mobility=="standard":
            require([e["cycles"] for e in holds]==list(range(1,total+1)),"Standard stable cycle holds incomplete")
        else:
            # Interrupted phases must hold; uninterrupted phases must not
            # stop between cycles. No weakening of the terminal hold.
            expected_holds=[1,3,count,count+1,count+2]
            if total>count+2:expected_holds.append(total)
            require([e["cycles"] for e in holds]==expected_holds,"Continuous phase did not stop at exact intended boundaries")
            require([e["cycles"] for e in holds if e["reason"]==WAYPOINT_STOP]==[3,count]+([total] if total>count+2 else []),
                    "Drive-side waypoint stop evidence missing")
        require(all(c["mobility"]==mobility for c in cycles),"Profile mismatch")
        require(all(c["timing_profile"]==("boost" if mobility=="continuous" else "standard") for c in cycles),"Timing profile mismatch")
        active=sum(c["sim_s"] for c in cycles[:count])
        travel=sum(c["native_advance_m"] for c in cycles[:count])
        # All observed mission time, including pause and dwell; stamps use
        # the same Gazebo clock for baseline and candidate.
        nominal_span=(scans[count]["stamp_ns"]-scans[0]["stamp_ns"])/1e9
        # The final boundary scan precedes the final hold, so add it.
        nominal_span+=next(h["hold"]["duration_s"] for h in holds if h["cycles"]==count)
        speed={"active_sim_s":active,"native_travel_m":travel,"active_mps":travel/active,
            "mission_sim_s":nominal_span,"mission_mps":travel/nominal_span,
            "forward_mps":sum(c["native_advance_m"] for c in cycles[:3])/sum(c["sim_s"] for c in cycles[:3]),
            "nominal_holds":sum(h["cycles"]<=count for h in holds)}
        print(f"MOBILITY {mobility}: {speed['active_mps']:.5f} m/s active, {speed['mission_mps']:.5f} m/s mission, {speed['nominal_holds']} nominal standing holds.",flush=True)
        expected=[drive_events[0]["xyz"]]+[r["finish_xyz"] for r in cycles]
        for index,(scan,sample,xyz) in enumerate(zip(scans,samples,expected)):
            require(scan["cycle"]==int(sample["cycle"])==index and math.dist(scan["xyz"],xyz)<1e-8 and
                sample["frame"]==FRAME and math.dist([float(sample[k]) for k in ("x_m","y_m","z_m")],xyz)<1e-8 and
                math.isclose(float(sample["synthetic_index"]),field_index(*xyz[:2]),abs_tol=1e-12),"Uncorroborated sensor endpoint")
        require(all(b["stamp_ns"]>a["stamp_ns"] for a,b in zip(scans,scans[1:])),"Nonadvancing sensor stamps")
        require(abs((initial_range-scans[3]["ranges"][BEAMS//2])-nominal["outbound_m"])<.025,"Approach range inconsistent with native translation")
        require(float(samples[3]["synthetic_index"])>float(samples[0]["synthetic_index"])+.12,"Inspection field not approached")
        summary={"status":"pass","scope":"supervised static simulation, no SLAM or real radiation measurement",
            "blocked_goal":True,"pause_resume":True,"operator_abort":True,"supervision_loss":True,
            "inspection_mission":nominal,"recovery_mission":final,"cycles":total,"survey_samples":len(samples),
            "stable_holds":len(holds),"dwell":dwell[0],"mobility":mobility,"timing":speed}
        (out/"mission_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        print(f"PASS: mission and explicit recovery completed, {total} verified cycles, {len(samples)} survey samples, final home error {final['home_error_m']*100:.1f} cm.",flush=True)
    finally:
        # Never issue velocity commands; losing the lease requests independent stop.
        d.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
