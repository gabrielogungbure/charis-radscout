#!/usr/bin/env python3
"""Supervised clear-axis waypoint and obstacle-block test using actual drive services."""
import csv
import json
import math
from pathlib import Path
import sys
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from drive_teleop_test import Driver
from drive_inspection_test import require
from navigation_core import (SAFE_GOAL, BLOCKED_GOAL, waypoint_decision,
                             BEAMS, SIZE, RESOLUTION, SENSOR_FRAME, MAP_FRAME)
from survey_core import field_index, FRAME

class NavDriver(Driver):
    def __init__(self):
        super().__init__()
        self.scan=None;self.map=None
        self.scan_sub=self.create_subscription(LaserScan,"/radscout/navigation/scan",self.on_scan,10)
        self.map_sub=self.create_subscription(OccupancyGrid,"/radscout/navigation/map",self.on_map,
                                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def on_scan(self,m):self.scan=m
    def on_map(self,m):self.map=m
    @staticmethod
    def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    def boundary(self,cycle):
        def fresh(s):
            n=s.get("navigation")
            return (s.get("state") in ("READY","STOPPED") and s.get("cycles")==cycle and n and
                    n["cycle"]==cycle and not s.get("pose_stale") and self.scan is not None and self.map is not None and
                    self.stamp(self.scan)==self.stamp(self.map)==n["stamp_ns"])
        s=self.await_state(fresh,timeout=25)
        n=s["navigation"]
        require(self.scan.header.frame_id==SENSOR_FRAME and self.map.header.frame_id==MAP_FRAME,"Invalid navigation frames")
        require(len(self.scan.ranges)==BEAMS and self.map.info.width==self.map.info.height==SIZE and
                abs(self.map.info.resolution-RESOLUTION)<1e-6 and list(self.map.data)==n["grid"],"Map publication inconsistent")
        require(all((a is None and math.isinf(b)) or (a is not None and abs(a-b)<1e-6)
                    for a,b in zip(n["ranges"],self.scan.ranges)),"Range publication inconsistent")
        require(math.dist(n["xyz"],s["native"]["xyz"])<=.015,"Scan not linked to verified pose")
        return n

def main():
    out=Path(sys.argv[1]);rclpy.init();d=NavDriver()
    decisions=[]
    def decide(n,goal,tol=.035):
        action,reason=waypoint_decision(n,goal,tol)
        decisions.append({"cycle":n["cycle"],"goal":goal,"action":action,"reason":reason,"xyz":n["xyz"]})
        (out/"waypoints.json").write_text(json.dumps(decisions,indent=2)+"\n")
        return action,reason
    try:
        d.await_state(lambda s:s.get("state")=="SUPPORTED",timeout=150)
        d.call(d.enable)
        d.await_state(lambda s:s.get("state")=="READY" and (s.get("survey") or {}).get("samples")==1)
        n=d.boundary(0);initial=n["xyz"];initial_range=n["ranges"][BEAMS//2]
        require(initial_range is not None and .74<initial_range<.82 and 100 in n["grid"] and 0 in n["grid"] and -1 in n["grid"],"Initial barrier scan/map missing")
        require(decide(n,BLOCKED_GOAL)==("blocked","Obstacle in planned corridor"),"Blocked waypoint not rejected")
        require(d.data["cycles"]==0,"Blocked waypoint moved robot")
        print("PASS: range and occupancy messages agree; blocked waypoint refused before motion.",flush=True)
        require(decide(n,SAFE_GOAL)[0]=="forward","Clear inspection waypoint rejected")
        d.neutral();d.drive("forward","fast")
        d.await_state(lambda s:s.get("state")=="RUNNING" and s.get("cycles")==1 and s.get("executing_cycle")==2,motion="forward",speed="fast")
        d.stopped(2,publish=False)
        require(d.data["stop_reason"]=="Command timeout","Watchdog did not stop")
        n=d.boundary(2)
        require(decide(n,SAFE_GOAL)[0]=="forward","Remaining waypoint corridor rejected")
        d.neutral();d.drive("forward","fast");d.stopped(3)
        n=d.boundary(3)
        require(decide(n,SAFE_GOAL)[0]=="reached","Inspection waypoint not reached")
        outbound=n["xyz"][0]-initial[0]
        end_range=n["ranges"][BEAMS//2]
        require(.225<=outbound<=.285 and end_range is not None and abs((initial_range-end_range)-outbound)<.025,
                "Range did not decrease consistently with independently verified translation")
        print(f"PASS: inspection waypoint reached; native advance {outbound:.3f} m; forward range {initial_range:.3f} → {end_range:.3f} m.",flush=True)
        # Even when a publisher attempts to bypass the waypoint policy, the
        # actuator-side cycle admission must refuse a further forward cycle.
        d.neutral()
        d.await_state(lambda s:s.get("state")=="STOPPED" and s.get("cycles")==3 and
                      s.get("stop_reason")=="Obstacle in planned corridor" and s.get("detail")=="Obstacle in planned corridor",
                      timeout=15,motion="forward",speed="fast")
        require(d.data.get("executing_cycle") is None,"Blocked cycle executed")
        print("PASS: independent cycle admission prevented a further forward command toward obstacle.",flush=True)
        home=(initial[0],initial[1]);cycle=3
        while True:
            n=d.boundary(cycle);action,reason=decide(n,home,.075)
            if action=="reached":break
            require(action=="reverse" and cycle<7,"Return route failed: "+reason)
            d.neutral();d.drive("reverse","fast")
            cycle+=1
            d.call(d.stop);d.stopped(cycle,publish=False)
            require(d.data.get("stop_reason")=="Operator stop","Return stop not verified")
        final=n["xyz"];home_error=math.dist(final[:2],home)
        rows=[json.loads(line) for line in (out/"cycles.jsonl").read_text().splitlines()]
        scans=[json.loads(line) for line in (out/"navigation.jsonl").read_text().splitlines()]
        events=[json.loads(line) for line in (out/"events.jsonl").read_text().splitlines()]
        with (out/"survey.csv").open() as f:samples=list(csv.DictReader(f))
        require([r["command"] for r in rows]==["forward"]*3+["reverse"]*(cycle-3),"Unexpected cycle sequence")
        require(len(scans)==len(samples)==cycle+1 and [s["cycle"] for s in scans]==list(range(cycle+1)),"Endpoint sequence mismatch")
        require(all(b["stamp_ns"]>a["stamp_ns"] for a,b in zip(scans,scans[1:])),"Stale scan stamps")
        endpoints=[events[0]["xyz"]]+[r["finish_xyz"] for r in rows]
        for scan,sample,xyz in zip(scans,samples,endpoints):
            require(math.dist(scan["xyz"],xyz)<1e-8 and sample["frame"]==FRAME and
                    math.dist([float(sample[k]) for k in ("x_m","y_m","z_m")],xyz)<1e-8 and
                    math.isclose(float(sample["synthetic_index"]),field_index(*xyz[:2]),abs_tol=1e-12),"Sensor evidence not linked to verified endpoint")
        require(all(r["lifts"]==r["placements"]==4 for r in rows),"Incomplete foot placement")
        holds=[e for e in events if e["event"]=="stopped"]
        require([e["cycles"] for e in holds]==list(range(2,cycle+1)) and all(e["hold"]["duration_s"]>=10. for e in holds),"Stable standing holds missing")
        require(float(samples[3]["synthetic_index"])>float(samples[0]["synthetic_index"])+.12 and
                float(samples[-1]["synthetic_index"])<float(samples[3]["synthetic_index"]),"Synthetic survey trend invalid")
        require(home_error<=.075 and outbound>=.225,"Return not verified")
        summary={"status":"pass","scope":"ideal static CPU range model, simulator-truth pose, straight waypoints only; synthetic survey",
                 "cycles":cycle,"outbound_m":outbound,"home_error_m":home_error,
                 "initial_front_range_m":initial_range,"inspection_front_range_m":end_range,
                 "survey_samples":len(samples),"occupied_cells":n["grid"].count(100),
                 "blocked_waypoint":True,"blocked_cycle":True,"watchdog_stop":True,"stable_return":True}
        (out/"navigation_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        print(f"PASS: supervised return within {home_error*100:.1f} cm of start; {len(samples)} position-linked scans and survey samples; stable standing.",flush=True)
    finally:
        d.send();d.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
