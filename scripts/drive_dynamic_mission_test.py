#!/usr/bin/env python3
"""Combined live qualification through the mission service interface, no direct motion publisher."""
import csv
import json
import math
from pathlib import Path
import sys
import rclpy
from drive_mission_test import Tester,require
from navigation_core import BEAMS,HOME_TOL,SAFE_GOAL
from dynamic_navigation_core import WAYPOINT_BRAKE,GOAL_TOL
from survey_core import field_index

def read_rows(path):return [json.loads(x) for x in path.read_text().splitlines()]

def main():
    out=Path(sys.argv[1]);rclpy.init();d=Tester(dynamic=True)
    def running(phase,mission,minimum=0.):
        return d.await_(lambda s,t:s.get("state")==phase and s.get("mission_id")==mission and
            t.get("state")=="RUNNING" and t.get("metrics",{}).get("session_sim_s",0)>=minimum)
    try:
        d.await_(lambda s,t:s.get("state")=="IDLE" and t.get("state")=="SUPPORTED" and
            s.get("supervision_live") and s.get("telemetry_live"))
        d.call("start_blocked");d.state("BLOCKED",1);initial=d.corroborate(0)
        require(d.status["detail"]=="Obstacle in planned corridor" and .74<initial["ranges"][BEAMS//2]<.82,
                "Blocked waypoint not refused using observed map")
        d.prove_idle("BLOCKED",0);print("PASS: blocked goal, zero dynamic segments.",flush=True)
        d.call("start");running("OUTBOUND",2,1.5);d.call("pause");d.state("PAUSED",2)
        d.corroborate(1);d.prove_idle("PAUSED",1);print("PASS: mid-motion pause ramp and standing.",flush=True)
        d.call("resume");d.state("DWELL",2);arrival=d.corroborate(d.status["cycles"])
        require(math.dist(arrival["xyz"][:2],SAFE_GOAL)<=GOAL_TOL,"Inspection waypoint not reached")
        d.state("COMPLETE",2);nominal=dict(d.status);count=nominal["cycles"];d.corroborate(count)
        require(nominal["dwell_sim_s"]>=5. and nominal["home_error_m"]<=HOME_TOL,"Inspection dwell or return invalid")
        rows=read_rows(out/"sessions.jsonl");mission_rows=rows[:count]
        # Each planned brake may perform at most one same-direction correction.
        # Pause and resume remain independently witnessed; no unexpected stop can restart.
        dirs=[r["initial_request"] for r in mission_rows]
        require(3<=len(dirs)<=5 and dirs[:2]==["forward","forward"] and dirs[-1]=="reverse" and
                dirs.count("forward") in (2,3) and dirs==sorted(dirs),
                "Unexpected nominal segment order or count")
        require(mission_rows[0]["stop_reason"]=="Neutral command" and all(r["stop_reason"]==WAYPOINT_BRAKE for r in mission_rows[1:]),
                "Independent waypoint braking not established")
        travel=sum(abs(r["forward_m"]) for r in mission_rows);active=sum(r["sim_s"] for r in mission_rows)
        require(travel/active>=.012,"Dynamic mission active speed below 1.2 cm/s")
        print(f"PASS: dynamic inspection at {nominal['outbound_m']:.3f} m, dwell {nominal['dwell_sim_s']:.2f} s, home error {nominal['home_error_m']:.3f} m, active {travel/active:.4f} m/s.",flush=True)
        # Abort while well into a second outbound segment, before waypoint braking.
        d.call("start")
        d.await_(lambda s,t:s.get("state")=="OUTBOUND" and s.get("mission_id")==3 and
            t.get("state")=="RUNNING" and (t.get("xyz") or [-1])[0]>=.12)
        d.call("abort");d.state("ABORTED",3)
        aborted=d.status["cycles"];d.corroborate(aborted);d.prove_idle("ABORTED",aborted)
        require(aborted==count+1,"Unexpected motion after abort")
        print("PASS: explicit abort ramp and no restart.",flush=True)
        d.call("return_home");running("RETURN",3)
        d.state("ABORTED",3,heartbeat=False)
        lost=d.status["cycles"];d.corroborate(lost);d.prove_idle("ABORTED",lost)
        require(lost==aborted+1,"Unexpected motion after supervision loss")
        print("PASS: heartbeat loss, stable stop, no restart on reconnect.",flush=True)
        d.call("return_home");d.state("COMPLETE",3);final=dict(d.status);total=final["cycles"];d.corroborate(total)
        require(final["home_error_m"]<=HOME_TOL,"Explicit return not verified")
        ref=d.drive["xyz"];stamp=d.drive["pose_stamp_ns"]
        def hold(s,t):
            require(s["state"]=="COMPLETE" and t["state"]=="STOPPED" and math.dist(t["xyz"],ref)<.015,"Final standing drift")
            return t["pose_stamp_ns"]-stamp>=10_000_000_000
        d.await_(hold,timeout=90)
        sessions=read_rows(out/"sessions.jsonl");scans=read_rows(out/"navigation.jsonl");events=read_rows(out/"mission_events.jsonl")
        with (out/"survey.csv").open() as f:samples=list(csv.DictReader(f))
        require(len(sessions)==total and len(samples)==len(scans)==total+1,"Incomplete endpoint evidence")
        for i,(scan,sample) in enumerate(zip(scans,samples)):
            require(scan["cycle"]==int(sample["cycle"])==i and math.dist(scan["xyz"],[float(sample[k]) for k in ("x_m","y_m","z_m")])<1e-8
                    and abs(float(sample["synthetic_index"])-field_index(*scan["xyz"][:2]))<1e-12,"Invalid scan/survey correspondence")
        require(all(s["max_tracking_error_rad"]<=.20 and s["max_joint_pose_skew_s"]<=.025001 and s["hold"]["duration_s"]>=2 for s in sessions),
                "Tracking, timing or standing qualification violated")
        require(any(e["state"]=="ABORTING" and "Supervision" in e.get("detail","") for e in events),"No supervision loss evidence")
        require(float(samples[nominal["arrival_cycle"]]["synthetic_index"])>float(samples[0]["synthetic_index"])+.12,"Synthetic inspection index did not rise")
        summary={"status":"pass","mobility":"dynamic","inspection":nominal,"recovery":final,
                 "segments":total,"survey_samples":len(samples),"active_mps":travel/active,"active_sim_s":active,
                 "native_travel_m":travel,"final_hold_sim_s":(d.drive["pose_stamp_ns"]-stamp)/1e9,
                 "scope":"static ideal CPU range and synthetic relative index; simulation only"}
        (out/"mission_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        print(f"PASS: dynamic mission; {total} verified segments, {len(samples)} mapped survey samples, 10 s final standing.",flush=True)
    finally:
        d.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
