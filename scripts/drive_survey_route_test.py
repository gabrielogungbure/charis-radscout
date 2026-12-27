#!/usr/bin/env python3
"""Live multi-waypoint survey qualification through the mission services."""
import csv
import json
import math
from pathlib import Path
import sys
import rclpy
from drive_mission_test import Tester,require
from route_core import ROUTE_POINTS
from dynamic_navigation_core import GOAL_TOL, WAYPOINT_BRAKE
from navigation_core import HOME_TOL, BEAMS
from survey_core import HIGH_INDEX, field_index

def rows(p):return [json.loads(x) for x in p.read_text().splitlines()]

class RouteTester(Tester):
    def await_(self,predicate,timeout=170,heartbeat=True):
        def checked(s,t):
            if s.get("mission_id",0)>1 and s.get("state")=="BLOCKED":
                raise RuntimeError(f"Survey route blocked: {s}; drive={t.get('detail')}")
            return predicate(s,t)
        return super().await_(checked,timeout=timeout,heartbeat=heartbeat)

def main():
    out=Path(sys.argv[1]);rclpy.init();d=RouteTester(dynamic=True)
    # Test abort and lease loss autonomously, not by publishing direct motion.
    def running(mission,wp,min_t=0.):
        return d.await_(lambda s,t:s.get("mission_id")==mission and s.get("waypoint")==wp and
                        s.get("state")=="OUTBOUND" and t.get("state")=="RUNNING" and
                        t.get("metrics",{}).get("session_sim_s",0)>=min_t)
    def at_wp(wp):
        d.await_(lambda s,t:s.get("mission_id")==2 and s.get("state")=="DWELL" and s.get("waypoint")==wp)
        return d.corroborate(d.status["cycles"])
    try:
        d.await_(lambda s,t:s.get("state")=="IDLE" and t.get("state")=="SUPPORTED" and
                 s.get("supervision_live") and s.get("telemetry_live"))
        d.call("start_blocked");d.state("BLOCKED",1);initial=d.corroborate(0)
        require(d.status["detail"]=="Obstacle in planned corridor" and .74<initial["ranges"][BEAMS//2]<.82,"Blocked waypoint not refused")
        d.prove_idle("BLOCKED",0);print("PASS: blocked route; no walking segment admitted.",flush=True)
        d.call("start");running(2,1,1.0);d.call("pause");d.state("PAUSED",2);d.corroborate(1)
        d.prove_idle("PAUSED",1);d.call("resume");print("PASS: mid-route pause, stable stand, explicit resume.",flush=True)
        a=at_wp(1);require(math.dist(a["xyz"][:2],ROUTE_POINTS[0])<=GOAL_TOL,"Waypoint 1 not reached")
        print(f"PASS: WP1 observed endpoint X={a['xyz'][0]:.3f} m.",flush=True)
        b=at_wp(2);require(math.dist(b["xyz"][:2],ROUTE_POINTS[1])<=GOAL_TOL and b["cycle"]>a["cycle"],"Waypoint 2 not reached independently")
        print(f"PASS: WP2 observed endpoint X={b['xyz'][0]:.3f} m.",flush=True)
        d.state("COMPLETE",2);nominal=dict(d.status);count=nominal["cycles"];home=d.corroborate(count)
        ck=nominal["checkpoints"]
        require(len(ck)==2 and [r["waypoint"] for r in ck]==[1,2] and
                [r["cycle"] for r in ck]==[a["cycle"],b["cycle"]] and
                all(r["dwell_sim_s"]>=5. for r in ck) and
                ck[1]["index"]>ck[0]["index"]+.08 and ck[1]["band"]=="HIGH" and ck[1]["index"]>=HIGH_INDEX and
                nominal["home_error_m"]<=HOME_TOL,"Survey dwell, hotspot or return invalid")
        print(f"PASS: two verified survey stations; index {ck[0]['index']:.3f} → {ck[1]['index']:.3f} (HIGH), home error {nominal['home_error_m']*100:.1f} cm.",flush=True)
        # After the first waypoint, abort the next leg and explicitly recover;
        # the lease loss test verifies no automatic restart on reconnect.
        d.call("start");running(3,2);d.call("abort");d.state("ABORTED",3)
        aborted=d.status["cycles"];d.corroborate(aborted);d.prove_idle("ABORTED",aborted)
        require(math.dist(d.drive["xyz"][:2],nominal["home"])>HOME_TOL,"Abort scenario did not leave home tolerance")
        d.call("return_home")
        d.await_(lambda s,t:s.get("state")=="RETURN" and t.get("state")=="RUNNING")
        d.state("ABORTED",3,heartbeat=False);lost=d.status["cycles"];d.corroborate(lost);d.prove_idle("ABORTED",lost)
        require(lost==aborted+1,"Unexpected motion after lease loss")
        d.call("return_home");d.state("COMPLETE",3);final=dict(d.status);total=final["cycles"];d.corroborate(total)
        ref=d.drive["xyz"];stamp=d.drive["pose_stamp_ns"]
        def hold(s,t):
            require(s["state"]=="COMPLETE" and t["state"]=="STOPPED" and math.dist(t["xyz"],ref)<.015,"Final standing drift")
            return t["pose_stamp_ns"]-stamp>=10_000_000_000
        d.await_(hold,timeout=90)
        sessions=rows(out/"sessions.jsonl");scans=rows(out/"navigation.jsonl");events=rows(out/"mission_events.jsonl")
        with (out/"survey.csv").open() as f:samples=list(csv.DictReader(f))
        require(len(sessions)==total and len(samples)==len(scans)==total+1,"Missing evidence")
        for i,(scan,sample) in enumerate(zip(scans,samples)):
            require(scan["cycle"]==int(sample["cycle"])==i and math.dist(scan["xyz"],[float(sample[k]) for k in ("x_m","y_m","z_m")])<1e-8 and
                    abs(float(sample["synthetic_index"])-field_index(*scan["xyz"][:2]))<1e-12,"Survey sample not pose-linked")
        for i,(r,checkpoint) in enumerate(zip((a,b),ck)):
            sess=sessions[r["cycle"]-1];sample=samples[r["cycle"]]
            require(sess["route_target"]==f"wp{i+1}" and sess["stop_reason"]==WAYPOINT_BRAKE and
                    tuple(sess["route_goal"])==ROUTE_POINTS[i] and float(sample["synthetic_index"])==checkpoint["index"],
                    "Waypoint did not use independent drive-side braking and verified sample")
        require(sessions[count-1]["route_target"]=="home" and final["home_error_m"]<=HOME_TOL and
                all(r["max_tracking_error_rad"]<=.20 and r["max_joint_pose_skew_s"]<=.025001 and r["hold"]["duration_s"]>=2 for r in sessions),
                "Drive bounds or final home verification violated")
        require(any(e["state"]=="ABORTING" and "Supervision" in e.get("detail","") for e in events),"No supervision-loss evidence")
        # No synthetic interpolation: only measured station samples and observed occupied/free cells.
        peak=max(samples,key=lambda p:float(p["synthetic_index"]))
        summary={"status":"pass","mobility":"survey","inspection":nominal,"recovery":final,"segments":total,
                 "waypoints":ck,"survey_samples":len(samples),"peak_sample":peak,
                 "observed_cells":sum(v!=-1 for v in scans[-1]["grid"]),"occupied_cells":scans[-1]["grid"].count(100),
                 "final_hold_sim_s":(d.drive["pose_stamp_ns"]-stamp)/1e9,
                 "scope":"straight flat static corridor; ideal CPU planar scan, dimensionless synthetic index; cosmetic industrial shell"}
        (out/"mission_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        print(f"PASS: abort and lost supervision recovery; {total} segments, {len(samples)} pose-linked samples, 10 s stable standing.",flush=True)
    finally:
        d.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
