#!/usr/bin/env python3
"""Automated out-and-back synthetic survey using the normal bounded drive interface."""
import csv
import json
import math
from pathlib import Path
import sys
import rclpy
from drive_teleop_test import Driver
from survey_core import FRAME, field_index

def require(ok,reason):
    if not ok:
        raise RuntimeError(reason)

def main():
    out=Path(sys.argv[1])
    rclpy.init()
    d=Driver()
    try:
        d.await_state(lambda s:s.get("state")=="SUPPORTED",timeout=150)
        d.call(d.enable)
        d.await_state(lambda s:s.get("state")=="READY" and (s.get("survey") or {}).get("samples")==1)
        d.neutral()
        d.drive("forward","fast")
        d.await_state(lambda s:s.get("state")=="RUNNING" and s.get("cycles")==1 and s.get("executing_cycle")==2,motion="forward",speed="fast")
        d.stopped(2,publish=False)
        require(d.data["stop_reason"]=="Command timeout","Survey drive watchdog did not stop")
        print("PASS: two continuous forward cycles and verified watchdog stop.",flush=True)
        d.neutral();d.drive("forward","fast");d.stopped(3)
        d.neutral();d.drive("reverse","fast");d.call(d.stop);d.stopped(4,publish=False)
        require(d.data["stop_reason"]=="Operator stop","Survey return stop reason incorrect")
        rows=[json.loads(x) for x in (out/"cycles.jsonl").read_text().splitlines()]
        events=[json.loads(x) for x in (out/"events.jsonl").read_text().splitlines()]
        with (out/"survey.csv").open() as f:samples=list(csv.DictReader(f))
        require([r["command"] for r in rows]==["forward"]*3+["reverse"],"Unexpected mission motion sequence")
        require(len(samples)==5 and [int(s["cycle"]) for s in samples]==list(range(5)),"Missing or duplicated survey endpoints")
        stamps=[int(s["sim_stamp_ns"]) for s in samples]
        require(all(b>a>=0 for a,b in zip(stamps,stamps[1:])),"Nonadvancing survey stamps")
        xyz=lambda s:[float(s[k]) for k in ("x_m","y_m","z_m")]
        expected=[events[0]["xyz"]]+[r["finish_xyz"] for r in rows]
        for s,pose in zip(samples,expected):
            require(s["frame"]==FRAME and math.dist(xyz(s),pose)<1e-8,"Survey sample not located at verified native endpoint")
            require(math.dist(xyz(s),[float(s[k]) for k in ("pose_x_m","pose_y_m","pose_z_m")])<=.015,"Survey pose not corroborated")
            require(math.isclose(float(s["synthetic_index"]),field_index(*xyz(s)[:2]),abs_tol=1e-12),"Synthetic field mismatch")
        values=[float(s["synthetic_index"]) for s in samples]
        travel=expected[3][0]-expected[0][0]
        require(travel>=.18 and expected[3][0]-expected[4][0]>=.04,"Out-and-return physical displacement not verified")
        require(all(b>a for a,b in zip(values[:3],values[1:4])) and values[4]<values[3],"Synthetic survey readings did not follow known test field")
        require(values[3]-values[0]>=.12,"Survey failed to approach synthetic source")
        require(all(r["lifts"]==r["placements"]==4 for r in rows),"Foot placements incomplete")
        holds=[e for e in events if e["event"]=="stopped"]
        require([e["cycles"] for e in holds]==[2,3,4] and all(e["hold"]["duration_s"]>=10. for e in holds),"Standing verification incomplete")
        survey=d.data.get("survey") or {}
        require(survey.get("samples")==5 and math.isclose(survey["peak_index"],max(values),abs_tol=1e-12),"Survey dashboard and CSV mismatch")
        summary={"status":"pass","scope":"supervised simulation-only synthetic survey; not a radiation dose measurement",
                 "cycles":4,"survey_samples":5,"outbound_native_m":travel,"return_native_m":expected[3][0]-expected[4][0],
                 "initial_index":values[0],"peak_index":max(values),"return_index":values[4],"standing_holds":len(holds)}
        (out/"inspection_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        print(f"PASS: verified inspection motion, 5 position-linked samples, outbound {travel:.3f} m; index {values[0]:.3f} to {max(values):.3f}; safe cycle-boundary stop and return.",flush=True)
    finally:
        d.send();d.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
