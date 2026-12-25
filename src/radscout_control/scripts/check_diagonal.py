#!/usr/bin/env python3
"""Simulation-only qualification of unsupported alternating diagonal lifts."""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import SingleThreadedExecutor
from ament_index_python.packages import get_package_share_directory
import xacro

from check_balance import BalanceMonitor, main, pause
from check_fixture import FixtureCheck
from check_step import supported_pose, guard, run_stage, observation
from teleop_operator import verify_release_bridge, arm_and_settle, native_pose, hold_standing
from leg_kinematics import LEGS, JOINTS, load_geometries
from quasistatic_step import mass_properties, com_body, world_point, margin
from diagonal_core import plan_diagonal, lift_evidence, LiftWindow, HOLD_S, PAIRS, SWING_DURATION_S, PULSE_S, FORWARD_STEP_M, forward_placement, forward_world_result


class DiagonalMonitor(BalanceMonitor):
    scope="diagonal"


def trial(args,transient=False,forward=False):
    hold_s=PULSE_S if transient or forward else HOLD_S
    scope=("unsupported forward diagonal step" if forward else
           "unsupported stationary transient diagonal transfer" if transient else "unsupported stationary sustained diagonal lift")
    parent=Path("log/radscout-diagonal-forward" if forward else
                "log/radscout-diagonal-pulse" if transient else "log/radscout-diagonal");parent.mkdir(parents=True,exist_ok=True)
    out=args.report_dir or Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    out.mkdir(parents=True,exist_ok=True)
    if any((out/p).exists() for p in ("summary.json","failure.json","arming.jsonl","stages.jsonl","lifts.jsonl","plan.json","placements.jsonl")):
        raise SystemExit("Refusing to overwrite prior diagonal support evidence")
    print(f"Diagonal evidence directory: {out.resolve()}",flush=True)
    print(f"Qualification: {scope}; measured clearance duration {hold_s:.2f} simulated s.",flush=True)
    def log(name,data):
        with (out/name).open("a") as f:
            f.write(json.dumps(data,allow_nan=False)+"\n")
    share=Path(get_package_share_directory("radscout_description"))
    nominal=json.loads((share/"config/nominal_pose.json").read_text())["joint_positions"]
    root=ET.fromstring(xacro.process_file(str(share/"urdf/radscout.urdf.xacro")).toxml())
    g,m=load_geometries(root),mass_properties(root)
    stages=plan_diagonal(g,m,nominal,FORWARD_STEP_M if forward else 0.)
    plan=[{"label":s.label,"swing":s.swing,"support":s.support,"body":s.body,"feet":s.feet,
           "max_planned_line_error_m":s.max_line_error_m,"min_four_foot_margin_m":s.min_four_foot_margin_m,
           "peak_joint_rad_s":s.peak_joint_rad_s,"duration_s":s.points[-1][0]} for s in stages]
    (out/"plan.json").write_text(json.dumps(plan,indent=2)+"\n")
    print(f"PASS: validated eight stages, centred COM on each diagonal support segment; 25 mm planned paired lift; {SWING_DURATION_S:.2f} s rise/lower.",flush=True)
    rclpy.init()
    monitor=DiagonalMonitor()
    if forward:monitor.scope="diagonal_forward"
    executor=SingleThreadedExecutor()
    executor.add_node(monitor)
    worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
    stream=monitor.buffer
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream))
    released=False
    try:
        monitor.wait_sensor()
        node.verify_controllers()
        supported_pose(stream)
        node.move(nominal,"supported nominal pose")
        verify_release_bridge(monitor)
        released=True
        arm_and_settle(node,monitor,nominal,log)
        # Unlike stationary balance, two-foot qualification requires streamed
        # contact evidence. No native endpoint-only fallback.
        monitor.contacts.wait(LEGS,time.monotonic(),timeout=12.)
        monitor.contact_source="ros_stream"

        def check_pose(pose,legs):
            imu=monitor.guard_sample(pose)
            if max(map(abs,imu.rpy[:2]))>.12:
                raise RuntimeError("Body attitude exceeded diagonal motion limit")
            monitor.contacts.guard_support(legs)
            return imu

        def contacts(legs=LEGS):
            monitor.contacts.wait(legs,time.monotonic())
            pose=guard(stream,radius=.075,yaw_limit=.08)
            check_pose(pose,legs)
            monitor.contact_last={"feet":list(legs),"sim_stamp_ns":pose.stamp_ns}

        monitor.phase="INITIAL FOUR-FOOT HOLD"
        reference,initial_hold=hold_standing(node,stream,nominal,contacts,native_pose(stream),
                                             extra_guard=lambda pose:check_pose(pose,LEGS))
        monitor.reference=reference[0]
        _,_,foot_reference,_,_=observation(node,stream,g,m,radius=.075,yaw_limit=.08)
        results=[]
        placements=[]
        all_stage_rows=[]
        pair_reference=foot_reference

        def execute(stage):
            monitor.phase=stage.label
            required=stage.support if stage.kind in ("lift","lower") else LEGS
            contacts(required)
            poses=[];imus=[]
            def action_guard(pose):
                imu=check_pose(pose,required)
                if not imus or imu.stamp_ns>imus[-1]["stamp_ns"]:
                    imus.append(dict(monitor.latest))
            tracking=None
            try:
                tracking=run_stage(node,stream,stage,poses,radius=.075,yaw_limit=.08,extra_guard=action_guard)
            finally:
                row={"stage":stage.label,"required_support":required,"tracking_error_rad":tracking,
                     "pose_samples":poses,"imu_samples":imus}
                log("stages.jsonl",row);all_stage_rows.append(row)

        def paired_hold(stage):
            monitor.phase="HOLD — "+" + ".join(l.upper() for l in stage.swing)+" lifted"
            contacts(stage.support)
            window=LiftWindow(hold_s)
            previous=-1
            joint_previous=-1
            deadline=time.monotonic()+15.
            while True:
                if time.monotonic()>deadline:
                    raise RuntimeError("Paired support hold deadline")
                q,joint_stamp=node.fresh_state(joint_previous)
                pose=guard(stream,previous,radius=.075,yaw_limit=.08)
                imu=check_pose(pose,stage.support)
                if abs(pose.stamp_ns-joint_stamp)>250_000_000:
                    raise RuntimeError("Unsynchronised diagonal pose and measured joints")
                feet={l:world_point(g[l].forward([q[n] for n in g[l].names]),pose.xyz,pose.rpy) for l in LEGS}
                com=world_point(com_body(g,m,q),pose.xyz,pose.rpy)
                status=monitor.contacts.snapshot()
                try:
                    evidence=lift_evidence(stage,feet,com,pair_reference,status,imu.rpy,imu.gyro)
                    if forward and evidence["support_foot_drift_m"]>.012:
                        raise RuntimeError("Forward diagonal support feet drifted more than 12 mm")
                except RuntimeError as exc:
                    log("lifts.jsonl",{"stamp_ns":pose.stamp_ns,"status":"fail","reason":str(exc),
                        "pair":stage.swing,"xyz":pose.xyz,"imu_rpy":imu.rpy,"gyro_rad_s":imu.gyro,
                        "joint_stamp_ns":joint_stamp,"imu_stamp_ns":imu.stamp_ns,"measured_joints":q,
                        "estimated_feet_m":feet,"estimated_com_m":com,"contacts":status})
                    raise
                error=max(abs(q[n]-v) for n,v in zip(JOINTS,stage.points[-1][1]))
                if error>.08:
                    raise RuntimeError("Paired lift joint tracking error")
                row={"pair":stage.swing,"xyz":pose.xyz,"imu_rpy":imu.rpy,"gyro_rad_s":imu.gyro,
                     "joint_stamp_ns":joint_stamp,"imu_stamp_ns":imu.stamp_ns,"joint_error_rad":error,
                     "estimated_feet_m":feet,"estimated_com_m":com,**evidence}
                elapsed=window.record(pose.stamp_ns,row)
                log("lifts.jsonl",window.rows[-1])
                monitor.contact_last={"feet":list(stage.support),"sim_stamp_ns":pose.stamp_ns}
                previous=pose.stamp_ns;joint_previous=joint_stamp
                if elapsed>=hold_s and len(window.rows)>=5:
                    break
                time.sleep(.035)
            result={"lifted":stage.swing,"supported":stage.support,**window.summary()}
            print(f"PASS: {stage.label}; both feet estimated clearance >= {result['min_clearance_m']*1000:.1f} mm; "
                  f"two named support contacts; {result['observations']} samples over {result['hold_sim_s']:.2f} simulated s.",flush=True)
            return result

        for stage in stages:
            if stage.kind=="align":
                if forward:
                    contacts()
                    _,_,pair_reference,_,_=observation(node,stream,g,m,radius=.075,yaw_limit=.08)
                else:
                    pair_reference=foot_reference
            execute(stage)
            if stage.kind=="lift":
                results.append(paired_hold(stage))
            if stage.kind in ("lower","centre"):
                contacts()
                xyz,rpy,feet,com,q=observation(node,stream,g,m,radius=.075,yaw_limit=.08)
                if margin(com,[feet[l] for l in LEGS])<.035:
                    raise RuntimeError("Four-foot recovery COM margin too small")
                if not forward and max(math.dist(feet[l],foot_reference[l]) for l in LEGS)>.025:
                    raise RuntimeError("Excess estimated foot drift after paired lift")
                if forward and stage.kind=="lower":
                    try:
                        measured=forward_placement(stage,feet,pair_reference)
                    except RuntimeError as exc:
                        log("placements.jsonl",{"stage":stage.label,"status":"fail","reason":str(exc),
                            "measured_feet_m":feet,"reference_feet_m":pair_reference,"xyz":xyz,"rpy":rpy})
                        raise
                    placements.append({"pair":stage.swing,**measured})
                    log("placements.jsonl",{"stage":stage.label,"status":"pass","measured_feet_m":feet,
                        "reference_feet_m":pair_reference,"xyz":xyz,"rpy":rpy,**measured})
                    print(f"PASS: {stage.label}; measured advances "+", ".join(
                        f"{l.upper()} {v*1000:.1f} mm" for l,v in measured["advance_m"].items())+
                        "; all four contacts.",flush=True)
                if stage.kind=="centre":
                    centre=native_pose(stream)
                    if forward:
                        # Verify actual body stays within the commanded forward envelope.
                        expected=stage.body[0]
                        if abs(centre[0][0]-reference[0][0]-expected)>.015 or abs(centre[0][1]-reference[0][1])>.012 or abs(centre[1]-reference[1])>.035:
                            raise RuntimeError("Native body pose outside forward recovery envelope")
                        target=dict(zip(JOINTS,stage.points[-1][1]))
                    else:
                        if math.dist(centre[0],reference[0])>.025 or abs(centre[1]-reference[1])>.035:
                            raise RuntimeError("Native body drift after recovery")
                        target=nominal
                    if max(abs(q[n]-target[n]) for n in JOINTS)>.08:
                        raise RuntimeError("Recovery joint return failed")
                    print(f"PASS: {stage.label}; four foot contacts and {'planned stance' if forward else 'nominal stance'} restored.",flush=True)
        if [tuple(r["lifted"]) for r in results]!=list(PAIRS):
            raise RuntimeError("Both distinct diagonal pairs must pass")
        monitor.phase="FINAL FOUR-FOOT HOLD"
        finish,held=hold_standing(node,stream,nominal,contacts,native_pose(stream),
                                 extra_guard=lambda pose:check_pose(pose,LEGS))
        world_result={}
        if forward:
            if [tuple(p["pair"]) for p in placements]!=list(PAIRS):
                raise RuntimeError("Both diagonal pair placements must pass")
            world_result=forward_world_result(reference,finish)
            _,_,final_feet,_,_=observation(node,stream,g,m,radius=.075,yaw_limit=.08)
            all_advances={l:final_feet[l][0]-foot_reference[l][0] for l in LEGS}
            if any(not .012<=v<=.035 for v in all_advances.values()):
                raise RuntimeError(f"All four feet must finish ahead of start: {all_advances}")
            if any(abs(final_feet[l][1]-foot_reference[l][1])>.012 for l in LEGS):
                raise RuntimeError("Final estimated foot lateral drift exceeds bound")
            world_result["final_estimated_foot_advance_m"]=all_advances
            print(f"PASS: native world advance={world_result['native_forward_m']*1000:.1f} mm; "
                  f"lateral drift={world_result['native_lateral_m']*1000:+.1f} mm; 10 s standing hold verified.",flush=True)
        elif math.dist(finish[0],reference[0])>.025 or abs(finish[1]-reference[1])>.035:
            raise RuntimeError("Final native body drift outside stationary trial limit")
        summary={"status":"pass","scope":scope+"; not dynamic trot","required_hold_sim_s":hold_s,
                 "diagonal_lifts":results,"initial_hold":initial_hold,"final_hold":held,
                 "native_body_drift_m":math.dist(finish[0],reference[0]),
                 "native_heading_change_rad":finish[1]-reference[1],
                 "max_sampled_tilt_rad":max(abs(v) for r in all_stage_rows for s in r["imu_samples"] for v in s["imu_rpy"][:2]),
                 "pose_stream":stream.diagnostics(),"contact_source":"ros_stream","placements":placements,**world_result}
        (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        monitor.phase=("COMPLETE — forward travel and stable stand verified" if forward else
                       "COMPLETE — transient diagonal pairs and stable stand" if transient else
                       "COMPLETE — both sustained diagonals and 10 s standing hold verified")
        monitor.publish()
        print("PASS: RadScout unsupported single-cycle forward diagonal step." if forward else
              "PASS: RadScout transient diagonal-pair transfer qualification (stationary)." if transient else
              "PASS: RadScout unsupported diagonal-pair lift qualification (stationary).",flush=True)
        time.sleep(.6)
        return 0
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        monitor.phase="FAILED — "+str(exc)
        monitor.publish()
        (out/"failure.json").write_text(json.dumps({"status":"fail","reason":str(exc),
            "last_sample":monitor.latest,"contacts":monitor.contacts.snapshot(),"pose_stream":stream.diagnostics()},indent=2)+"\n")
        print(f"FAIL: {exc}",flush=True)
        if released:pause()
        return 1
    except KeyboardInterrupt:
        if released:pause()
        return 130
    finally:
        node.destroy_node()
        executor.shutdown(timeout_sec=5.)
        worker.join(timeout=5.)
        monitor.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main(trial_fn=trial,description=__doc__))
