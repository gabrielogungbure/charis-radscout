#!/usr/bin/env python3
"""Simulation-only qualification of unsupported alternating diagonal lifts."""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException, ShutdownException
from executor_lifecycle import MonitorWorker
from ament_index_python.packages import get_package_share_directory
import xacro

from check_balance import BalanceMonitor, main, pause
from check_fixture import FixtureCheck
from check_step import supported_pose, guard, run_stage, observation
from teleop_operator import verify_release_bridge, arm_and_settle, native_pose, hold_standing
from leg_kinematics import LEGS, JOINTS, load_geometries
from quasistatic_step import mass_properties, com_body, world_point, margin
from diagonal_core import plan_diagonal, lift_evidence, LiftWindow, HOLD_S, PAIRS, SWING_DURATION_S, PULSE_S, FORWARD_STEP_M, forward_placement, forward_world_result, repeated_forward_result, REPEATED_CYCLES, REPEATED_RADIUS_M, REPEATED_RISE_S, REPEATED_LOWER_S, REPEATED_LIFT_M, LIFT_M, FAST_RECOVERY_S, BASE_TRANSFER_S, fast_timing_result, load_standard_baseline, WIDE_STEP_M, wide_motion_envelope, wide_travel_result, STANDARD_CYCLE_TRANSLATION_M, measured_timing, WIDE_MIN_PAIR_ADVANCE_M, WIDE_MIN_CYCLE_ADVANCE_M


class DiagonalMonitor(BalanceMonitor):
    scope="diagonal"


def trial(args,transient=False,forward=False,cycles=1,fast=False,wide=False):
    if cycles not in (1,REPEATED_CYCLES) or (cycles!=1 and not forward):
        raise ValueError("Only single-cycle qualification or three forward cycles supported")
    repeated=cycles==REPEATED_CYCLES
    if fast and not repeated:
        raise ValueError("Fast transfer trial requires three forward cycles")
    if wide and not (repeated and fast and forward):
        raise ValueError("Wide diagonal motion requires the repeated faster profile")
    step_m=WIDE_STEP_M if wide else FORWARD_STEP_M if forward else 0.
    radius=REPEATED_RADIUS_M if repeated else .075
    hold_s=PULSE_S if transient or forward else HOLD_S
    scope=("unsupported wider three-cycle forward diagonal step" if wide else
           "unsupported faster three-cycle forward diagonal step" if fast else
           "unsupported three-cycle forward diagonal step" if repeated else
           "unsupported forward diagonal step" if forward else
           "unsupported stationary transient diagonal transfer" if transient else "unsupported stationary sustained diagonal lift")
    parent=Path("log/radscout-diagonal-wide" if wide else
                "log/radscout-diagonal-fast" if fast else
                "log/radscout-diagonal-repeated" if repeated else
                "log/radscout-diagonal-forward" if forward else
                "log/radscout-diagonal-pulse" if transient else "log/radscout-diagonal");parent.mkdir(parents=True,exist_ok=True)
    out=args.report_dir or Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    out.mkdir(parents=True,exist_ok=True)
    if any((out/p).exists() for p in ("summary.json","failure.json","arming.jsonl","stages.jsonl","lifts.jsonl","plan.json","placements.jsonl","cycles.jsonl","cleanup.json")):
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
    stages=plan_diagonal(g,m,nominal,step_m,repeated=repeated,fast=fast)
    envelope=wide_motion_envelope(plan_diagonal(g,m,nominal,FORWARD_STEP_M,repeated=True,fast=True),stages) if wide else {}
    plan=[{"label":s.label,"swing":s.swing,"support":s.support,"body":s.body,"feet":s.feet,
           "max_planned_line_error_m":s.max_line_error_m,"min_four_foot_margin_m":s.min_four_foot_margin_m,
           "peak_joint_rad_s":s.peak_joint_rad_s,"peak_body_xy_m":s.peak_body_xy_m,"duration_s":s.points[-1][0]} for s in stages]
    baseline=None
    if fast and not wide and getattr(args,"baseline_report",None) is not None:
        try:
            baseline=load_standard_baseline(args.baseline_report,expected_plan=plan)
        except RuntimeError as exc:
            raise SystemExit(f"Baseline rejected before motion: {exc}")
        print(f"Local standard benchmark: {baseline['active_sim_s']:.2f} sim s, {baseline['verified_avg_forward_mps']*1000:.2f} mm/s ({baseline['report']}).",flush=True)
    elif fast and not wide:
        print("Benchmark: fixed headless CI reference (use --baseline-report for equivalent local GUI runs).",flush=True)
    (out/"plan.json").write_text(json.dumps(plan,indent=2)+"\n")
    print(f"PASS: validated eight stages, centred COM on each diagonal support segment; {(REPEATED_LIFT_M if repeated else LIFT_M)*1000:.0f} mm planned paired lift; {REPEATED_RISE_S if repeated else SWING_DURATION_S:.2f} s rise; {REPEATED_LOWER_S if repeated else SWING_DURATION_S:.2f} s lower.",flush=True)
    if repeated:
        print(f"Walking plan: {cycles} cycles; {cycles*step_m*1000:.0f} mm planned travel; support released once; align {BASE_TRANSFER_S:.2f} s; recenter {FAST_RECOVERY_S if fast else BASE_TRANSFER_S:.2f} s.",flush=True)
        (out/"plan.json").write_text(json.dumps({"cycles":cycles,"planned_travel_m":cycles*step_m,"four_foot_align_s":BASE_TRANSFER_S,"four_foot_recenter_s":FAST_RECOVERY_S if fast else BASE_TRANSFER_S,"relative_cycle":plan,**envelope},indent=2)+"\n")
    if wide:
        print(f"Wide planned excursion {envelope['wide_planned_peak_xy_m']*1000:.1f} mm; cycle limit {envelope['cycle_translation_limit_m']*1000:.1f} mm with unchanged planned residual allowance.",flush=True)
    rclpy.init()
    monitor=DiagonalMonitor()
    if repeated:
        monitor.scope="diagonal_wide" if wide else "diagonal_fast" if fast else "diagonal_repeated"
        monitor.walk_metrics={"completed_cycles":0,"total_cycles":cycles,"active_sim_s":0.,"verified_avg_forward_mps":None}
        monitor.arena_radius=radius
    elif forward:monitor.scope="diagonal_forward"
    executor=SingleThreadedExecutor()
    executor.add_node(monitor)
    stream=monitor.buffer
    worker=MonitorWorker(executor,rclpy.ok,stream.fail,(ExternalShutdownException,ShutdownException))
    worker.start()
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream))
    released=False
    rejected_pose=None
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
            nonlocal rejected_pose
            try:
                imu=monitor.guard_sample(pose)
                if max(map(abs,imu.rpy[:2]))>.12:
                    raise RuntimeError("Body attitude exceeded diagonal motion limit")
                monitor.contacts.guard_support(legs)
                return imu
            except RuntimeError:
                rejected_pose={"stamp_ns":pose.stamp_ns,"xyz":pose.xyz,"rpy":pose.rpy,
                    "reference_xyz":monitor.reference,"cycle_local_xy_m":math.dist(pose.xyz[:2],monitor.reference[:2]) if monitor.reference else None,
                    "translation_limit_m":monitor.translation_limit_m,
                    "contacts":monitor.contacts.snapshot()}
                raise

        def contacts(legs=LEGS):
            monitor.contacts.wait(legs,time.monotonic())
            pose=guard(stream,radius=radius,yaw_limit=.08)
            check_pose(pose,legs)
            monitor.contact_last={"feet":list(legs),"sim_stamp_ns":pose.stamp_ns}

        monitor.phase="INITIAL FOUR-FOOT HOLD"
        reference,initial_hold=hold_standing(node,stream,nominal,contacts,native_pose(stream),
                                             extra_guard=lambda pose:check_pose(pose,LEGS))
        monitor.reference=reference[0]
        _,_,foot_reference,_,_=observation(node,stream,g,m,radius=radius,yaw_limit=.08)
        results=[]
        placements=[]
        all_stage_rows=[]
        cycle_rows=[]
        overall_start=reference
        overall_feet=foot_reference
        pair_reference=foot_reference
        cycle_index=1

        def phase(label):
            return f"CYCLE {cycle_index}/{cycles} — {label}" if repeated else label

        def execute(stage):
            monitor.phase=phase(stage.label)
            required=stage.support if stage.kind in ("lift","lower") else LEGS
            contacts(required)
            poses=[];imus=[]
            def action_guard(pose):
                imu=check_pose(pose,required)
                if not imus or imu.stamp_ns>imus[-1]["stamp_ns"]:
                    imus.append(dict(monitor.latest))
            tracking=None
            try:
                tracking=run_stage(node,stream,stage,poses,radius=radius,yaw_limit=.08,extra_guard=action_guard)
            finally:
                row={"cycle":cycle_index,"stage":stage.label,"required_support":required,"tracking_error_rad":tracking,
                     "pose_samples":poses,"imu_samples":imus}
                log("stages.jsonl",row);all_stage_rows.append(row)

        def paired_hold(stage):
            monitor.phase=phase("HOLD — "+" + ".join(l.upper() for l in stage.swing)+" lifted")
            contacts(stage.support)
            window=LiftWindow(hold_s)
            previous=-1
            joint_previous=-1
            deadline=time.monotonic()+15.
            while True:
                if time.monotonic()>deadline:
                    raise RuntimeError("Paired support hold deadline")
                q,joint_stamp=node.fresh_state(joint_previous)
                pose=guard(stream,previous,radius=radius,yaw_limit=.08)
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
                    log("lifts.jsonl",{"stamp_ns":pose.stamp_ns,"status":"fail","reason":str(exc),"cycle":cycle_index,
                        "pair":stage.swing,"xyz":pose.xyz,"imu_rpy":imu.rpy,"gyro_rad_s":imu.gyro,
                        "joint_stamp_ns":joint_stamp,"imu_stamp_ns":imu.stamp_ns,"measured_joints":q,
                        "estimated_feet_m":feet,"estimated_com_m":com,"contacts":status})
                    raise
                error=max(abs(q[n]-v) for n,v in zip(JOINTS,stage.points[-1][1]))
                if error>.08:
                    raise RuntimeError("Paired lift joint tracking error")
                row={"cycle":cycle_index,"pair":stage.swing,"xyz":pose.xyz,"imu_rpy":imu.rpy,"gyro_rad_s":imu.gyro,
                     "joint_stamp_ns":joint_stamp,"imu_stamp_ns":imu.stamp_ns,"joint_error_rad":error,
                     "estimated_feet_m":feet,"estimated_com_m":com,**evidence}
                elapsed=window.record(pose.stamp_ns,row)
                log("lifts.jsonl",window.rows[-1])
                monitor.contact_last={"feet":list(stage.support),"sim_stamp_ns":pose.stamp_ns}
                previous=pose.stamp_ns;joint_previous=joint_stamp
                if elapsed>=hold_s and len(window.rows)>=5:
                    break
                time.sleep(.035)
            result={"cycle":cycle_index,"lifted":stage.swing,"supported":stage.support,**window.summary()}
            print(f"PASS: {phase(stage.label)}; both feet estimated clearance >= {result['min_clearance_m']*1000:.1f} mm; "
                  f"two named support contacts; {result['observations']} samples over {result['hold_sim_s']:.2f} simulated s.",flush=True)
            return result

        for cycle_index in range(1,cycles+1):
            if wide:monitor.translation_limit_m=envelope["cycle_translation_limit_m"]
            if repeated:
                monitor.reference=reference[0]
                contacts()
                _,_,foot_reference,_,q0=observation(node,stream,g,m,radius=radius,yaw_limit=.08)
                if max(abs(q0[n]-nominal[n]) for n in JOINTS)>.08:
                    raise RuntimeError("Cycle must start from recovered nominal joint stance")
                start_stamp=stream.fresh(require_clock=True).stamp_ns
                wall_start=time.monotonic()
                print(f"Cycle {cycle_index}/{cycles}: starting unsupported diagonal sequence.",flush=True)
            for stage in stages:
                if stage.kind=="align":
                    if forward:
                        contacts()
                        _,_,pair_reference,_,_=observation(node,stream,g,m,radius=radius,yaw_limit=.08)
                    else:
                        pair_reference=foot_reference
                execute(stage)
                if stage.kind=="lift":
                    results.append(paired_hold(stage))
                if stage.kind in ("lower","centre"):
                    contacts()
                    xyz,rpy,feet,com,q=observation(node,stream,g,m,radius=radius,yaw_limit=.08)
                    if margin(com,[feet[l] for l in LEGS])<.035:
                        raise RuntimeError("Four-foot recovery COM margin too small")
                    if not forward and max(math.dist(feet[l],foot_reference[l]) for l in LEGS)>.025:
                        raise RuntimeError("Excess estimated foot drift after paired lift")
                    if forward and stage.kind=="lower":
                        try:
                            measured=forward_placement(stage,feet,pair_reference)
                            if wide and any(v<WIDE_MIN_PAIR_ADVANCE_M for v in measured["advance_m"].values()):
                                raise RuntimeError("Wide pair advance below 20 mm")
                        except RuntimeError as exc:
                            log("placements.jsonl",{"cycle":cycle_index,"stage":stage.label,"status":"fail","reason":str(exc),
                                "measured_feet_m":feet,"reference_feet_m":pair_reference,"xyz":xyz,"rpy":rpy})
                            raise
                        placements.append({"cycle":cycle_index,"pair":stage.swing,**measured})
                        log("placements.jsonl",{"cycle":cycle_index,"stage":stage.label,"status":"pass","measured_feet_m":feet,
                            "reference_feet_m":pair_reference,"xyz":xyz,"rpy":rpy,**measured})
                        print(f"PASS: {phase(stage.label)}; measured advances "+", ".join(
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
                        print(f"PASS: {phase(stage.label)}; four foot contacts and {'planned stance' if forward else 'nominal stance'} restored.",flush=True)
            if repeated:
                # Last centre is an independently queried native model endpoint.
                cycle_finish=centre
                world=forward_world_result(reference,cycle_finish)
                if wide and world["native_forward_m"]<WIDE_MIN_CYCLE_ADVANCE_M:
                    raise RuntimeError("Wide cycle native body advance below 22 mm")
                _,_,end_feet,_,_=observation(node,stream,g,m,radius=radius,yaw_limit=.08)
                advances={l:end_feet[l][0]-foot_reference[l][0] for l in LEGS}
                if any(not (WIDE_MIN_PAIR_ADVANCE_M if wide else .012)<=v<=.035 for v in advances.values()) or any(
                    abs(end_feet[l][1]-foot_reference[l][1])>.012 for l in LEGS):
                    raise RuntimeError(f"Cycle {cycle_index}: all four feet must advance within bounds: {advances}")
                cycle_lifts=[r for r in results if r["cycle"]==cycle_index]
                cycle_places=[r for r in placements if r["cycle"]==cycle_index]
                if [tuple(r["lifted"]) for r in cycle_lifts]!=list(PAIRS) or [tuple(r["pair"]) for r in cycle_places]!=list(PAIRS):
                    raise RuntimeError("Both diagonal lifts and placements must pass in each cycle")
                elapsed=(stream.fresh(require_clock=True).stamp_ns-start_stamp)/1e9
                if elapsed<=0:
                    raise RuntimeError("Nonadvancing cycle simulation time")
                row={"cycle":cycle_index,"native_start":reference,"native_finish":cycle_finish,
                     "estimated_foot_advances_m":advances,"active_sim_s":elapsed,
                     "active_wall_s":time.monotonic()-wall_start,**world}
                cycle_rows.append(row)
                log("cycles.jsonl",row)
                print(f"PASS: cycle {cycle_index}/{cycles}; native advance={world['native_forward_m']*1000:.1f} mm; "
                      f"cumulative={(cycle_finish[0][0]-overall_start[0][0])*1000:.1f} mm.",flush=True)
                active=sum(c["active_sim_s"] for c in cycle_rows)
                monitor.walk_metrics={"completed_cycles":cycle_index,"total_cycles":cycles,"active_sim_s":active,
                    "verified_avg_forward_mps":sum(c["native_forward_m"] for c in cycle_rows)/active}
                reference=cycle_finish
                monitor.reference=reference[0]
        if [tuple(r["lifted"]) for r in results]!=list(PAIRS)*cycles:
            raise RuntimeError("Both distinct diagonal pairs must pass")
        monitor.translation_limit_m=STANDARD_CYCLE_TRANSLATION_M
        monitor.phase="FINAL FOUR-FOOT HOLD"
        finish,held=hold_standing(node,stream,nominal,contacts,native_pose(stream),
                                 extra_guard=lambda pose:check_pose(pose,LEGS))
        world_result={}
        if forward:
            if [tuple(p["pair"]) for p in placements]!=list(PAIRS)*cycles:
                raise RuntimeError("Both diagonal pair placements must pass")
            world_result=(repeated_forward_result(overall_start,finish,cycle_rows) if repeated else forward_world_result(reference,finish))
            _,_,final_feet,_,_=observation(node,stream,g,m,radius=radius,yaw_limit=.08)
            all_advances={l:final_feet[l][0]-overall_feet[l][0] for l in LEGS}
            if any(not .012*cycles<=v<=.035*cycles for v in all_advances.values()):
                raise RuntimeError(f"All four feet must finish ahead of start: {all_advances}")
            if any(abs(final_feet[l][1]-overall_feet[l][1])>(.020 if repeated else .012) for l in LEGS):
                raise RuntimeError("Final estimated foot lateral drift exceeds bound")
            world_result["final_estimated_foot_advance_m"]=all_advances
            if repeated:
                active_sim=sum(c["active_sim_s"] for c in cycle_rows)
                world_result.update(active_sim_s=active_sim,
                    active_wall_s=sum(c["active_wall_s"] for c in cycle_rows),
                    verified_avg_forward_mps=world_result["sum_cycle_advance_m"]/active_sim,
                    cycles=cycle_rows)
                if wide:
                    world_result.update(wide_travel_result(world_result,cycle_rows,placements,all_advances),**envelope)
                    world_result.update(measured_timing(cycle_rows,recovery_s=FAST_RECOVERY_S))
                    print(f"PASS: wider diagonal travel; {active_sim:.2f} sim s; {world_result['verified_avg_forward_mps']*1000:.2f} mm/s.",flush=True)
                elif fast:
                    timing=fast_timing_result(cycle_rows,baseline=baseline,require_pass=False)
                    world_result.update(timing,motion_status="pass")
            print(f"PASS: native world advance={world_result['native_forward_m']*1000:.1f} mm; "
                  f"lateral drift={world_result['native_lateral_m']*1000:+.1f} mm; 10 s standing hold verified.",flush=True)
        elif math.dist(finish[0],reference[0])>.025 or abs(finish[1]-reference[1])>.035:
            raise RuntimeError("Final native body drift outside stationary trial limit")
        summary={"status":"pass","scope":scope+"; not dynamic trot","required_hold_sim_s":hold_s,
                 "diagonal_lifts":results,"initial_hold":initial_hold,"final_hold":held,
                 "native_body_drift_m":math.dist(finish[0],overall_start[0]),
                 "native_heading_change_rad":finish[1]-overall_start[1],
                 "max_sampled_tilt_rad":max(abs(v) for r in all_stage_rows for s in r["imu_samples"] for v in s["imu_rpy"][:2]),
                 "pose_stream":stream.diagnostics(),"contact_source":"ros_stream","placements":placements,**world_result}
        if fast and not wide and timing["performance_status"]!="pass":
            summary["status"]="fail"
        (out/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
        if fast and not wide:
            if timing["performance_status"]!="pass":
                monitor.phase="PERFORMANCE QUALIFICATION (motion passed)"
                raise RuntimeError(timing["performance_failure_reason"])
            print(f"PASS: faster transfer timing: {timing['active_sim_s']:.2f} sim s; {timing['verified_avg_forward_mps']*1000:.2f} mm/s; time reduction={100*timing['time_reduction_fraction']:.1f}%; speed gain={100*timing['speed_gain_fraction']:.1f}%.",flush=True)
        monitor.phase=("COMPLETE — wider walking and stable stand verified" if wide else
                       "COMPLETE — faster walking and stable stand verified" if fast else
                       "COMPLETE — three cycles and stable stand verified" if repeated else
                       "COMPLETE — forward travel and stable stand verified" if forward else
                       "COMPLETE — transient diagonal pairs and stable stand" if transient else
                       "COMPLETE — both sustained diagonals and 10 s standing hold verified")
        monitor.publish()
        time.sleep(.6)
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        failed_phase=monitor.phase
        monitor.phase="FAILED — "+str(exc)
        monitor.publish()
        (out/"failure.json").write_text(json.dumps({"status":"fail","reason":str(exc),
            "phase":failed_phase,"last_sample":monitor.latest,"rejected_pose":rejected_pose,"contacts":monitor.contacts.snapshot(),"pose_stream":stream.diagnostics()},indent=2)+"\n")
        print(f"FAIL: {exc}",flush=True)
        if released:pause()
        return 1
    except KeyboardInterrupt:
        if released:pause()
        return 130
    finally:
        try:
            worker.close()
            node.destroy_node()
            monitor.destroy_node()
            if rclpy.ok():rclpy.shutdown()
        except Exception as exc:
            (out/"cleanup.json").write_text(json.dumps({"status":"fail","reason":str(exc)})+"\n")
            raise
        else:
            (out/"cleanup.json").write_text(json.dumps({"status":"pass","monitor_worker_joined":True})+"\n")
            print("PASS: monitor worker joined before ROS executor shutdown.",flush=True)
    print("PASS: RadScout unsupported wider three-cycle diagonal walk." if wide else
              "PASS: RadScout unsupported faster three-cycle diagonal walk." if fast else
              "PASS: RadScout unsupported three-cycle forward diagonal walk." if repeated else
              "PASS: RadScout unsupported single-cycle forward diagonal step." if forward else
              "PASS: RadScout transient diagonal-pair transfer qualification (stationary)." if transient else
              "PASS: RadScout unsupported diagonal-pair lift qualification (stationary).",flush=True)
    return 0


if __name__=="__main__":
    raise SystemExit(main(trial_fn=trial,description=__doc__))
