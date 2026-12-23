#!/usr/bin/env python3
"""Controlled one-cycle unsupported step, on the simulation-only standing world."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectoryPoint
import rclpy
import xacro

from build_standing import WORLD, RELEASE, resolve_contact_topics
from check_standing import supported_pose, monitor, verify_feet, contact_now
from build_fixture import parse_model_pose
from check_fixture import FixtureCheck
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import plan_step, mass_properties, com_body, margin, world_point, read_pose_retry


def query_pose():
    return subprocess.run(["gz","model","-m","radscout","--pose"],check=True,capture_output=True,text=True,timeout=10).stdout


def guard():
    xyz,rpy=read_pose_retry(query_pose,lambda output:parse_model_pose(output,WORLD))
    if not .27 <= xyz[2] <= .44 or max(map(abs,rpy))>.22 or math.hypot(*xyz[:2])>.23:
        raise RuntimeError(f"Unsupported body outside motion guard: {xyz}, {rpy}")
    return xyz,rpy


def ground_contacts(legs):
    topics=resolve_contact_topics(subprocess.run(["gz","topic","-l"],check=True,
        text=True,capture_output=True,timeout=8).stdout)
    with ThreadPoolExecutor(max_workers=len(legs)) as pool:
        ok=list(pool.map(contact_now,[(l,topics[l]) for l in legs]))
    if not all(ok):
        raise RuntimeError(f"Missing required foot-floor contact evidence: {dict(zip(legs,ok))}")


def run_stage(node,stage,body_samples):
    goal=FollowJointTrajectory.Goal()
    goal.trajectory.joint_names=list(JOINTS)
    for t,q in stage.points:
        ns=round(t*1e9)
        goal.trajectory.points.append(JointTrajectoryPoint(positions=list(q),
            time_from_start=Duration(sec=ns//10**9,nanosec=ns%10**9)))
    goal.path_tolerance=[JointTolerance(name=n,position=.18) for n in JOINTS]
    goal.goal_tolerance=[JointTolerance(name=n,position=.08,velocity=.20) for n in JOINTS]
    goal.goal_time_tolerance=Duration(sec=3)
    errors=[]
    def feedback(wrapped):
        f=wrapped.feedback
        if len(f.joint_names)!=12 or set(f.joint_names)!=set(JOINTS) or len(f.actual.positions)!=12 or len(f.desired.positions)!=12:
            errors.append(float("inf"))
            return
        e=max(abs(a-b) for a,b in zip(f.actual.positions,f.desired.positions))
        if not all(map(math.isfinite,(*f.actual.positions,*f.desired.positions))):
            e=float("inf")
        errors.append(e)
    handle=node.wait_future(node.action.send_goal_async(goal,feedback_callback=feedback),10,stage.label)
    if not handle.accepted:
        raise RuntimeError(f"{stage.label}: rejected")
    result=handle.get_result_async()
    deadline=time.monotonic()+45
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending=pool.submit(guard)
            while not result.done():
                rclpy.spin_once(node,timeout_sec=.1)
                if pending.done():
                    xyz,rpy=pending.result()
                    body_samples.append({"stage":stage.label,"xyz":xyz,"rpy":rpy})
                    pending=pool.submit(guard)
                if time.monotonic()>deadline or (errors and max(errors)>.18):
                    raise RuntimeError(f"{stage.label}: timeout or excessive feedback error")
            xyz,rpy=pending.result()
            body_samples.append({"stage":stage.label,"xyz":xyz,"rpy":rpy})
        r=result.result()
        if r.status!=GoalStatus.STATUS_SUCCEEDED or r.result.error_code!=0:
            raise RuntimeError(f"{stage.label}: action failure {r.status}/{r.result.error_code}: {r.result.error_string}")
        if len(errors)<5 or max(errors)>.18:
            raise RuntimeError(f"{stage.label}: missing or excessive tracking feedback")
        return max(errors)
    except (RuntimeError,ValueError,subprocess.SubprocessError):
        if not result.done():
            try:
                node.wait_future(handle.cancel_goal_async(),5,"cancel stage")
            except RuntimeError:
                pass
        raise


def observation(node,g,m):
    # Independent Gazebo body pose + fresh measured joint positions; foot and
    # COM coordinates are reconstructed rather than independently measured.
    xyz,rpy=guard()
    _,stamp=node.fresh_state()
    q,_=node.fresh_state(stamp)
    feet={l:world_point(g[l].forward([q[n] for n in g[l].names]),xyz,rpy) for l in LEGS}
    com=world_point(com_body(g,m,q),xyz,rpy)
    return xyz,rpy,feet,com,q


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--report-dir",type=Path)
    args=p.parse_args()
    if os.environ.get("ROS_DOMAIN_ID")!="78" or os.environ.get("GZ_PARTITION")!=WORLD:
        raise SystemExit("Use the isolated standing simulation environment.")
    if args.report_dir is None:
        parent=Path("log/radscout-step")
        parent.mkdir(parents=True,exist_ok=True)
        out=Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    else:
        out=args.report_dir
        out.mkdir(parents=True,exist_ok=True)
    if any((out/k).exists() for k in ("plan.json","summary.json","failure.json","observations.json")):
        raise SystemExit("Refusing to overwrite previous evidence")
    print(f"Step evidence directory: {out.resolve()}",flush=True)
    end=time.monotonic()+90
    while time.monotonic()<end:
        try:
            if f"/world/{WORLD}/control" in subprocess.run(["gz","service","-l"],capture_output=True,text=True,timeout=5).stdout.split():
                break
        except subprocess.TimeoutExpired:
            pass
        time.sleep(.5)
    else:
        raise SystemExit("Standing world unavailable")
    share=Path(get_package_share_directory("radscout_description"))
    nominal=json.loads((share/"config/nominal_pose.json").read_text())["joint_positions"]
    root=ET.fromstring(xacro.process_file(str(share/"urdf/radscout.urdf.xacro")).toxml())
    g,m=load_geometries(root),mass_properties(root)
    stages=plan_step(g,m,nominal)
    planned_margin=min(s.min_support_margin for s in stages if s.min_support_margin is not None)
    (out/"plan.json").write_text(json.dumps([s.__dict__ for s in stages],indent=2)+"\n")
    print(f"PASS: validated {len(stages)} weight-transfer/step stages; minimum planned COM margin={planned_margin*1000:.1f} mm.",flush=True)
    rclpy.init()
    node=FixtureCheck(pose_guard=supported_pose)
    released=False
    records=[]
    body_samples=[]
    hold_samples=[]
    try:
        node.verify_controllers()
        supported_pose()
        node.move(nominal,"supported nominal pose")
        info=subprocess.run(["gz","topic","--info","--topic",RELEASE],check=True,capture_output=True,text=True,timeout=5).stdout
        if "gz.msgs.Empty" not in info:
            raise RuntimeError("Support release interface unavailable")
        subprocess.run(["gz","topic","-t",RELEASE,"-m","gz.msgs.Empty","-p"," "],check=True,timeout=10)
        released=True
        monitor(node,nominal,2.)
        verify_feet()
        start_xyz,start_rpy,start_feet,_,_=observation(node,g,m)
        if not .34<=start_xyz[2]<=.38 or max(map(abs,start_rpy))>.05:
            raise RuntimeError(f"Standing start not nominal: {start_xyz}, {start_rpy}")
        if not node.action.wait_for_server(timeout_sec=20):
            raise RuntimeError("Trajectory controller unavailable")
        for stage in stages:
            error=run_stage(node,stage,body_samples)
            xyz,rpy,feet,com,q=observation(node,g,m)
            record={"stage":stage.label,"xyz":xyz,"rpy":rpy,"feet":feet,"com":com,"max_tracking_error_rad":error}
            records.append(record)
            if math.dist((xyz[0]-start_xyz[0],xyz[1]-start_xyz[1]),stage.body[:2])>.065:
                raise RuntimeError(f"{stage.label}: body failed to follow weight transfer: {xyz}")
            if stage.kind=="lift":
                support=[l for l in LEGS if l!=stage.swing]
                ground_contacts(support)
                clearance=feet[stage.swing][2]-start_feet[stage.swing][2]
                observed_margin=margin(com,[feet[l] for l in support])
                record["estimated_clearance_m"]=clearance
                record["estimated_support_margin_m"]=observed_margin
                print(f"{stage.label}: estimated clearance={clearance*1000:.1f} mm; estimated support margin={observed_margin*1000:.1f} mm; three support contacts observed.",flush=True)
                if clearance<.020 or observed_margin<.015:
                    raise RuntimeError(f"{stage.label}: insufficient clearance or support margin")
            elif stage.kind in ("shift","place","finish"):
                ground_contacts(LEGS)
                if stage.kind=="place":
                    advance=feet[stage.swing][0]-start_feet[stage.swing][0]
                    record["estimated_foot_advance_m"]=advance
                    print(f"{stage.label}: estimated advance={advance*1000:.1f} mm; four foot contacts observed.",flush=True)
                    if advance<.010:
                        raise RuntimeError(f"{stage.label}: insufficient forward foot placement")
        final_xyz,final_rpy,final_feet,_,final_joints=observation(node,g,m)
        advance=final_xyz[0]-start_xyz[0]
        lateral=abs(final_xyz[1]-start_xyz[1])
        foot_advances={l:final_feet[l][0]-start_feet[l][0] for l in LEGS}
        endpoint=max(abs(final_joints[n]-nominal[n]) for n in JOINTS)
        if not .015<=advance<=.065 or lateral>.035 or min(foot_advances.values())<.010 or endpoint>.08 or max(map(abs,final_rpy))>.12:
            raise RuntimeError(f"Final pose/displacement outside bounds: advance={advance:.4f}, lateral={lateral:.4f}, feet={foot_advances}, error={endpoint:.4f}, rpy={final_rpy}")
        print(f"PASS: final body displacement={advance*1000:.1f} mm; lateral drift={lateral*1000:.1f} mm; joint return={endpoint:.4f} rad.",flush=True)
        # Confirm the unanchored robot is again stationary and stable.
        _,start_stamp=node.fresh_state()
        last_stamp=start_stamp
        hold_deadline=time.monotonic()+90
        while (last_stamp-start_stamp)/1e9<10:
            if time.monotonic()>hold_deadline:
                raise RuntimeError("Post-step hold deadline exceeded")
            rested_xyz,rested_rpy=guard()
            q,stamp=node.fresh_state(last_stamp)
            elapsed=(stamp-start_stamp)/1e9
            gap=(stamp-last_stamp)/1e9
            last_stamp=stamp
            hold_samples.append({"sim_s":elapsed,"xyz":rested_xyz,"rpy":rested_rpy,"gap_s":gap})
            if (not .30<=rested_xyz[2]<=.40 or math.dist(rested_xyz,final_xyz)>.015 or
                max(map(abs,rested_rpy))>.12 or max(abs(q[n]-nominal[n]) for n in JOINTS)>.12 or gap>3.):
                raise RuntimeError(f"Post-step stationary hold failed: {hold_samples[-1]}")
        if len(hold_samples)<5:
            raise RuntimeError("Inadequate stationary hold sampling")
        print(f"PASS: post-step hold: {len(hold_samples)} observations over {hold_samples[-1]['sim_s']:.2f} simulated seconds.",flush=True)
        verify_feet()
        summary={"status":"pass","body_advance_m":advance,"lateral_drift_m":lateral,
                 "estimated_foot_advances_m":foot_advances,"nominal_return_error_rad":endpoint,
                 "min_planned_com_margin_m":planned_margin,
                 "max_sampled_roll_pitch_rad":max(max(abs(s["rpy"][0]),abs(s["rpy"][1])) for s in body_samples),
                 "stages":records,"body_pose_samples":body_samples,"hold_samples":hold_samples}
        (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        print(f"METRICS: body advance={advance*1000:.1f} mm; lateral drift={lateral*1000:.1f} mm; "
            f"sampled max roll/pitch={summary['max_sampled_roll_pitch_rad']:.4f} rad; nominal joint return={endpoint:.4f} rad.",flush=True)
        print("PASS: RadScout unsupported single-cycle step.",flush=True)
        return 0
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        (out/"failure.json").write_text(json.dumps({"status":"fail","reason":str(exc),"stages":records,"body_pose_samples":body_samples,"hold_samples":hold_samples},indent=2)+"\n")
        print(f"FAIL: {exc}",flush=True)
        if released:
            try:
                subprocess.run(["gz","service","-s",f"/world/{WORLD}/control","--reqtype","gz.msgs.WorldControl",
                    "--reptype","gz.msgs.Boolean","--timeout","3000","--req","pause: true"],timeout=5)
            except subprocess.SubprocessError:
                pass
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main())
