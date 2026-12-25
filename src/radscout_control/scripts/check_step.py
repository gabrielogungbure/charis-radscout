#!/usr/bin/env python3
"""Bounded one- or three-cycle unsupported step, on the simulation-only standing world."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectoryPoint
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
import xacro

from build_standing import WORLD, RELEASE, HEIGHT, POSE_TOPIC, POSE_FRAME, BODY_FRAME, resolve_contact_topics
from check_standing import verify_feet, contact_now
from pose_stream import PoseBuffer, HoldRecorder
from check_fixture import FixtureCheck
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import plan_step, mass_properties, com_body, margin, world_point, STEP_M
from walk_cycle import WALK_CYCLES, cycle_metrics, validate_walk


class PoseSubscriber(Node):
    """Independent executor keeps pose subscription alive during contact checks."""
    def __init__(self):
        super().__init__("radscout_step_pose_monitor")
        self.buffer=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.sub=self.create_subscription(Odometry,POSE_TOPIC,self.on_pose,qos_profile_sensor_data)
        self.clock_sub=self.create_subscription(Clock,"/clock",self.on_clock,qos_profile_sensor_data)
        self.graph_timer=self.create_timer(.5,self.check_publishers)

    def check_publishers(self):
        for topic in (POSE_TOPIC,"/clock"):
            count=self.count_publishers(topic)
            if count>1:
                self.buffer.fail(f"Multiple publishers on {topic}: {count}. Stop all other simulations.")

    def on_clock(self,msg,info):
        self.buffer.ingest_clock(msg.clock.sec*10**9+msg.clock.nanosec,
                                 publisher=info.get("publisher_gid"))

    def on_pose(self,msg,info):
        h=msg.header
        p=msg.pose.pose.position
        q=msg.pose.pose.orientation
        self.buffer.ingest(h.stamp.sec*10**9+h.stamp.nanosec,h.frame_id,msg.child_frame_id,
                           (p.x,p.y,p.z),(q.x,q.y,q.z,q.w),publisher=info.get("publisher_gid"))


def guard(stream,previous=-1,radius=.23,yaw_limit=.22):
    sample=stream.fresh(previous,require_clock=True)
    xyz,rpy=sample.xyz,sample.rpy
    if not .27<=xyz[2]<=.44 or max(map(abs,rpy[:2]))>.22 or abs(rpy[2])>yaw_limit or math.hypot(*xyz[:2])>radius:
        raise RuntimeError(f"Unsupported body outside motion guard: {xyz}, {rpy}")
    return sample


def supported_pose(stream):
    sample=stream.fresh(timeout=10.,require_clock=True)
    if max(abs(a-b) for a,b in zip(sample.xyz,(0.,0.,HEIGHT)))>.015 or max(map(abs,sample.rpy))>.03:
        raise RuntimeError(f"Support precondition failed: {sample.xyz}, {sample.rpy}")
    return sample


def settle(node,stream,nominal):
    begin=stream.fresh(require_clock=True).stamp_ns
    last=begin
    _,joint_stamp=node.fresh_state()
    deadline=time.monotonic()+35
    while (last-begin)/1e9<2.:
        if time.monotonic()>deadline:
            raise RuntimeError("Unsupported settling deadline")
        sample=guard(stream,last)
        q,joint_stamp=node.fresh_state(joint_stamp)
        if max(abs(q[n]-nominal[n]) for n in JOINTS)>.25:
            raise RuntimeError("Unsupported settling joint error")
        last=sample.stamp_ns


def ground_contacts(legs):
    topics=resolve_contact_topics(subprocess.run(["gz","topic","-l"],check=True,
        text=True,capture_output=True,timeout=8).stdout)
    with ThreadPoolExecutor(max_workers=len(legs)) as pool:
        ok=list(pool.map(contact_now,[(l,topics[l]) for l in legs]))
    if not all(ok):
        raise RuntimeError(f"Missing required foot-floor contact evidence: {dict(zip(legs,ok))}")


def run_stage(node,stream,stage,body_samples,cycle=1,radius=.23,yaw_limit=.22,extra_guard=None):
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
        previous=-1
        while not result.done():
            rclpy.spin_once(node,timeout_sec=.1)
            sample=guard(stream,radius=radius,yaw_limit=yaw_limit)
            if extra_guard is not None:
                extra_guard(sample)
            if sample.stamp_ns>previous:
                body_samples.append({"cycle":cycle,"stage":stage.label,"pose_stamp_ns":sample.stamp_ns,
                                     "xyz":sample.xyz,"rpy":sample.rpy})
                previous=sample.stamp_ns
            if time.monotonic()>deadline or (errors and max(errors)>.18):
                raise RuntimeError(f"{stage.label}: timeout or excessive feedback error")
        sample=guard(stream,radius=radius,yaw_limit=yaw_limit)
        if extra_guard is not None:
            extra_guard(sample)
        body_samples.append({"cycle":cycle,"stage":stage.label,"pose_stamp_ns":sample.stamp_ns,"xyz":sample.xyz,"rpy":sample.rpy})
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


def observation(node,stream,g,m,radius=.23,yaw_limit=.22):
    # Independent Gazebo body pose + fresh measured joint positions; foot and
    # COM coordinates are reconstructed rather than independently measured.
    _,stamp=node.fresh_state()
    q,joint_stamp=node.fresh_state(stamp)
    sample=guard(stream,radius=radius,yaw_limit=yaw_limit)
    if abs(sample.stamp_ns-joint_stamp)/1e9>.25:
        raise RuntimeError('Body pose and joint state stamps differ by more than 0.25 s')
    xyz,rpy=sample.xyz,sample.rpy
    feet={l:world_point(g[l].forward([q[n] for n in g[l].names]),xyz,rpy) for l in LEGS}
    com=world_point(com_body(g,m,q),xyz,rpy)
    return xyz,rpy,feet,com,q


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--report-dir",type=Path)
    p.add_argument("--cycles",type=int,choices=(1,WALK_CYCLES),default=1,help="Use 3 for the bounded repeated walking trial")
    args=p.parse_args()
    if os.environ.get("ROS_DOMAIN_ID")!="78" or os.environ.get("GZ_PARTITION")!=WORLD:
        raise SystemExit("Use the isolated standing simulation environment.")
    if args.report_dir is None:
        parent=Path("log/radscout-step" if args.cycles==1 else "log/radscout-walk")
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
    if args.cycles>1:
        print(f"Walking plan: {args.cycles} consecutive cycles, {len(stages)*args.cycles} stages, {STEP_M*args.cycles*1000:.0f} mm planned forward travel; support released once.",flush=True)
        (out/"walk_plan.json").write_text(json.dumps({"cycles":args.cycles,"stages":len(stages)*args.cycles,"planned_forward_m":STEP_M*args.cycles,"per_cycle_plan":"plan.json"},indent=2)+"\n")
    rclpy.init()
    pose_node=PoseSubscriber()
    executor=SingleThreadedExecutor()
    executor.add_node(pose_node)
    worker=threading.Thread(target=executor.spin,daemon=True)
    worker.start()
    stream=pose_node.buffer
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream))
    released=False
    records=[]
    cycle_records=[]
    body_samples=[]
    hold_samples=[]
    try:
        node.verify_controllers()
        pose_node.check_publishers()
        supported_pose(stream)
        if any(pose_node.count_publishers(topic)!=1 for topic in (POSE_TOPIC,"/clock")):
            raise RuntimeError("Expected exactly one odometry publisher and one simulation clock publisher")
        print('PASS: timestamped 3D simulator body pose stream; supported height verified.',flush=True)
        node.move(nominal,"supported nominal pose")
        info=subprocess.run(["gz","topic","--info","--topic",RELEASE],check=True,capture_output=True,text=True,timeout=5).stdout
        if "gz.msgs.Empty" not in info:
            raise RuntimeError("Support release interface unavailable")
        subprocess.run(["gz","topic","-t",RELEASE,"-m","gz.msgs.Empty","-p"," "],check=True,timeout=10)
        released=True
        settle(node,stream,nominal)
        verify_feet()
        start_xyz,start_rpy,start_feet,_,_=observation(node,stream,g,m)
        if not .34<=start_xyz[2]<=.38 or max(map(abs,start_rpy))>.05:
            raise RuntimeError(f"Standing start not nominal: {start_xyz}, {start_rpy}")
        if not node.action.wait_for_server(timeout_sec=20):
            raise RuntimeError("Trajectory controller unavailable")
        cycle_start_xyz,cycle_start_feet=start_xyz,start_feet
        for cycle in range(1,args.cycles+1):
            print(f"Cycle {cycle}/{args.cycles}: executing the 13-stage unsupported sequence.",flush=True)
            lifts=placements=0
            before=len(records)
            for stage in stages:
                error=run_stage(node,stream,stage,body_samples,cycle)
                xyz,rpy,feet,com,q=observation(node,stream,g,m)
                record={"cycle":cycle,"stage":stage.label,"xyz":xyz,"rpy":rpy,"feet":feet,"com":com,"max_tracking_error_rad":error}
                records.append(record)
                if math.dist((xyz[0]-cycle_start_xyz[0],xyz[1]-cycle_start_xyz[1]),stage.body[:2])>.065:
                    raise RuntimeError(f"{stage.label}: body failed to follow weight transfer: {xyz}")
                if stage.kind=="lift":
                    support=[l for l in LEGS if l!=stage.swing]
                    ground_contacts(support)
                    clearance=feet[stage.swing][2]-cycle_start_feet[stage.swing][2]
                    observed_margin=margin(com,[feet[l] for l in support])
                    record["estimated_clearance_m"]=clearance
                    record["estimated_support_margin_m"]=observed_margin
                    print(f"{stage.label}: estimated clearance={clearance*1000:.1f} mm; estimated support margin={observed_margin*1000:.1f} mm; three support contacts observed.",flush=True)
                    if clearance<.020 or observed_margin<.015:
                        raise RuntimeError(f"{stage.label}: insufficient clearance or support margin")
                    lifts+=1
                elif stage.kind in ("shift","place","finish"):
                    ground_contacts(LEGS)
                    if stage.kind=="place":
                        advance=feet[stage.swing][0]-cycle_start_feet[stage.swing][0]
                        record["estimated_foot_advance_m"]=advance
                        print(f"{stage.label}: estimated advance={advance*1000:.1f} mm; four foot contacts observed.",flush=True)
                        if advance<.010:
                            raise RuntimeError(f"{stage.label}: insufficient forward foot placement")
                        placements+=1
            final_xyz,final_rpy,final_feet,_,final_joints=observation(node,stream,g,m)
            metrics=cycle_metrics(cycle_start_xyz,cycle_start_feet,final_xyz,final_rpy,final_feet,final_joints,nominal)
            cycle_records.append({"cycle":cycle,"stages_completed":len(records)-before,
                                  "lifts_completed":lifts,"placements_completed":placements,
                                  "start_xyz":cycle_start_xyz,"end_xyz":final_xyz,**metrics})
            print(f"PASS: cycle {cycle}/{args.cycles}: body advance={metrics['body_advance_m']*1000:.1f} mm; "
                  f"lateral drift={metrics['lateral_drift_m']*1000:.1f} mm; lifts={lifts}; placements={placements}.",flush=True)
            cycle_start_xyz,cycle_start_feet=final_xyz,final_feet
        advance,lateral=validate_walk(args.cycles,cycle_records,start_xyz,final_xyz)
        foot_advances={l:final_feet[l][0]-start_feet[l][0] for l in LEGS}
        endpoint=max(abs(final_joints[n]-nominal[n]) for n in JOINTS)
        print(f"PASS: final body displacement={advance*1000:.1f} mm; lateral drift={lateral*1000:.1f} mm; joint return={endpoint:.4f} rad.",flush=True)
        # Confirm the unanchored robot is again stationary and stable.
        _,start_joint_stamp=node.fresh_state()
        start_pose=guard(stream)
        hold=HoldRecorder(start_pose,start_joint_stamp,final_xyz)
        hold_samples=hold.samples
        hold_deadline=time.monotonic()+90
        elapsed=0.
        while elapsed<10.:
            if time.monotonic()>hold_deadline:
                raise RuntimeError("Post-step hold deadline exceeded")
            # Joint and pose streams advance independently. Compare their source
            # simulation timestamps, not the wall time of blocking CLI calls.
            q,joint_stamp=node.fresh_state(hold.last_joint)
            sample=guard(stream,hold.last)
            error=max(abs(q[n]-nominal[n]) for n in JOINTS)
            elapsed=hold.record(sample,joint_stamp,error)
            time.sleep(.05)
        hold_summary=hold.summary()
        print(f"PASS: post-step hold: {hold_summary['observations']} observations over "
              f"{hold_summary['duration_s']:.2f} simulated seconds; maximum pose gap="
              f"{hold_summary['max_pose_gap_s']:.3f} s.",flush=True)
        verify_feet()
        summary={"status":"pass","body_advance_m":advance,"lateral_drift_m":lateral,
                 "estimated_foot_advances_m":foot_advances,"nominal_return_error_rad":endpoint,
                 "min_planned_com_margin_m":planned_margin,
                 "max_sampled_roll_pitch_rad":max(max(abs(s["rpy"][0]),abs(s["rpy"][1])) for s in body_samples),
                 "cycles_requested":args.cycles,"cycles_completed":len(cycle_records),"cycles":cycle_records,"stages":records,"body_pose_samples":body_samples,"hold_samples":hold_samples,"hold_summary":hold_summary,"pose_stream_diagnostics":stream.diagnostics()}
        (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        print(f"METRICS: body advance={advance*1000:.1f} mm; lateral drift={lateral*1000:.1f} mm; "
            f"sampled max roll/pitch={summary['max_sampled_roll_pitch_rad']:.4f} rad; nominal joint return={endpoint:.4f} rad.",flush=True)
        print(f"POSE STREAM: {json.dumps(stream.diagnostics())}",flush=True)
        if args.cycles==1:
            print("PASS: RadScout unsupported single-cycle step.",flush=True)
        else:
            print("PASS: RadScout three-cycle unsupported forward walk.",flush=True)
        return 0
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        (out/"failure.json").write_text(json.dumps({"status":"fail","reason":str(exc),"cycles_requested":args.cycles,"cycles_completed":len(cycle_records),"cycles":cycle_records,"stages":records,"body_pose_samples":body_samples,"hold_samples":hold_samples,"pose_stream_diagnostics":stream.diagnostics()},indent=2)+"\n")
        print(f"FAIL: {exc}",flush=True)
        print(f"POSE STREAM: {json.dumps(stream.diagnostics())}",flush=True)
        if released:
            try:
                subprocess.run(["gz","service","-s",f"/world/{WORLD}/control","--reqtype","gz.msgs.WorldControl",
                    "--reptype","gz.msgs.Boolean","--timeout","3000","--req","pause: true"],timeout=5)
            except subprocess.SubprocessError:
                pass
        return 1
    finally:
        node.destroy_node()
        executor.shutdown(timeout_sec=5.)
        worker.join(timeout=5.)
        pose_node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main())
