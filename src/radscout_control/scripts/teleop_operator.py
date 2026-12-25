#!/usr/bin/env python3
"""Simulation-only /cmd_vel adapter executing validated quasi-static crawl cycles."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.utilities import remove_ros_args
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Empty
from std_srvs.srv import Trigger
from ros_gz_interfaces.msg import Contacts
from rclpy.qos import qos_profile_sensor_data
import xacro

from build_fixture import parse_model_pose
from build_standing import WORLD, RELEASE, POSE_TOPIC
from check_step import PoseSubscriber, guard, supported_pose, run_stage, observation, ground_contacts
from check_fixture import FixtureCheck
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import plan_step, mass_properties, margin, world_point
from walk_cycle import angle_delta, placement_projection, turn_cycle_metrics, check_world_heading
from operator_core import ContactBuffer, SPEEDS, plan_for_speed, compact_plan_for_speed, plan_sway, sway_distance, initial_contact_source, check_world_pose, retryable_native_pose_response
from pose_stream import HoldRecorder
from walk_profile import get_teleop_profile
from arming_core import ArmingVerifier, nominal as nominal_start
from teleop_core import DriveGate, MOTION_PROFILES, ARENA_RADIUS_M, can_start_cycle, linear_metrics, curved_metrics, native_metrics, drive_profile, local_point

CMD_TOPIC="/cmd_vel"
TELEMETRY="/radscout/teleop/telemetry"
ENABLE="/radscout/teleop/enable"
STOP="/radscout/teleop/stop"
YAW_LIMIT=math.pi+1e-6

def command_qos():
    # Best-effort reader is compatible with both reliable and best-effort writers.
    # Only the newest command is retained; volatile commands do not survive restart.
    return QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,
                      reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)

class Monitor(PoseSubscriber):
    def __init__(self,gate,gait):
        super().__init__()
        self.gate=gate
        self.gait=gait
        self.contacts=ContactBuffer()
        self.sub_contacts=[self.create_subscription(Contacts,f"/radscout/walk/contact/{leg}",
            lambda msg,leg=leg:self.contacts.ingest(leg,[(c.collision1.name,c.collision2.name) for c in msg.contacts]),
            qos_profile_sensor_data) for leg in LEGS]
        self.cmd_sub=self.create_subscription(Twist,CMD_TOPIC,self.command,command_qos())
        self.pub=self.create_publisher(String,TELEMETRY,5)
        self.release_pub=self.create_publisher(Empty,"/radscout/teleop/release",1)
        self.arming_last=None
        self.enable_srv=self.create_service(Trigger,ENABLE,self.enable)
        self.stop_srv=self.create_service(Trigger,STOP,self.stop)
        self.path=[]
        self.native=None
        self.metrics={}
        self.executing_cycle=None
        self.create_timer(.10,self.update)

    def enable(self,req,res):
        res.success,res.message=self.gate.enable()
        return res

    def stop(self,req,res):
        self.gate.stop("Operator stop")
        res.success=True
        res.message="Stop requested; no new cycle until verified hold and neutral"
        return res

    def command(self,msg):
        if self.count_publishers(CMD_TOPIC)>1:
            self.gate.stop("Multiple command publishers")
            return
        self.gate.receive((msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z))

    def update(self):
        if self.count_publishers(CMD_TOPIC)>1:
            self.gate.stop("Multiple command publishers")
        self.gate.tick()
        data=self.gate.snapshot()
        data["gait"]=self.gait
        data.update({"arming":self.arming_last,"executing_cycle":self.executing_cycle,"native":self.native,"metrics":self.metrics,"xyz":None,"yaw_deg":None,"path":[]})
        try:
            s=self.buffer.fresh(timeout=0.,require_clock=True)
            data["xyz"]=s.xyz
            data["yaw_deg"]=math.degrees(s.rpy[2])
            if data["state"] not in ("STARTUP","SUPPORTED","ARMING") and (not self.path or math.dist(s.xyz[:2],self.path[-1])>=.002):
                self.path.append(s.xyz[:2])
                self.path=self.path[-1600:]
            data["path"]=self.path
        except RuntimeError:
            data["pose_stale"]=True
            # A paused failure has no fresh pose; preserve explicitly labelled
            # last-observed arming data in the GUI, not as live telemetry.
        self.pub.publish(String(data=json.dumps(data)))

    def contact_publishers(self):
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            counts={l:self.count_publishers(f"/radscout/walk/contact/{l}") for l in LEGS}
            if any(n>1 for n in counts.values()):
                raise RuntimeError(f"Multiple foot contact publishers: {counts}")
            if all(n==1 for n in counts.values()):
                return
            time.sleep(.2)
        raise RuntimeError("Foot contact bridge discovery timed out")

def motion_guard(stream,previous=-1):
    return guard(stream,previous,radius=ARENA_RADIUS_M,yaw_limit=YAW_LIMIT)

def native_pose(stream):
    before=motion_guard(stream)
    for attempt in range(3):
        try:
            p=subprocess.run(["gz","model","-m","radscout","--pose"],capture_output=True,text=True,timeout=10)
            raw=p.stdout
            if p.returncode and not retryable_native_pose_response(raw,WORLD):
                raise RuntimeError(f"Native pose query failed: {p.stderr or raw}")
        except subprocess.TimeoutExpired:
            raw=""
        if not retryable_native_pose_response(raw,WORLD):
            break
        time.sleep(.25)
    else:
        raise RuntimeError("Native pose query unavailable after three attempts")
    xyz,rpy=parse_model_pose(raw,WORLD)
    after=motion_guard(stream)
    check_world_pose(xyz,before.xyz,after.xyz)
    check_world_heading(rpy[2],before.rpy[2],after.rpy[2])
    return tuple(xyz),rpy[2]

def verify_release_bridge(monitor):
    deadline=time.monotonic()+30.
    while time.monotonic()<deadline:
        count=monitor.release_pub.get_subscription_count()
        if count>1:
            raise RuntimeError("Multiple ROS release bridge subscribers")
        if count==1:
            try:
                result=subprocess.run(["gz","topic","--info","--topic",RELEASE],
                                      check=False,capture_output=True,text=True,timeout=5)
            except subprocess.TimeoutExpired:
                result=None
            if result and result.returncode==0 and "gz.msgs.Empty" in result.stdout:
                print("PASS: persistent ROS-to-Gazebo detach bridge discovered.",flush=True)
                return
        time.sleep(.2)
    raise RuntimeError("Detach bridge discovery timed out")

def arm_and_settle(node,monitor,nominal,log):
    stream=monitor.buffer
    verifier=ArmingVerifier(time.monotonic())
    def request():
        sample=supported_pose(stream)
        verifier.record_attempt(sample.stamp_ns,sample.xyz,sample.rpy,time.monotonic())
        log("arming.jsonl",{"event":"detach_request","attempt":verifier.attempts,"pose_stamp_ns":sample.stamp_ns,
                            "xyz":sample.xyz,"rpy":sample.rpy})
        monitor.gate.arming_detail(f"Detaching support · attempt {verifier.attempts}")
        print(f"ARMING: detach request {verifier.attempts}; supported xyz={sample.xyz}, rpy={sample.rpy}",flush=True)
        monitor.release_pub.publish(Empty())
        return sample.stamp_ns
    previous=request()
    _,joint_stamp=node.fresh_state()
    last_status=None
    while rclpy.ok():
        q,joint_stamp=node.fresh_state(joint_stamp)
        sample=stream.fresh(previous,require_clock=True)
        previous=sample.stamp_ns
        err=max(abs(q[n]-nominal[n]) for n in JOINTS)
        monitor.arming_last={"pose_stamp_ns":sample.stamp_ns,"xyz":sample.xyz,"rpy":sample.rpy,"joint_error_rad":err,
                             "release_attempts":verifier.attempts,"phase":last_status}
        log("arming.jsonl",{"event":"sample",**monitor.arming_last})
        if abs(sample.stamp_ns-joint_stamp)/1e9>.25:
            raise RuntimeError("Arming pose/joint sample skew exceeds 0.25 s")
        status=verifier.observe(sample.stamp_ns,sample.xyz,sample.rpy,err,time.monotonic())
        if status=="RETRY":
            previous=request()
            continue
        if status!=last_status:
            print(f"ARMING: {status}; xyz={sample.xyz}, rpy={sample.rpy}, joint error={err:.4f} rad.",flush=True)
            monitor.gate.arming_detail({"WAITING":"Waiting for measured support release",
                                      "SETTLING":"Support released; checking settled nominal stance",
                                      "SETTLED":"Settled; checking foot contacts and standing hold"}[status])
            last_status=status
        if status=="SETTLED":
            log("arming.jsonl",{"event":"settled","release_attempts":verifier.attempts,**verifier.last})
            return
        time.sleep(.025)
    raise RuntimeError("Arming interrupted")

def hold_standing(node,stream,nominal,contact_check,reference):
    xyz,yaw=reference
    _,stamp=node.fresh_state()
    hold=HoldRecorder(motion_guard(stream),stamp,xyz,heading_ref=yaw,yaw_tolerance=.025)
    deadline=time.monotonic()+90
    elapsed=0.
    while elapsed<10.:
        if time.monotonic()>deadline:
            raise RuntimeError("Stationary hold timed out")
        q,stamp=node.fresh_state(hold.last_joint)
        elapsed=hold.record(motion_guard(stream,hold.last),stamp,max(abs(q[n]-nominal[n]) for n in JOINTS))
        time.sleep(.05)
    contact_check(LEGS)
    held=native_pose(stream)
    if math.dist(held[0],xyz)>.015 or abs(angle_delta(held[1],yaw))>.025:
        raise RuntimeError("Native world pose drifted during hold")
    return held,hold.summary()

def execute_cycle(node,stream,g,m,nominal,cmd,stages,n,contact_check,native_start, gait, planned):
    profile=drive_profile(cmd.direction,gait)
    begin=observation(node,stream,g,m,radius=ARENA_RADIUS_M,yaw_limit=YAW_LIMIT)
    xyz0,rpy0,feet0,_,initial_joints=begin
    if max(abs(initial_joints[n]-nominal[n]) for n in JOINTS)>.08:
        raise RuntimeError("Cycle start is outside nominal joint tolerance")
    if math.dist(xyz0,native_start[0])>.015 or abs(angle_delta(rpy0[2],native_start[1]))>.025:
        raise RuntimeError("Cycle start disagrees with previous verified native endpoint")
    records=[]; samples=[]; lifts=placements=0
    start_ns=motion_guard(stream).stamp_ns
    start_wall=time.monotonic()
    for stage in stages:
        err=run_stage(node,stream,stage,samples,n,radius=ARENA_RADIUS_M,yaw_limit=YAW_LIMIT)
        support=[l for l in LEGS if l!=stage.swing] if stage.kind=="lift" else LEGS
        contact_check(support)
        xyz,rpy,feet,com,_=observation(node,stream,g,m,radius=ARENA_RADIUS_M,yaw_limit=YAW_LIMIT)
        expect=world_point(stage.body,xyz0,(0.,0.,rpy0[2]))
        if math.dist(xyz[:2],expect[:2])>.065 or abs(angle_delta(rpy[2],rpy0[2]+stage.yaw_rad))>.12:
            raise RuntimeError(f"{stage.label}: body departed relative motion plan")
        row={"stage":stage.label,"xyz":xyz,"rpy":rpy,"support_contacts":list(support),"max_tracking_error_rad":err}
        if stage.kind=="lift":
            clearance=feet[stage.swing][2]-feet0[stage.swing][2]
            observed_margin=margin(com,[feet[l] for l in support])
            if clearance<.020 or observed_margin<.015:
                raise RuntimeError(f"{stage.label}: insufficient clearance or support")
            row.update(estimated_clearance_m=clearance,estimated_support_margin_m=observed_margin)
            lifts+=1
        elif stage.kind=="place":
            target=world_point(stage.feet[stage.swing],xyz0,(0.,0.,rpy0[2]))
            advance=placement_projection(feet0[stage.swing],feet[stage.swing],target)
            if advance<profile.min_stage_foot_m:
                raise RuntimeError(f"{stage.label}: insufficient projected placement {advance}")
            row["estimated_foot_advance_m"]=advance
            placements+=1
        records.append(row)
    end=observation(node,stream,g,m,radius=ARENA_RADIUS_M,yaw_limit=YAW_LIMIT)
    if lifts!=4 or placements!=4 or len(records)!=13:
        raise RuntimeError("Incomplete gait cycle")
    if profile.curving:
        metrics=curved_metrics(profile,begin,end,nominal)
    elif profile.turning:
        metrics=turn_cycle_metrics(xyz0,rpy0[2],feet0,end[0],end[1],end[2],end[4],nominal,profile.turn_rad,profile.min_foot_m)
    else:
        metrics=linear_metrics(profile,begin,end,nominal)
    native_end=native_pose(stream)
    nm=native_metrics(profile,native_start,native_end)
    sim_s=(motion_guard(stream).stamp_ns-start_ns)/1e9
    if sim_s<=0:
        raise RuntimeError("Invalid cycle time")
    dx,dy=stages[-1].body[:2]
    measured_sway=max((sway_distance(*local_point(s["xyz"],xyz0,rpy0[2])[:2],dx,dy) for s in samples),default=0.)
    travel=nm.get("native_chord_m",nm["native_advance_m"])
    return native_end,{"gait":gait,"planned_cycle_s":planned["planned_cycle_s"],
                       "planned_sway_m":planned["planned_sway_m"],"measured_sway_m":measured_sway,
                       "max_sampled_roll_pitch_rad":max((max(abs(s["rpy"][0]),abs(s["rpy"][1])) for s in samples),default=0.),
                       "verified_translation_mps":travel/sim_s,"cycle":n,"command":cmd.direction,"speed":cmd.speed,"lifts":lifts,"placements":placements,
                       "start_xyz":native_start[0],"start_yaw_rad":native_start[1],
                       "finish_xyz":native_end[0],"finish_yaw_rad":native_end[1],
                       "sim_s":sim_s,"wall_s":time.monotonic()-start_wall,
                       **metrics,**nm,"stages":records,"samples":samples}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--report-dir",default="")
    p.add_argument("--gait",choices=("crawl","compact"),default="compact")
    args=p.parse_args(remove_ros_args(args=sys.argv)[1:])
    if os.environ.get("ROS_DOMAIN_ID")!="78" or os.environ.get("GZ_PARTITION")!=WORLD:
        raise SystemExit("Use the isolated RadScout teleop launch")
    parent=Path("log/radscout-teleop")
    parent.mkdir(parents=True,exist_ok=True)
    out=Path(args.report_dir) if args.report_dir else Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    out.mkdir(parents=True,exist_ok=True)
    if any((out/f).exists() for f in ("cycles.jsonl","events.jsonl","plans.json","failure.json","arming.jsonl")):
        raise SystemExit("Refusing to overwrite teleop evidence")
    print(f"Teleop evidence directory: {out.resolve()}",flush=True)
    def append(name,data):
        with (out/name).open("a") as f:
            f.write(json.dumps(data,allow_nan=False)+"\n")
    share=Path(get_package_share_directory("radscout_description"))
    nominal=json.loads((share/"config/nominal_pose.json").read_text())["joint_positions"]
    root=ET.fromstring(xacro.process_file(str(share/"urdf/radscout.urdf.xacro")).toxml())
    g,m=load_geometries(root),mass_properties(root)
    plans={}
    metadata={}
    for motion,key in MOTION_PROFILES.items():
        profile=drive_profile(motion,args.gait)
        base=plan_step(g,m,nominal,step_m=profile.direction*profile.stride_m,turn_rad=profile.turn_rad,compact=args.gait=="compact")
        for speed in SPEEDS:
            stages,info=(compact_plan_for_speed if args.gait=="compact" else plan_for_speed)(base,nominal,speed)
            plans[motion,speed]=stages
            metadata[f"{motion}:{speed}"]={**info, "gait":args.gait,"planned_sway_m":plan_sway(stages),"signed_stride_m":profile.direction*profile.stride_m,
                                        "turn_deg":math.degrees(profile.turn_rad),
                                        "planned_endpoint_xy_m":stages[-1].body[:2],
                                        "minimum_planned_margin_m":min(s.min_support_margin for s in stages if s.min_support_margin is not None)}
    (out/"plans.json").write_text(json.dumps(metadata,indent=2)+"\n")
    rclpy.init()
    gate=DriveGate()
    monitor=Monitor(gate,args.gait)
    executor=SingleThreadedExecutor()
    executor.add_node(monitor)
    worker=threading.Thread(target=executor.spin,daemon=True)
    worker.start()
    stream=monitor.buffer
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream))
    released=False
    try:
        node.verify_controllers()
        supported_pose(stream)
        if any(monitor.count_publishers(t)!=1 for t in (POSE_TOPIC,"/clock")):
            raise RuntimeError("Expected one body pose and clock publisher")
        node.move(nominal,"supported nominal pose")
        monitor.contact_publishers()
        verify_release_bridge(monitor)
        gate.supported()
        print("SUPPORTED: waiting for Enable drive.",flush=True)
        while rclpy.ok() and gate.snapshot()["state"]=="SUPPORTED":
            supported_pose(stream)
            time.sleep(.1)
        if not rclpy.ok():
            return 130
        supported_pose(stream)
        released=True
        arm_and_settle(node,monitor,nominal,append)
        xyz,rpy,_,_,q=observation(node,stream,g,m,radius=ARENA_RADIUS_M,yaw_limit=YAW_LIMIT)
        err=max(abs(q[n]-nominal[n]) for n in JOINTS)
        if not nominal_start(xyz,rpy,err):
            raise RuntimeError("Settled pose changed before initial ground-contact verification")
        print(f"PASS: measured unsupported nominal stance: xyz={xyz}, rpy={rpy}, joint error={err:.4f} rad.",flush=True)
        source=initial_contact_source(monitor.contacts,ground_contacts,time.monotonic())
        def contact_check(legs):
            if source=="native_gazebo":
                ground_contacts(legs)
            else:
                monitor.contacts.wait(legs,time.monotonic())
        reference=native_pose(stream)
        reference,summary=hold_standing(node,stream,nominal,contact_check,reference)
        monitor.native={"xyz":reference[0],"yaw_deg":math.degrees(reference[1])}
        append("events.jsonl",{"event":"ready","contact_source":source,"hold":summary,"xyz":reference[0]})
        gate.ready()
        print("READY: unsupported stable standing verified.",flush=True)
        total_travel=0.
        while rclpy.ok():
            sample=motion_guard(stream)
            state=gate.snapshot()["state"]
            if state in ("READY","STOPPED"):
                if math.dist(sample.xyz,reference[0])>.015 or abs(angle_delta(sample.rpy[2],reference[1]))>.025:
                    raise RuntimeError("Body drifted during idle")
            # A new motion is admitted atomically only at a completed cycle boundary.
            cmd=gate.next_cycle(can_start_cycle(sample.xyz))
            if cmd is not None:
                n=gate.snapshot()["cycles"]+1
                if state in ("READY","STOPPED"):
                    contact_check(LEGS)
                    current=native_pose(stream)
                    if math.dist(current[0],reference[0])>.015 or abs(angle_delta(current[1],reference[1]))>.025:
                        raise RuntimeError("Resume native pose drifted")
                    # Admission occurred earlier; ensure no intervening stop
                    # before dispatch of the first stage.
                    gate.tick()
                    if gate.snapshot()["state"]=="STOP_PENDING":
                        continue
                    reference=current
                monitor.executing_cycle=n
                print(f"CYCLE {n}: {cmd.direction} {cmd.speed}",flush=True)
                reference,row=execute_cycle(node,stream,g,m,nominal,cmd,plans[cmd.direction,cmd.speed],n,contact_check,reference,args.gait,metadata[f"{cmd.direction}:{cmd.speed}"])
                append("cycles.jsonl",row)
                total_travel+=row.get("native_chord_m",row["native_advance_m"])
                monitor.native={"xyz":reference[0],"yaw_deg":math.degrees(reference[1])}
                monitor.metrics={"last_advance_m":row["native_advance_m"],"last_turn_deg":row["native_turn_deg"],
                                 "total_travel_m":total_travel,"last_cycle_sim_s":row["sim_s"],"verified_translation_mps":row["verified_translation_mps"],"measured_sway_m":row["measured_sway_m"],"max_sampled_roll_pitch_rad":row["max_sampled_roll_pitch_rad"]}
                gate.finish_cycle()
                monitor.executing_cycle=None
                print(f"PASS: cycle {n} {cmd.direction}; native advance={row['native_advance_m']*1000:.1f} mm; signed turn={row['native_turn_deg']:.2f} deg; {row['sim_s']:.2f} sim s; verified translation={row['verified_translation_mps']:.4f} m/s; sway={row['measured_sway_m']*1000:.1f} mm.",flush=True)
            elif gate.snapshot()["state"]=="HOLDING":
                reason=gate.snapshot()["stop_reason"]
                reference,summary=hold_standing(node,stream,nominal,contact_check,reference)
                monitor.native={"xyz":reference[0],"yaw_deg":math.degrees(reference[1])}
                append("events.jsonl",{"event":"stopped","reason":reason,"cycles":gate.snapshot()["cycles"],"hold":summary,"xyz":reference[0],"yaw_rad":reference[1]})
                gate.held()
                print(f"STOPPED: stable standing verified; {reason}.",flush=True)
            else:
                time.sleep(.05)
        return 0
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        monitor.executing_cycle=None
        last=monitor.arming_last
        detail=str(exc)
        if gate.snapshot()["state"]=="ARMING" and last:
            detail+=f"; z={last['xyz'][2]:.4f} m; max tilt={max(map(abs,last['rpy'])):.4f} rad; attempts={last['release_attempts']}"
        gate.fail(detail)
        (out/"failure.json").write_text(json.dumps({"reason":str(exc),"state":gate.snapshot(),"pose_stream":stream.diagnostics(),
                                                   "last_arming_sample":last},indent=2)+"\n")
        print(f"FAIL: {detail}",flush=True)
        if released:
            try:
                subprocess.run(["gz","service","-s",f"/world/{WORLD}/control","--reqtype","gz.msgs.WorldControl",
                    "--reptype","gz.msgs.Boolean","--timeout","3000","--req","pause: true"],timeout=5,check=False)
            except subprocess.SubprocessError:
                pass
        while rclpy.ok():
            time.sleep(.2)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        executor.shutdown(timeout_sec=5.)
        worker.join(timeout=5.)
        monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=="__main__":
    raise SystemExit(main())
