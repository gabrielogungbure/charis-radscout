#!/usr/bin/env python3
"""Bounded operator-controlled simulation walk; stop at a stable cycle boundary."""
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
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ros_gz_interfaces.msg import Contacts
import xacro

from build_fixture import parse_model_pose
from build_standing import WORLD, HEIGHT, RELEASE, POSE_TOPIC, POSE_FRAME
from check_step import PoseSubscriber, guard, supported_pose, settle, run_stage, observation, ground_contacts
from check_fixture import FixtureCheck
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import plan_step, mass_properties, margin, world_point
from walk_cycle import cycle_metrics, angle_delta, rotation_advance, placement_projection, turn_cycle_metrics, validate_turn_course, check_world_heading
from pose_stream import HoldRecorder
from walk_profile import get_profile, PROFILES
from operator_core import WalkGate, ContactBuffer, SPEEDS, plan_for_speed, cycle_timing, summarize_timing, initial_contact_source, check_world_pose, world_cycle_advance, retryable_native_pose_response, scene_model_position


class WalkMonitor(PoseSubscriber):
    def __init__(self,gate,profile,speed_info):
        super().__init__()
        self.gate=gate
        self.profile=profile
        self.speed_info=speed_info
        self.timing=summarize_timing([],turning=profile.turning)
        self.origin_yaw=None
        self.native_heading_deg=None
        self.contacts=ContactBuffer()
        self.origin=None
        self.native_travel=None
        self.scene_status="not checked"
        self.points=[]
        self.path=RosPath()
        self.path.header.frame_id=POSE_FRAME
        self.path_pub=self.create_publisher(RosPath,"/radscout/walk/path",5)
        self.telemetry=self.create_publisher(String,"/radscout/walk/telemetry",5)
        self.run_srv=self.create_service(Trigger,"/radscout/walk/run",self.on_run)
        self.stop_srv=self.create_service(Trigger,"/radscout/walk/stop",self.on_stop)
        self.speed_services=[self.create_service(Trigger,f"/radscout/walk/speed/{name}",self.speed_callback(name)) for name in SPEEDS]
        self.sub_contacts=[]
        for leg in LEGS:
            self.sub_contacts.append(self.create_subscription(Contacts,f"/radscout/walk/contact/{leg}",
                self.contact_callback(leg),qos_profile_sensor_data))
        self.create_timer(.20,self.publish_telemetry)

    def wait_contact_publishers(self):
        """Graph readiness is not positive contact evidence."""
        deadline=time.monotonic()+30.
        while time.monotonic()<deadline:
            counts={l:self.count_publishers(f"/radscout/walk/contact/{l}") for l in LEGS}
            if any(n>1 for n in counts.values()):
                raise RuntimeError(f"Multiple contact publishers: {counts}")
            if all(n==1 for n in counts.values()):
                print(f"PASS: four ROS contact bridge publishers discovered: {counts}",flush=True)
                return counts
            time.sleep(.2)
        raise RuntimeError(f"Contact bridge publisher discovery timed out: {counts}")

    def contact_callback(self,leg):
        def callback(msg):
            self.on_contact(leg,msg)
        return callback

    def on_contact(self,leg,msg):
        self.contacts.ingest(leg,[(c.collision1.name,c.collision2.name) for c in msg.contacts])

    def on_run(self,request,response):
        response.success,response.message=self.gate.run()
        return response

    def on_stop(self,request,response):
        response.success,response.message=self.gate.stop()
        return response

    def speed_callback(self,name):
        def callback(request,response):
            response.success,response.message=self.gate.select_speed(name)
            if response.success:
                print(f"SPEED: selected {name}.",flush=True)
            return response
        return callback

    def publish_telemetry(self):
        values=self.gate.snapshot()
        values.update(self.timing)
        values["speed_plan"]=self.speed_info[values["speed"]]
        values.update({"target_m":self.profile.target_m,"motion":self.profile.motion,"heading_target_deg":self.profile.heading_target_deg,"heading_deg":None,"native_heading_deg":self.native_heading_deg,"profile":self.profile.name,"stride_m":self.profile.stride_m,"forward_m":None,"lateral_m":None,"path":[],"native_travel_m":self.native_travel,"scene_status":self.scene_status})
        try:
            sample=self.buffer.fresh(timeout=0.,require_clock=True)
            if self.origin is not None:
                x,y=sample.xyz[:2]
                values["forward_m"]=self.profile.direction*(x-self.origin[0]) if not self.profile.turning else x-self.origin[0]
                values["lateral_m"]=y-self.origin[1]
                if self.origin_yaw is not None:
                    values["heading_deg"]=math.degrees(angle_delta(sample.rpy[2],self.origin_yaw))
                p=(x,y)
                if not self.points or math.dist(p,self.points[-1])>=.001:
                    self.points.append(p)
                    pose=PoseStamped()
                    pose.header.frame_id=POSE_FRAME
                    pose.header.stamp.sec=sample.stamp_ns//10**9
                    pose.header.stamp.nanosec=sample.stamp_ns%10**9
                    pose.pose.position.x=x
                    pose.pose.position.y=y
                    pose.pose.position.z=.008
                    pose.pose.orientation.w=1.
                    self.path.poses.append(pose)
                    # Bounded history on long sessions.
                    self.points=self.points[-2500:]
                    self.path.poses=self.path.poses[-2500:]
                if self.path.poses:
                    self.path.header.stamp=self.path.poses[-1].header.stamp
                    self.path_pub.publish(self.path)
                values["path"]=[(x-self.origin[0],y-self.origin[1]) for x,y in self.points]
        except RuntimeError:
            values["pose_stale"]=True
            if self.origin is not None and self.points:
                x,y=self.points[-1]
                values["forward_m"]=self.profile.direction*(x-self.origin[0]) if not self.profile.turning else x-self.origin[0]
                values["lateral_m"]=y-self.origin[1]
                values["path"]=[(px-self.origin[0],py-self.origin[1]) for px,py in self.points]
        self.telemetry.publish(String(data=json.dumps(values)))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--profile", choices=tuple(PROFILES), default="short")
    p.add_argument("--speed", choices=SPEEDS, default="normal")
    p.add_argument("--auto-run",action="store_true",help="CI mode: request Run automatically")
    p.add_argument("--report-dir",type=Path)
    p.add_argument("--exit-on-complete",action="store_true",help="Exit after all selected profile cycles and final stable hold (headless regression)")
    args=p.parse_args(remove_ros_args(args=sys.argv)[1:])
    profile=get_profile(args.profile)
    if os.environ.get("ROS_DOMAIN_ID")!="78" or os.environ.get("GZ_PARTITION")!=WORLD:
        raise SystemExit("Use the dedicated standing simulation environment.")
    parent=Path("log/radscout-operator")
    parent.mkdir(parents=True,exist_ok=True)
    out=args.report_dir or Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    out.mkdir(parents=True,exist_ok=True)
    if any(out.glob("*.json")):
        raise SystemExit("Refusing to overwrite existing evidence")
    print(f"Walking evidence directory: {out.resolve()}",flush=True)
    share=Path(get_package_share_directory("radscout_description"))
    nominal=json.loads((share/"config/nominal_pose.json").read_text())["joint_positions"]
    root=ET.fromstring(xacro.process_file(str(share/"urdf/radscout.urdf.xacro")).toxml())
    g,m=load_geometries(root),mass_properties(root)
    base_plan=plan_step(g,m,nominal,step_m=profile.direction*profile.stride_m,turn_rad=profile.turn_rad)
    speed_plans={name:plan_for_speed(base_plan,nominal,name) for name in SPEEDS}
    speed_info={name:info for name,(_,info) in speed_plans.items()}
    (out/"plan.json").write_text(json.dumps([s.__dict__ for s in speed_plans["normal"][0]],indent=2)+"\n")
    (out/"speed-plans.json").write_text(json.dumps({name:{"metadata":info,"stages":[s.__dict__ for s in stages]} for name,(stages,info) in speed_plans.items()},indent=2)+"\n")
    for name,info in speed_info.items():
        print(f"SPEED PLAN {name}: {info['planned_cycle_s']:.2f} s/cycle; peak joint speed {info['peak_joint_rad_s']:.3f} rad/s.",flush=True)
    print(f"Profile: {profile.name}; stride={profile.stride_m*1000:.0f} mm; target={profile.target_m*100:.0f} cm; {profile.cycles} cycles.",flush=True)
    gate=WalkGate(limit=profile.cycles,speed=args.speed)
    rclpy.init()
    monitor=WalkMonitor(gate,profile,speed_info)
    executor=SingleThreadedExecutor()
    executor.add_node(monitor)
    worker=threading.Thread(target=executor.spin,daemon=True)
    worker.start()
    stream=monitor.buffer
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream))
    released=False
    records=[]
    cycles=[]
    body_samples=[]
    hold_samples=[]
    world_checks=[]
    holds=[]
    stopped=False
    contact_source=None
    startup={}
    def verify_contacts(legs):
        if contact_source=="native_gazebo":
            ground_contacts(legs)
        elif contact_source=="ros_stream":
            monitor.contacts.wait(legs,time.monotonic())
        else:
            raise RuntimeError("Contact verification source not established")

    def query_world_pose(label):
        # gz model reads the native Gazebo model state, not the ROS odometry
        # stream or the motion plan. Query only with joints at rest.
        before=guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
        raw=""
        retry_notes=[]
        for attempt in range(3):
            try:
                result=subprocess.run(["gz","model","-m","radscout","--pose"],check=False,
                    capture_output=True,text=True,timeout=10)
                raw=result.stdout
                if result.returncode and not retryable_native_pose_response(raw,WORLD):
                    raise RuntimeError(f"Native model query failed: {result.stderr or raw}")
            except subprocess.TimeoutExpired:
                raw=""
            if not retryable_native_pose_response(raw,WORLD):
                break
            retry_notes.append(raw.strip() or "empty/timed out")
            print(f"WARNING: native pose unavailable ({label}, attempt {attempt+1}/3): {retry_notes[-1]}",flush=True)
            if attempt<2:
                time.sleep(.25)
        if retryable_native_pose_response(raw,WORLD):
            raise RuntimeError(f"No native Gazebo model pose for {label} after 3 attempts")
        xyz,rpy=parse_model_pose(raw,WORLD)
        after=guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
        row={"label":label,"world_xyz":xyz,"world_rpy":rpy,"odom_before":before.xyz,
             "odom_after":after.xyz,"odom_before_rpy":before.rpy,"odom_after_rpy":after.rpy,"odom_before_ns":before.stamp_ns,"odom_after_ns":after.stamp_ns,
             "native_query_retries":retry_notes}
        world_checks.append(row)
        check_world_pose(xyz,before.xyz,after.xyz)
        if profile.turning:
            check_world_heading(rpy[2],before.rpy[2],after.rpy[2])
        print(f"PASS: native Gazebo model pose ({label}): xyz={xyz}; streamed={after.xyz}.",flush=True)
        # This is a visualization diagnostic, not a replacement for a native
        # physics pose. SceneBroadcaster publishes poses but we cannot inspect
        # the remote GUI renderer itself. Keep a separate result.
        try:
            topic=f"/world/{WORLD}/dynamic_pose/info"
            output=subprocess.run(["gz","topic","--echo","--topic",topic,"-n","1","--json-output"],
                capture_output=True,text=True,check=True,timeout=4).stdout
            scene_xyz=scene_model_position(output)
        except (ValueError,TypeError,KeyError,subprocess.SubprocessError) as exc:
            scene_xyz=None
            row["scene"]={"status":"unavailable","reason":str(exc)}
            monitor.scene_status="unavailable"
            print(f"WARNING: scene pose diagnostic unavailable ({label}): {exc}",flush=True)
        scene_after=guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
        check_world_pose(xyz,before.xyz,scene_after.xyz)
        if profile.turning:
            check_world_heading(rpy[2],before.rpy[2],scene_after.rpy[2])
        if scene_xyz is not None:
            error=math.dist(scene_xyz,xyz)
            status="match" if error<=.010 else "mismatch"
            row["scene"]={"status":status,"xyz":scene_xyz,"difference_m":error}
            monitor.scene_status=status
            print(f"SCENE DIAGNOSTIC ({label}): {status}; xyz={scene_xyz}; native difference={error*1000:.1f} mm.",flush=True)
        return xyz

    def release_support():
        info=subprocess.run(["gz","topic","--info","--topic",RELEASE],check=True,capture_output=True,text=True,timeout=5).stdout
        if "gz.msgs.Empty" not in info:
            raise RuntimeError("Support release interface unavailable")
        subprocess.run(["gz","topic","-t",RELEASE,"-m","gz.msgs.Empty","-p"," "],check=True,timeout=10)

    try:
        node.verify_controllers()
        monitor.check_publishers()
        supported_pose(stream)
        if any(monitor.count_publishers(t)!=1 for t in (POSE_TOPIC,"/clock")):
            raise RuntimeError("Expected one pose and simulation clock publisher")
        node.move(nominal,"supported nominal pose")
        startup["contact_publishers"]=monitor.wait_contact_publishers()
        gate.set("READY","Ready: click Run")
        print("READY: waiting for Run command.",flush=True)
        if args.auto_run:
            gate.run()
        deadline=time.monotonic()+900
        while gate.snapshot()["state"]=="READY":
            if time.monotonic()>deadline:
                raise RuntimeError("Run command timed out")
            supported_pose(stream)
            time.sleep(.10)
        # Only release after an explicit Run or the deliberate CI auto-run option.
        supported_pose(stream)
        print("Releasing simulation support; no gait commands yet.",flush=True)
        released=True  # release attempted; pause on any subsequent failure
        startup["release_attempts"]=1
        release_support()
        settle(node,stream,nominal)
        sample=guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
        startup["first_settled_xyz"]=sample.xyz
        # A one-shot transport request can be missed. Retry only if still
        # at the original supported pose, before any gait is sent.
        if abs(sample.xyz[2]-HEIGHT)<=.015:
            supported_pose(stream)
            print("WARNING: body still at supported height; repeating release once.",flush=True)
            startup["release_attempts"]=2
            release_support()
            settle(node,stream,nominal)
        start_xyz,start_rpy,start_feet,_,_=observation(node,stream,g,m,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
        startup.update(settled_xyz=start_xyz,settled_rpy=start_rpy)
        print(f"Settled body: xyz={start_xyz}; rpy={start_rpy}",flush=True)
        if not .34<=start_xyz[2]<=.38 or max(map(abs,start_rpy))>.05:
            raise RuntimeError(f"Standing start is not nominal after release: {start_xyz}, {start_rpy}")
        def native_check(legs):
            print("WARNING: no ROS contact messages; checking actual Gazebo contact sensors directly.",flush=True)
            ground_contacts(legs)
        contact_source=initial_contact_source(monitor.contacts,native_check,time.monotonic())
        startup["contact_source"]=contact_source
        print(f"PASS: all four start contacts verified via {contact_source}.",flush=True)
        monitor.origin=start_xyz
        monitor.origin_yaw=start_rpy[2]
        cycle_xyz,cycle_rpy,cycle_feet=start_xyz,start_rpy,start_feet
        world_origin=query_world_pose("start")
        world_origin_yaw=world_checks[-1]["world_rpy"][2]
        previous_world=world_origin
        previous_world_yaw=world_origin_yaw
        if profile.turning:
            monitor.native_heading_deg=0.
        else:
            monitor.native_travel=0.
        for cycle in range(1,profile.cycles+1):
            speed=gate.snapshot()["speed"]  # selection is locked until verified STOPPED
            stages,info=speed_plans[speed]
            print(f"Cycle {cycle}/{profile.cycles}: walking ({speed})",flush=True)
            wall_start=time.monotonic()
            sim_start=guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit).stamp_ns
            lifts=placements=0
            for stage in stages:
                error=run_stage(node,stream,stage,body_samples,cycle,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
                support=[l for l in LEGS if l!=stage.swing] if stage.kind=="lift" else list(LEGS)
                # Wait for a fresh positive message, not merely an old cached contact.
                verify_contacts(support)
                xyz,rpy,feet,com,q=observation(node,stream,g,m,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
                record={"cycle":cycle,"speed":speed,"stage":stage.label,"xyz":xyz,"rpy":rpy,"feet":feet,"com":com,
                        "max_tracking_error_rad":error,"observed_support_contacts":support,"contact_source":contact_source}
                records.append(record)
                expected=world_point(stage.body,cycle_xyz,(0.,0.,cycle_rpy[2])) if profile.turning else (
                    cycle_xyz[0]+stage.body[0],cycle_xyz[1]+stage.body[1])
                if math.dist(xyz[:2],expected[:2])>.065:
                    raise RuntimeError(f"{stage.label}: body failed weight transfer: {xyz}")
                if profile.turning and abs(angle_delta(rpy[2],cycle_rpy[2]+stage.yaw_rad))>.12:
                    raise RuntimeError(f"{stage.label}: body heading deviates from planned stage: {rpy[2]}")
                if stage.kind=="lift":
                    clearance=feet[stage.swing][2]-cycle_feet[stage.swing][2]
                    observed_margin=margin(com,[feet[l] for l in support])
                    record.update(estimated_clearance_m=clearance,estimated_support_margin_m=observed_margin)
                    if clearance<.020 or observed_margin<.015:
                        raise RuntimeError(f"{stage.label}: insufficient clearance or support margin {clearance}, {observed_margin}")
                    lifts+=1
                elif stage.kind=="place":
                    if profile.turning:
                        target=world_point(stage.feet[stage.swing],cycle_xyz,(0.,0.,cycle_rpy[2]))
                        advance=placement_projection(cycle_feet[stage.swing],feet[stage.swing],target)
                    else:
                        advance=profile.direction*(feet[stage.swing][0]-cycle_feet[stage.swing][0])
                    record["estimated_foot_advance_m"]=advance
                    if advance<profile.min_stage_foot_m:
                        raise RuntimeError(f"{stage.label}: insufficient advance {advance}")
                    placements+=1
            final_xyz,final_rpy,final_feet,_,final_joints=observation(node,stream,g,m,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
            if profile.turning:
                metrics=turn_cycle_metrics(cycle_xyz,cycle_rpy[2],cycle_feet,final_xyz,final_rpy,final_feet,
                                           final_joints,nominal,profile.turn_rad,profile.min_foot_m)
            else:
                metrics=cycle_metrics(cycle_xyz,cycle_feet,final_xyz,final_rpy,final_feet,final_joints,nominal,
                                      profile.min_cycle_m,profile.max_cycle_m,profile.min_foot_m,profile.direction)
            if lifts!=4 or placements!=4:
                raise RuntimeError("Incomplete cycle")
            world_xyz=query_world_pose(f"cycle {cycle}")
            world_yaw=world_checks[-1]["world_rpy"][2]
            if profile.turning:
                world_advance=rotation_advance(previous_world,world_xyz,previous_world_yaw,world_yaw,profile.direction)
                cumulative,world_drift=validate_turn_course(world_origin,world_xyz,world_origin_yaw,world_yaw,profile.direction,False)
                monitor.native_heading_deg=profile.direction*math.degrees(cumulative)
                native_metrics={"native_world_turn_rad":world_advance,"native_world_cumulative_turn_rad":cumulative,
                                "native_world_heading_deg":monitor.native_heading_deg}
                print(f"PASS: native world cycle {cycle}: turn={math.degrees(world_advance):.2f} deg; cumulative signed={monitor.native_heading_deg:.2f} deg; centre shift={world_drift*1000:.1f} mm.",flush=True)
            else:
                world_advance=world_cycle_advance(previous_world,world_xyz,profile.min_cycle_m,profile.max_cycle_m,profile.direction)
                monitor.native_travel=profile.direction*(world_xyz[0]-world_origin[0])
                world_lateral=abs(world_xyz[1]-world_origin[1])
                if world_lateral>.035:
                    raise RuntimeError(f"Native Gazebo lateral drift exceeds limit: {world_lateral:.4f}")
                native_metrics={"native_world_advance_m":world_advance,"native_world_cumulative_m":monitor.native_travel}
                print(f"PASS: native world cycle {cycle}: advance={world_advance*1000:.1f} mm; cumulative={monitor.native_travel*1000:.1f} mm.",flush=True)
            previous_world,previous_world_yaw=world_xyz,world_yaw
            sim_end=guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit).stamp_ns
            timing=cycle_timing(sim_start,sim_end,wall_start,time.monotonic(),world_advance,turning=profile.turning)
            cycles.append({"cycle":cycle,"speed":speed,"planned_cycle_s":info["planned_cycle_s"],**timing,**metrics,"lifts":lifts,"placements":placements,
                           "native_world_xyz":world_xyz,**native_metrics})
            monitor.timing=summarize_timing(cycles,turning=profile.turning)
            if profile.turning:
                print(f"SPEED METRIC: cycle {cycle} {speed}; sim={timing['active_sim_s']:.2f}s; turn={math.degrees(timing['verified_turn_radps']):.4f} deg/s.",flush=True)
                print(f"PASS: cycle {cycle}/{profile.cycles}: measured turn={math.degrees(metrics['body_turn_rad']):.2f} deg.",flush=True)
            else:
                print(f"SPEED METRIC: cycle {cycle} {speed}; sim={timing['active_sim_s']:.2f}s; wall={timing['active_wall_s']:.2f}s; forward={timing['verified_forward_mps']:.5f} m/s.",flush=True)
                print(f"PASS: cycle {cycle}/{profile.cycles}: advance={metrics['body_advance_m']*1000:.1f} mm; "
                      f"cumulative={profile.direction*(final_xyz[0]-start_xyz[0])*1000:.1f} mm.",flush=True)
            cycle_xyz,cycle_rpy,cycle_feet=final_xyz,final_rpy,final_feet
            done,stopped=gate.cycle_finished()
            if not done:
                continue
            if profile.turning:
                advance,lateral=validate_turn_course(start_xyz,final_xyz,start_rpy[2],final_rpy[2],profile.direction,not stopped)
                validate_turn_course(world_origin,world_xyz,world_origin_yaw,world_yaw,profile.direction,not stopped)
            else:
                advance=profile.direction*(final_xyz[0]-start_xyz[0])
                lateral=abs(final_xyz[1]-start_xyz[1])
                if lateral>.035 or (not stopped and (not profile.min_full_m<=advance<=profile.max_full_m or not profile.min_full_m<=monitor.native_travel<=profile.max_full_m)):
                    raise RuntimeError(f"Cumulative displacement outside bounds: odometry={advance}, native={monitor.native_travel}, lateral={lateral}")
            _,joint_stamp=node.fresh_state()
            hold=HoldRecorder(guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit),joint_stamp,final_xyz,
                              heading_ref=final_rpy[2] if profile.turning else 0.,yaw_tolerance=.025 if profile.turning else .12)
            hold_samples=hold.samples
            deadline=time.monotonic()+90
            elapsed=0.
            while elapsed<10.:
                if time.monotonic()>deadline:
                    raise RuntimeError("Hold timed out")
                q,stamp=node.fresh_state(hold.last_joint)
                sample=guard(stream,hold.last,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
                elapsed=hold.record(sample,stamp,max(abs(q[n]-nominal[n]) for n in JOINTS))
                time.sleep(.05)
            hold_summary=hold.summary()
            verify_contacts(LEGS)
            held_world=query_world_pose(f"hold after cycle {cycle}")
            if math.dist(held_world,world_xyz)>.015:
                raise RuntimeError("Native Gazebo pose drift during hold exceeds limit")
            held_yaw=world_checks[-1]["world_rpy"][2]
            if profile.turning:
                if abs(angle_delta(held_yaw,world_yaw))>.025:
                    raise RuntimeError("Native Gazebo heading drift during hold exceeds limit")
                native_turn,centre_offset=validate_turn_course(world_origin,held_world,world_origin_yaw,held_yaw,profile.direction,not stopped)
                monitor.native_heading_deg=profile.direction*math.degrees(native_turn)
                final_metrics={"body_turn_rad":advance,"native_world_turn_rad":native_turn,
                               "signed_heading_change_deg":monitor.native_heading_deg,"centre_drift_m":centre_offset}
            else:
                monitor.native_travel=profile.direction*(held_world[0]-world_origin[0])
                if not stopped and not profile.min_full_m<=monitor.native_travel<=profile.max_full_m:
                    raise RuntimeError("Final native world travel outside target range")
                final_metrics={"body_advance_m":advance,"lateral_drift_m":lateral,"native_world_advance_m":monitor.native_travel}
            state="STOPPED" if stopped else "COMPLETE"
            holds.append({"after_cycle":cycle,"state":state,"summary":hold_summary,
                          "native_world_xyz":held_world,"samples":hold_samples})
            summary={"profile":profile.__dict__,"speed_plans":speed_info,"timing":monitor.timing,"status":"pass","state":state,"cycles_completed":len(cycles),**final_metrics,
                     "cycles":cycles,"stages":records,"hold":hold_summary,
                     "pose_stream":stream.diagnostics(),"contact_messages":monitor.contacts.message_counts(),
                     "contact_source":contact_source,"startup":startup,
                     "body_pose_samples":body_samples,"hold_samples":hold_samples,"holds":holds,
                     "native_world_start_xyz":world_origin,"native_world_end_xyz":held_world,
                     "world_pose_checks":world_checks}
            payload=json.dumps(summary,indent=2)+"\n"
            (out/f"checkpoint-{cycle:02d}.json").write_text(payload)
            tmp_summary=out/"summary.tmp"
            tmp_summary.write_text(payload)
            tmp_summary.replace(out/"summary.json")
            gate.set(state,"Stable standing verified; click Run to resume" if stopped else "Stable standing verified")
            if profile.turning:
                print(f"METRICS: signed heading={monitor.native_heading_deg:.2f} deg; native centre drift={centre_offset*1000:.1f} mm; hold={hold_summary['duration_s']:.2f}s.",flush=True)
                complete_message=f"PASS: RadScout bounded {abs(profile.heading_target_deg):.0f} degree {profile.motion} turn."
            else:
                print(f"METRICS: body advance={advance*1000:.1f} mm; native Gazebo={monitor.native_travel*1000:.1f} mm; lateral={lateral*1000:.1f} mm; "
                      f"hold={hold_summary['duration_s']:.2f}s; observations={hold_summary['observations']}; "
                      f"max pose gap={hold_summary['max_pose_gap_s']:.3f}s.",flush=True)
                complete_message=f"PASS: RadScout bounded {profile.target_m*100:.0f} cm {profile.motion} walk."
            print("PASS: RadScout operator stop and stable hold." if stopped else complete_message,flush=True)
            if not stopped:
                break
            # Stay at the verified stop pose. No support reattach, no reset, no
            # additional motion until the Run service explicitly accepts resume.
            while rclpy.ok() and gate.snapshot()["state"]=="STOPPED":
                current=guard(stream,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
                if math.dist(current.xyz,final_xyz)>.015 or (profile.turning and abs(angle_delta(current.rpy[2],final_rpy[2]))>.025):
                    raise RuntimeError("Body drifted from verified stopped position")
                time.sleep(.2)
            if not rclpy.ok():
                return 130
            verify_contacts(LEGS)
            cycle_xyz,cycle_rpy,cycle_feet,_,cycle_joints=observation(node,stream,g,m,radius=profile.radius_m,yaw_limit=profile.yaw_limit)
            if math.dist(cycle_xyz,final_xyz)>.015 or max(abs(cycle_joints[n]-nominal[n]) for n in JOINTS)>.08:
                raise RuntimeError("Resume precondition failed: robot moved away from verified nominal stop")
            resumed_world=query_world_pose(f"resume after cycle {cycle}")
            if math.dist(resumed_world,held_world)>.015 or (profile.turning and abs(angle_delta(world_checks[-1]["world_rpy"][2],held_yaw))>.025):
                raise RuntimeError("Native world position changed while stopped")
            # Keep previous_world at the preceding cycle endpoint so any drift
            # while stopped cannot be counted separately as commanded progress.
            print(f"PASS: resuming at cycle {cycle+1}; support remains released.",flush=True)
        if not args.auto_run and not args.exit_on_complete:
            while rclpy.ok():
                time.sleep(.2)
        return 0
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        gate.set("FAILED",str(exc))
        (out/"failure.json").write_text(json.dumps({"profile":profile.__dict__,"speed_plans":speed_info,"timing":monitor.timing,"reason":str(exc),"cycles":cycles,"stages":records,
            "body_pose_samples":body_samples,"hold_samples":hold_samples,"pose_stream":stream.diagnostics(),
            "contact_messages":monitor.contacts.message_counts(),"contact_source":contact_source,
            "startup":startup,"holds":holds,"world_pose_checks":world_checks},indent=2)+"\n")
        print(f"FAIL: {exc}",flush=True)
        if released:
            try:
                subprocess.run(["gz","service","-s",f"/world/{WORLD}/control","--reqtype","gz.msgs.WorldControl",
                    "--reptype","gz.msgs.Boolean","--timeout","3000","--req","pause: true"],timeout=5,check=False)
            except subprocess.SubprocessError:
                pass
        if not args.auto_run and not args.exit_on_complete:
            print("Session failed; no further gait commands. Failure evidence retained. Close with Ctrl+C.",flush=True)
            # Preserve the FAILED telemetry and paused simulation for diagnosis.
            # No commands can re-enter RUNNING from FAILED.
            try:
                while rclpy.ok():
                    time.sleep(.2)
            except KeyboardInterrupt:
                pass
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
