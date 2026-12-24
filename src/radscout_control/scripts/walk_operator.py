#!/usr/bin/env python3
"""Bounded operator-controlled 25 cm simulation walk; stop at a stable cycle boundary."""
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

from build_standing import WORLD, HEIGHT, RELEASE, POSE_TOPIC, POSE_FRAME
from check_step import PoseSubscriber, guard, supported_pose, settle, run_stage, observation, ground_contacts
from check_fixture import FixtureCheck
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import plan_step, mass_properties, margin
from walk_cycle import cycle_metrics
from pose_stream import HoldRecorder
from operator_core import CYCLES, TARGET_M, RADIUS_M, WalkGate, ContactBuffer, scaled_plan, initial_contact_source


class WalkMonitor(PoseSubscriber):
    def __init__(self,gate):
        super().__init__()
        self.gate=gate
        self.contacts=ContactBuffer()
        self.origin=None
        self.points=[]
        self.path=RosPath()
        self.path.header.frame_id=POSE_FRAME
        self.path_pub=self.create_publisher(RosPath,"/radscout/walk/path",5)
        self.telemetry=self.create_publisher(String,"/radscout/walk/telemetry",5)
        self.run_srv=self.create_service(Trigger,"/radscout/walk/run",self.on_run)
        self.stop_srv=self.create_service(Trigger,"/radscout/walk/stop",self.on_stop)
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

    def publish_telemetry(self):
        values=self.gate.snapshot()
        values.update({"target_m":TARGET_M,"forward_m":None,"lateral_m":None,"path":[]})
        try:
            sample=self.buffer.fresh(timeout=0.,require_clock=True)
            if self.origin is not None:
                x,y=sample.xyz[:2]
                values["forward_m"]=x-self.origin[0]
                values["lateral_m"]=y-self.origin[1]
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
        self.telemetry.publish(String(data=json.dumps(values)))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--auto-run",action="store_true",help="CI mode: request Run automatically")
    p.add_argument("--report-dir",type=Path)
    p.add_argument("--exit-on-complete",action="store_true",help="Exit after saving evidence (headless regression)")
    args=p.parse_args(remove_ros_args(args=sys.argv)[1:])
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
    stages=scaled_plan(plan_step(g,m,nominal),nominal)
    (out/"plan.json").write_text(json.dumps([s.__dict__ for s in stages],indent=2)+"\n")
    gate=WalkGate()
    rclpy.init()
    monitor=WalkMonitor(gate)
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
        sample=guard(stream,radius=RADIUS_M)
        startup["first_settled_xyz"]=sample.xyz
        # A one-shot transport request can be missed. Retry only if still
        # at the original supported pose, before any gait is sent.
        if abs(sample.xyz[2]-HEIGHT)<=.015:
            supported_pose(stream)
            print("WARNING: body still at supported height; repeating release once.",flush=True)
            startup["release_attempts"]=2
            release_support()
            settle(node,stream,nominal)
        start_xyz,start_rpy,start_feet,_,_=observation(node,stream,g,m,radius=RADIUS_M)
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
        cycle_xyz,cycle_feet=start_xyz,start_feet
        for cycle in range(1,CYCLES+1):
            print(f"Cycle {cycle}/{CYCLES}: walking",flush=True)
            lifts=placements=0
            for stage in stages:
                error=run_stage(node,stream,stage,body_samples,cycle,radius=RADIUS_M)
                support=[l for l in LEGS if l!=stage.swing] if stage.kind=="lift" else list(LEGS)
                # Wait for a fresh positive message, not merely an old cached contact.
                verify_contacts(support)
                xyz,rpy,feet,com,q=observation(node,stream,g,m,radius=RADIUS_M)
                record={"cycle":cycle,"stage":stage.label,"xyz":xyz,"rpy":rpy,"feet":feet,"com":com,
                        "max_tracking_error_rad":error,"observed_support_contacts":support,"contact_source":contact_source}
                records.append(record)
                if math.dist((xyz[0]-cycle_xyz[0],xyz[1]-cycle_xyz[1]),stage.body[:2])>.065:
                    raise RuntimeError(f"{stage.label}: body failed weight transfer: {xyz}")
                if stage.kind=="lift":
                    clearance=feet[stage.swing][2]-cycle_feet[stage.swing][2]
                    observed_margin=margin(com,[feet[l] for l in support])
                    record.update(estimated_clearance_m=clearance,estimated_support_margin_m=observed_margin)
                    if clearance<.020 or observed_margin<.015:
                        raise RuntimeError(f"{stage.label}: insufficient clearance or support margin {clearance}, {observed_margin}")
                    lifts+=1
                elif stage.kind=="place":
                    advance=feet[stage.swing][0]-cycle_feet[stage.swing][0]
                    record["estimated_foot_advance_m"]=advance
                    if advance<.010:
                        raise RuntimeError(f"{stage.label}: insufficient advance {advance}")
                    placements+=1
            final_xyz,final_rpy,final_feet,_,final_joints=observation(node,stream,g,m,radius=RADIUS_M)
            metrics=cycle_metrics(cycle_xyz,cycle_feet,final_xyz,final_rpy,final_feet,final_joints,nominal)
            if lifts!=4 or placements!=4:
                raise RuntimeError("Incomplete cycle")
            cycles.append({"cycle":cycle,**metrics,"lifts":lifts,"placements":placements})
            print(f"PASS: cycle {cycle}/{CYCLES}: advance={metrics['body_advance_m']*1000:.1f} mm; "
                  f"cumulative={(final_xyz[0]-start_xyz[0])*1000:.1f} mm.",flush=True)
            cycle_xyz,cycle_feet=final_xyz,final_feet
            done,stopped=gate.cycle_finished()
            if done:
                break
        advance=final_xyz[0]-start_xyz[0]
        lateral=abs(final_xyz[1]-start_xyz[1])
        if lateral>.035 or (not stopped and not .225<=advance<=.32):
            raise RuntimeError(f"Cumulative displacement outside bounds: {advance}, {lateral}")
        _,joint_stamp=node.fresh_state()
        hold=HoldRecorder(guard(stream,radius=RADIUS_M),joint_stamp,final_xyz)
        hold_samples=hold.samples
        deadline=time.monotonic()+90
        elapsed=0.
        while elapsed<10.:
            if time.monotonic()>deadline:
                raise RuntimeError("Hold timed out")
            q,stamp=node.fresh_state(hold.last_joint)
            sample=guard(stream,hold.last,radius=RADIUS_M)
            elapsed=hold.record(sample,stamp,max(abs(q[n]-nominal[n]) for n in JOINTS))
            time.sleep(.05)
        hold_summary=hold.summary()
        verify_contacts(LEGS)
        state="STOPPED" if stopped else "COMPLETE"
        summary={"status":"pass","state":state,"cycles_completed":len(cycles),"body_advance_m":advance,
                 "lateral_drift_m":lateral,"cycles":cycles,"stages":records,"hold":hold_summary,
                 "pose_stream":stream.diagnostics(),"contact_messages":monitor.contacts.message_counts(),
                 "contact_source":contact_source,"startup":startup,
                 "body_pose_samples":body_samples,"hold_samples":hold_samples}
        (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        gate.set(state,"Stable standing verified")
        print(f"METRICS: body advance={advance*1000:.1f} mm; lateral={lateral*1000:.1f} mm; "
              f"hold={hold_summary['duration_s']:.2f}s; observations={hold_summary['observations']}; "
              f"max pose gap={hold_summary['max_pose_gap_s']:.3f}s.",flush=True)
        print("PASS: RadScout operator stop and stable hold." if stopped else "PASS: RadScout bounded 25 cm forward walk.",flush=True)
        if not args.auto_run and not args.exit_on_complete:
            # Keep the panel and path available after the experiment; no new motion.
            while rclpy.ok():
                time.sleep(.2)
        return 0
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        gate.set("FAILED",str(exc))
        (out/"failure.json").write_text(json.dumps({"reason":str(exc),"cycles":cycles,"stages":records,
            "body_pose_samples":body_samples,"hold_samples":hold_samples,"pose_stream":stream.diagnostics(),
            "contact_messages":monitor.contacts.message_counts(),"contact_source":contact_source,
            "startup":startup},indent=2)+"\n")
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
