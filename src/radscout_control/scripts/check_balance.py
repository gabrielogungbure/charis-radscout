#!/usr/bin/env python3
"""Isolated simulation-only four-foot IMU posture recovery qualification."""
import argparse
import fcntl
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
from rclpy.utilities import remove_ros_args
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Empty, String
from ament_index_python.packages import get_package_share_directory
import xacro

from balance_core import (ImuBuffer, BIASES, correction, nominal_feet, posture_stage,
                          TILT_TOLERANCE)
from build_standing import WORLD, IMU_TOPIC, POSE_TOPIC
from check_step import PoseSubscriber, supported_pose, guard, ground_contacts, run_stage, observation
from check_fixture import FixtureCheck
from teleop_operator import verify_release_bridge, arm_and_settle, native_pose, hold_standing
from operator_core import ContactBuffer, initial_contact_source
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import mass_properties, margin
from pose_stream import HoldRecorder

STATUS_TOPIC="/radscout/balance/status"


class BalanceMonitor(PoseSubscriber):
    scope="posture"
    arena_radius=.075
    translation_limit_m=.050

    def __init__(self):
        super().__init__()
        self.imu=ImuBuffer()
        self.imu_sub=self.create_subscription(Imu,IMU_TOPIC,self.on_imu,qos_profile_sensor_data)
        self.contacts=ContactBuffer()
        self.contact_subs=[self.create_subscription(Contacts,f"/radscout/walk/contact/{leg}",
            lambda msg,leg=leg:self.contacts.ingest(leg,[(c.collision1.name,c.collision2.name) for c in msg.contacts]),
            qos_profile_sensor_data) for leg in LEGS]
        self.release_pub=self.create_publisher(Empty,"/radscout/teleop/release",1)
        self.status_pub=self.create_publisher(String,STATUS_TOPIC,10)
        self.arming_last=None
        self.gate=self  # use only the measured arming dialogue, not teleop services
        self.phase="STARTUP"
        self.command=(0.,0.)
        self.contact_source=None
        self.reference=None
        self.latest=None
        self.contact_last=None
        self.create_timer(.2,self.publish)

    def on_imu(self,msg,info):
        q=msg.orientation;w=msg.angular_velocity;a=msg.linear_acceleration
        self.imu.ingest(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,msg.header.frame_id,
                        (q.x,q.y,q.z,q.w),(w.x,w.y,w.z),(a.x,a.y,a.z),publisher=info.get("publisher_gid"))

    def check_publishers(self):
        super().check_publishers()
        if self.count_publishers(IMU_TOPIC)>1:
            self.imu.fail("Multiple IMU publishers")
        for l in LEGS:
            if self.count_publishers(f"/radscout/walk/contact/{l}")>1:
                self.imu.fail(f"Multiple contact publishers: {l}")

    def arming_detail(self,message):
        self.phase="ARMING — "+message

    def publish(self):
        # Publish status only from verified samples; stale data is never called live.
        data={"scope":self.scope,"phase":self.phase,"command_rad":self.command,"contact_source":self.contact_source,
              "contact_last":self.contact_last,"sample":self.latest,
              "walk_metrics":getattr(self,"walk_metrics",None)}
        try:
            pose=self.buffer.fresh(timeout=0.,require_clock=True)
            imu=self.imu.checked(pose)
            data["live"]={"rpy":imu.rpy,"gyro":imu.gyro,"xyz":pose.xyz,
                          "stamp_ns":imu.stamp_ns}
        except RuntimeError:
            data["live"]=None
        self.status_pub.publish(String(data=json.dumps(data,allow_nan=False)))

    def wait_sensor(self):
        deadline=time.monotonic()+35.
        last=None
        while time.monotonic()<deadline:
            try:
                pose=supported_pose(self.buffer)
                if all(self.count_publishers(t)==1 for t in (IMU_TOPIC,POSE_TOPIC,"/clock",
                    *(f"/radscout/walk/contact/{l}" for l in LEGS))):
                    imu=self.imu.checked(pose)
                    if .0<=math.hypot(*imu.gyro)<.1 and 8.<math.hypot(*imu.acceleration)<12.:
                        if last is not None and imu.stamp_ns>last:
                            print("PASS: advancing IMU, independent body pose and four contact publishers.",flush=True)
                            return
                        last=imu.stamp_ns
            except RuntimeError:
                pass
            time.sleep(.1)
        raise RuntimeError(f"Balance sensor startup failed: {self.imu.error or 'missing or invalid IMU'}")

    def guard_sample(self,pose):
        imu=self.imu.checked(pose)
        if not .33<=pose.xyz[2]<=.39 or abs(pose.rpy[2])>.08 or math.hypot(*pose.xyz[:2])>self.arena_radius:
            raise RuntimeError("Body height, translation or heading outside posture guard")
        if self.reference is not None and math.dist(pose.xyz[:2],self.reference[:2])>self.translation_limit_m:
            raise RuntimeError("Translation exceeded stationary posture bound")
        self.latest={"stamp_ns":imu.stamp_ns,"imu_rpy":imu.rpy,"odom_rpy":pose.rpy,
                     "gyro_rad_s":imu.gyro,"acceleration_m_s2":imu.acceleration,"xyz":pose.xyz}
        return imu


def pause(quiet=False):
    try:
        subprocess.run(["gz","service","-s",f"/world/{WORLD}/control","--reqtype","gz.msgs.WorldControl",
            "--reptype","gz.msgs.Boolean","--timeout","1000" if quiet else "3000","--req","pause: true"],timeout=2 if quiet else 5,check=False,
            stdout=subprocess.DEVNULL if quiet else None,stderr=subprocess.DEVNULL if quiet else None)
    except subprocess.SubprocessError:
        pass


def main(trial_fn=None,description=__doc__,configure_parser=None):
    p=argparse.ArgumentParser(description=description)
    p.add_argument("--report-dir",type=Path)
    if configure_parser is not None:configure_parser(p)
    args=p.parse_args(remove_ros_args(args=sys.argv)[1:])
    if os.environ.get("ROS_DOMAIN_ID")!="78" or os.environ.get("GZ_PARTITION")!=WORLD:
        raise SystemExit("Use the dedicated balance world and isolated environment.")
    import stat
    directory=Path("/tmp")/f"radscout-launch-{os.getuid()}"
    directory.mkdir(mode=0o700,exist_ok=True)
    info=directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid!=os.getuid() or info.st_mode & 0o077:
        raise SystemExit("Unsafe RadScout lock directory")
    fd=os.open(directory/"balance-check.lock",os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW|os.O_CLOEXEC,0o600)
    with os.fdopen(fd,"a") as f:
        try:
            fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("A balance acceptance trial is already running.")
        return (trial_fn or trial)(args)


def trial(args):
    parent=Path("log/radscout-balance");parent.mkdir(parents=True,exist_ok=True)
    out=args.report_dir or Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    out.mkdir(parents=True,exist_ok=True)
    if any((out/p).exists() for p in ("summary.json","failure.json","arming.jsonl","recovery.jsonl","hold.jsonl")):
        raise SystemExit("Refusing to overwrite previous evidence")
    print(f"Balance evidence directory: {out.resolve()}",flush=True)
    def log(name,data):
        with (out/name).open("a") as f:
            f.write(json.dumps(data,allow_nan=False)+"\n")
    share=Path(get_package_share_directory("radscout_description"))
    nominal=json.loads((share/"config/nominal_pose.json").read_text())["joint_positions"]
    root=ET.fromstring(xacro.process_file(str(share/"urdf/radscout.urdf.xacro")).toxml())
    g,m=load_geometries(root),mass_properties(root)
    feet=nominal_feet(g,nominal)
    # Validate the intentional perturbations before release.
    for bias in BIASES:
        posture_stage(g,m,feet,(0.,0.),bias,"preflight")
    rclpy.init()
    monitor=BalanceMonitor()
    executor=SingleThreadedExecutor()
    executor.add_node(monitor)
    worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
    stream=monitor.buffer
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream))
    released=False
    try:
        monitor.wait_sensor() # refuses an ordinary standing/teleop world
        node.verify_controllers()
        supported_pose(stream)
        node.move(nominal,"supported nominal pose")
        verify_release_bridge(monitor)
        released=True
        arm_and_settle(node,monitor,nominal,log)
        monitor.contact_source=initial_contact_source(monitor.contacts,ground_contacts,time.monotonic())
        def contact_check(legs=LEGS):
            if monitor.contact_source=="native_gazebo":
                ground_contacts(legs)
            else:
                monitor.contacts.wait(legs,time.monotonic())
            monitor.contact_last={"feet":list(legs),"sim_stamp_ns":stream.fresh(require_clock=True).stamp_ns}
        monitor.phase="INITIAL HOLD"
        reference,_=hold_standing(node,stream,nominal,contact_check,native_pose(stream))
        monitor.reference=reference[0]
        first=observation(node,stream,g,m,radius=.075,yaw_limit=.08)
        foot_reference=first[2]
        command=(0.,0.)
        rows=[]
        def endpoint(label):
            contact_check()
            xyz,rpy,observed_feet,com,q=observation(node,stream,g,m,radius=.075,yaw_limit=.08)
            pose=guard(stream,radius=.075,yaw_limit=.08)
            imu=monitor.guard_sample(pose)
            if math.hypot(*imu.gyro)>.15 or not 8.<math.hypot(*imu.acceleration)<12.:
                raise RuntimeError("Endpoint not settled or invalid stationary acceleration")
            observed_margin=margin(com,[observed_feet[l] for l in LEGS])
            foot_drift=max(math.dist(observed_feet[l],foot_reference[l]) for l in LEGS)
            if observed_margin<.035 or foot_drift>.025:
                raise RuntimeError(f"Insufficient reconstructed support or excess foot drift: {observed_margin:.4f}, {foot_drift:.4f}")
            return {"phase":label,"command_rad":command,"imu_rpy_rad":imu.rpy,"odom_rpy_rad":pose.rpy,
                     "gyro_rad_s":imu.gyro,"acceleration_m_s2":imu.acceleration,"xyz_m":pose.xyz,
                     "stamp_ns":imu.stamp_ns,"support_margin_m":observed_margin,
                     "max_fk_foot_drift_m":foot_drift,"contacts":list(LEGS),"joint_positions":q}
        def execute(target,label):
            nonlocal command
            stage,plan=posture_stage(g,m,feet,command,target,label)
            monitor.phase=label;monitor.command=target
            # Recheck contact at every action boundary. During the action, IMU
            # freshness, tilt, rate and odometry bounds are checked every loop.
            contact_check()
            samples=[];imu_samples=[]
            def action_guard(pose):
                imu=monitor.guard_sample(pose)
                if not imu_samples or imu.stamp_ns>imu_samples[-1]["stamp_ns"]:
                    imu_samples.append(dict(monitor.latest))
            tracking=run_stage(node,stream,stage,samples,radius=.075,yaw_limit=.08,extra_guard=action_guard)
            command=target
            # Allow mechanical settling using advancing simulation time.
            start=guard(stream,radius=.075,yaw_limit=.08).stamp_ns
            deadline=time.monotonic()+15.
            last=start
            while last-start<500_000_000:
                if time.monotonic()>deadline: raise RuntimeError("Posture settling timed out")
                s=guard(stream,last,radius=.075,yaw_limit=.08);monitor.guard_sample(s);last=s.stamp_ns
            row=endpoint(label)
            row.update(plan=plan,tracking_error_rad=tracking,action_pose_samples=samples,action_imu_samples=imu_samples)
            log("recovery.jsonl",row);rows.append(row)
            print(f"{label}: measured roll={math.degrees(row['imu_rpy_rad'][0]):+.2f}°, "
                  f"pitch={math.degrees(row['imu_rpy_rad'][1]):+.2f}°, contacts=4/4; "
                  f"FK drift={1000*row['max_fk_foot_drift_m']:.1f} mm.",flush=True)
            return row

        results=[]
        for index,bias in enumerate(BIASES,1):
            row=execute(bias,f"BIAS {index}")
            initial=math.hypot(*row["imu_rpy_rad"][:2])
            axis=0 if index==1 else 1
            # A planned tilt is not evidence unless actually measured in the correct direction.
            if row["imu_rpy_rad"][axis]*math.copysign(1.,bias[axis])<.040 or initial>.10:
                raise RuntimeError("Intentional posture bias not observed in simulated body")
            for step in range(1,7):
                next_cmd=correction(command,row["imu_rpy_rad"][:2])
                row=execute(next_cmd,f"RECOVERY {index}.{step}")
                error=math.hypot(*row["imu_rpy_rad"][:2])
                if error<=TILT_TOLERANCE and error<=.30*initial:
                    break
            else:
                raise RuntimeError("IMU feedback failed to recover level posture within six corrections")
            results.append({"bias_rad":bias,"initial_error_rad":initial,"final_error_rad":error,
                            "corrections":step,"reduction_percent":100*(1-error/initial)})
            print(f"PASS: bias {index} reduced measured tilt by {results[-1]['reduction_percent']:.1f}%.",flush=True)
        # Hold the resulting feedback command, not an open-loop reset.
        final_target=dict(zip(JOINTS,posture_stage(g,m,feet,command,command,"hold")[0].points[-1][1]))
        monitor.phase="FINAL HOLD"
        native=native_pose(stream)
        _,js=node.fresh_state()
        recorder=HoldRecorder(guard(stream,radius=.075,yaw_limit=.08),js,native[0],
                              heading_ref=native[1],yaw_tolerance=.025)
        last=recorder.last
        deadline=time.monotonic()+90
        while True:
            if time.monotonic()>deadline: raise RuntimeError("Final balance hold deadline")
            q,js=node.fresh_state(recorder.last_joint)
            s=guard(stream,last,radius=.075,yaw_limit=.08);last=s.stamp_ns
            imu=monitor.guard_sample(s)
            if math.hypot(*imu.rpy[:2])>.025:
                raise RuntimeError("Feedback posture drifted out of level tolerance")
            elapsed=recorder.record(s,js,max(abs(q[n]-final_target[n]) for n in JOINTS))
            log("hold.jsonl",{**monitor.latest,"elapsed_sim_s":elapsed})
            if elapsed>=10.:break
            time.sleep(.05)
        contact_check()
        finish=native_pose(stream)
        if math.dist(finish[0],native[0])>.015:
            raise RuntimeError("Native body pose drifted during hold")
        summary={"status":"pass","scope":"four-foot stationary simulated IMU posture recovery",
                 "contact_source":monitor.contact_source,"recoveries":results,"final_hold":recorder.summary(),
                 "native_world_drift_m":math.dist(reference[0][:2],finish[0][:2]),"final_command_rad":command,
                 "imu_late_or_duplicate_packets":monitor.imu.late,"endpoint_observations":len(rows)}
        (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
        monitor.phase="COMPLETE — 10 s level hold verified"
        monitor.publish()
        print("PASS: RadScout unsupported four-foot IMU posture recovery.",flush=True)
        # Publish completion for the optional panel before the checker exits.
        time.sleep(.6)
        return 0
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        monitor.phase="FAILED — "+str(exc)
        monitor.publish()
        (out/"failure.json").write_text(json.dumps({"status":"fail","reason":str(exc),"last_sample":monitor.latest},indent=2)+"\n")
        print(f"FAIL: {exc}",flush=True)
        if released: pause()
        return 1
    except KeyboardInterrupt:
        if released: pause()
        return 130
    finally:
        node.destroy_node()
        executor.shutdown(timeout_sec=5.)
        worker.join(timeout=5.)
        monitor.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main())
