#!/usr/bin/env python3
"""Explicit unsupported continuous diagonal gait qualification in flat Gazebo."""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException, ShutdownException
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import xacro
from check_balance import BalanceMonitor, main, pause
from check_fixture import FixtureCheck
from check_step import supported_pose, guard
from teleop_operator import verify_release_bridge, arm_and_settle, native_pose, hold_standing
from executor_lifecycle import MonitorWorker
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import mass_properties
from dynamic_core import (Gait, Feedback, Evidence, feedback, measured_feet, limit_target,
    PERIOD, DURATION, DT, RAMP_CYCLES, STEADY_CYCLES, TOTAL_CYCLES, TARGET, MIN_SPEED,
    MAX_TILT, MAX_YAW, MAX_GYRO, MAX_DRIFT, MAX_RATE)


class DynamicMonitor(BalanceMonitor):
    scope="dynamic"
    arena_radius=1.2
    def checked(self,pose):
        imu=self.imu.checked(pose)
        if not .32<=pose.xyz[2]<=.40 or max(map(abs,pose.rpy[:2]))>MAX_TILT or abs(pose.rpy[2])>MAX_YAW or math.hypot(*imu.gyro)>MAX_GYRO or abs(pose.xyz[1])>MAX_DRIFT or math.hypot(*pose.xyz[:2])>self.arena_radius:
            raise RuntimeError(f"Dynamic pose outside envelope: {pose.xyz}, {pose.rpy}, {imu.gyro}")
        self.latest={"stamp_ns":imu.stamp_ns,"imu_rpy":imu.rpy,"odom_rpy":pose.rpy,"gyro_rad_s":imu.gyro,"xyz":pose.xyz}
        return imu
    def positive(self):
        now=time.monotonic()
        with self.contacts.condition:
            return {l for l,s in self.contacts.samples.items() if s[1] and 0<=now-s[0]<=.20}


def trial(args):
    parent=Path("log/radscout-dynamic");parent.mkdir(parents=True,exist_ok=True)
    out=args.report_dir or Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    out.mkdir(parents=True,exist_ok=True)
    if any((out/p).exists() for p in ("summary.json","failure.json","samples.jsonl","plan.json","arming.jsonl","cleanup.json")):
        raise SystemExit("Refusing to overwrite dynamic evidence")
    print("Dynamic gait evidence:",out.resolve(),flush=True)
    def log(name,row):
        with (out/name).open("a") as f:f.write(json.dumps(row,allow_nan=False)+"\n")
    share=Path(get_package_share_directory("radscout_description"))
    nominal=json.loads((share/"config/nominal_pose.json").read_text())["joint_positions"]
    root=ET.fromstring(xacro.process_file(str(share/"urdf/radscout.urdf.xacro")).toxml())
    g,m=load_geometries(root),mass_properties(root)
    gait=Gait(g,m,nominal,args.speed);plan=gait.preflight()
    (out/"plan.json").write_text(json.dumps(plan,indent=2)+"\n")
    print(f"PASS: continuous plan; {plan['target_mps']:.3f} m/s target; {TOTAL_CYCLES} cycles; peak feedforward rate {plan['peak_feedforward_joint_rad_s']:.2f} rad/s.",flush=True)
    rclpy.init()
    monitor=DynamicMonitor();monitor.walk_metrics={"completed_cycles":0,"total_cycles":TOTAL_CYCLES,"active_sim_s":0.,"verified_avg_forward_mps":None}
    executor=SingleThreadedExecutor();executor.add_node(monitor)
    stream=monitor.buffer
    worker=MonitorWorker(executor,rclpy.ok,stream.fail,(ExternalShutdownException,ShutdownException));worker.start()
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream))
    topic="/fixture_trajectory/joint_trajectory"
    pub=node.create_publisher(JointTrajectory,topic,1)
    released=False;last_row=None;proof=Evidence()
    try:
        monitor.wait_sensor();node.verify_controllers();supported_pose(stream)
        node.move(nominal,"supported nominal pose");verify_release_bridge(monitor)
        deadline=time.monotonic()+15
        while pub.get_subscription_count()!=1:
            if time.monotonic()>deadline or pub.get_subscription_count()>1:
                raise RuntimeError("Exactly one trajectory subscriber required")
            time.sleep(.05)
        if node.count_publishers(topic)!=1:raise RuntimeError("Exclusive dynamic trajectory publisher required")
        released=True;arm_and_settle(node,monitor,nominal,log)
        monitor.contacts.wait(LEGS,time.monotonic(),timeout=12.)
        monitor.contact_source="ros_stream"
        def contacts(legs=LEGS):
            monitor.contacts.wait(legs,time.monotonic())
            pose=guard(stream,radius=1.2,yaw_limit=MAX_YAW)
            monitor.checked(pose);monitor.contact_last={"feet":list(legs),"sim_stamp_ns":pose.stamp_ns}
        monitor.phase="INITIAL FOUR-FOOT HOLD"
        start,initial_hold=hold_standing(node,stream,nominal,contacts,native_pose(stream),extra_guard=monitor.checked)
        monitor.reference=start[0]
        initial=stream.fresh(require_clock=True)
        begin_ns=initial.stamp_ns;wall_start=time.monotonic()
        prev_pose=begin_ns;prev_joint=-1;last_t=0.
        last_command=gait.nominal;trim=Feedback()
        steady_begin=None;steady_end=None
        monitor.phase="ACCELERATING — alternating diagonal gait"
        while rclpy.ok():
            if time.monotonic()-wall_start>100:raise RuntimeError("Dynamic qualification timed out")
            pose=guard(stream,prev_pose,radius=1.2,yaw_limit=MAX_YAW)
            t=(pose.stamp_ns-begin_ns)/1e9
            if t-last_t<DT-.001:
                prev_pose=pose.stamp_ns
                continue
            dt=t-last_t
            q,stamp=node.fresh_state(prev_joint)
            prev_joint=stamp;prev_pose=pose.stamp_ns
            if abs(stamp-pose.stamp_ns)>150_000_000:raise RuntimeError("Joint/pose timestamp skew")
            if dt>.20:raise RuntimeError(f"Dynamic command sample gap {dt:.3f} s")
            imu=monitor.checked(pose)
            trim=feedback(trim,imu.rpy,imu.gyro,pose.xyz[2],dt)
            # Replan a short horizon every advancing simulation interval.
            # A finite look-ahead compensates position-servo lag; no queued
            # long open-loop action can continue after a guard failure.
            target=gait.joints(t+.06,trim)
            command=limit_target(last_command,target,dt)
            msg=JointTrajectory();msg.joint_names=list(JOINTS)
            msg.points=[JointTrajectoryPoint(positions=list(command),time_from_start=Duration(nanosec=40_000_000))]
            if node.count_publishers(topic)!=1 or pub.get_subscription_count()!=1:
                raise RuntimeError("Dynamic trajectory ownership changed")
            previous_command=last_command
            pub.publish(msg);last_command=command;last_t=t
            expected=gait.joints(t,trim)
            tracking=max(max(abs(q[n]-v) for n,v in zip(JOINTS,expected)),max(abs(q[n]-v) for n,v in zip(JOINTS,previous_command)))
            actual_v=max(abs(v) for v in node.sample[0].velocity)
            if actual_v>3.1:raise RuntimeError(f"Measured joint speed outside URDF envelope: {actual_v:.3f}")
            feet=measured_feet(g,q,pose.xyz,pose.rpy);positive=monitor.positive()
            if t<=DURATION:
                last_row=proof.add(t,pose.xyz,imu.rpy,imu.gyro,feet,positive,tracking,trim)
                last_row.update(command_rad=list(command),joint_rad=[q[n] for n in JOINTS],measured_peak_joint_rad_s=actual_v)
                log("samples.jsonl",last_row)
            if t>=RAMP_CYCLES*PERIOD and steady_begin is None:steady_begin=(t,pose.xyz)
            if t>=(RAMP_CYCLES+STEADY_CYCLES)*PERIOD and steady_end is None:steady_end=(t,pose.xyz)
            if t<RAMP_CYCLES*PERIOD:monitor.phase="ACCELERATING — alternating diagonal gait"
            elif t<(RAMP_CYCLES+STEADY_CYCLES)*PERIOD:monitor.phase="TROTTING — continuous IMU feedback"
            else:monitor.phase="DECELERATING — returning to stance"
            if positive:monitor.contact_last={"feet":sorted(positive),"sim_stamp_ns":pose.stamp_ns}
            monitor.command=(trim.roll,trim.pitch)
            monitor.walk_metrics={"completed_cycles":min(TOTAL_CYCLES,int(t/PERIOD)),"total_cycles":TOTAL_CYCLES,
                "active_sim_s":min(t,DURATION),"verified_avg_forward_mps":None,"streamed_forward_mps":(pose.xyz[0]-start[0][0])/max(t,.001),
                "target_mps":args.speed,"forward_m":pose.xyz[0]-start[0][0]}
            if t>=DURATION+.70:
                if math.dist(last_command,gait.nominal)>1e-8 or tracking>.045:
                    raise RuntimeError("Dynamic deceleration did not recover nominal joints")
                break
        if not rclpy.ok():raise RuntimeError("ROS shutdown during qualification")
        monitor.phase="FINAL FOUR-FOOT HOLD";contacts()
        finish=native_pose(stream)
        # Native pose corroborates independently streamed endpoint; all
        # samples used for steady speed are timestamped Gazebo odometry.
        held,final_hold=hold_standing(node,stream,nominal,contacts,finish,extra_guard=monitor.checked)
        result=proof.summary()
        if not steady_begin or not steady_end:raise RuntimeError("Missing steady segment endpoints")
        steady_duration=steady_end[0]-steady_begin[0]
        steady_speed=(steady_end[1][0]-steady_begin[1][0])/steady_duration
        advance=held[0][0]-start[0][0];lateral=held[0][1]-start[0][1]
        active=last_t
        avg=advance/active
        summary={"status":"pass","scope":"simulation-only continuous diagonal gait, position control with IMU PD outer loop",
            **plan,**result,"native_forward_m":advance,"native_lateral_m":lateral,
            "steady_sim_s":steady_duration,"steady_streamed_forward_mps":steady_speed,"active_sim_s":active,
            "verified_avg_forward_mps":avg,"final_heading_rad":held[1],"initial_hold":initial_hold,"final_hold":final_hold,
            "pose_stream":stream.diagnostics(),"speed_target_achieved":steady_speed>=MIN_SPEED}
        (out/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
        print(f"MEASURED: native forward {advance:.3f} m; active avg {avg:.4f} m/s; steady {steady_speed:.4f} m/s; lateral {lateral:+.3f} m.",flush=True)
        if not .25<=advance<=1.05 or abs(lateral)>.08 or abs(held[1])>.08 or avg<.025 or steady_speed<MIN_SPEED:
            summary["status"]="fail"
            (out/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
            raise RuntimeError("Dynamic motion/performance outside qualification bounds")
        # 5 cm/s is the project target; faster than 35 mm/s is first
        # experimental qualification, explicitly record whether target met.
        monitor.walk_metrics.update(verified_avg_forward_mps=avg,steady_mps=steady_speed,forward_m=advance)
        monitor.phase="COMPLETE — continuous paired gait and stable stand verified"
        monitor.publish();time.sleep(.6)
        print(f"PASS: {len(result['paired_lifts'])} paired lifts; 10 s stable standing; target >= {MIN_SPEED:.3f} m/s: {'MET' if summary['speed_target_achieved'] else 'NOT YET MET'}.",flush=True)
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        phase=monitor.phase;monitor.phase="FAILED — "+str(exc);monitor.publish()
        (out/"failure.json").write_text(json.dumps({"status":"fail","reason":str(exc),"phase":phase,"latest_sample":monitor.latest,
            "last_row":last_row,"contacts":monitor.contacts.snapshot(),"paired_sample_counts":{str(k):len(v) for k,v in proof.windows.items()},"pose_stream":stream.diagnostics()},indent=2)+"\n")
        print("FAIL:",exc,flush=True)
        if released:pause()
        return 1
    except KeyboardInterrupt:
        if released:pause()
        return 130
    finally:
        try:
            worker.close();node.destroy_node();monitor.destroy_node()
            if rclpy.ok():rclpy.shutdown()
        except Exception as exc:
            (out/"cleanup.json").write_text(json.dumps({"status":"fail","reason":str(exc)})+"\n");raise
        else:
            (out/"cleanup.json").write_text(json.dumps({"status":"pass","monitor_worker_joined":True})+"\n")
    print("PASS: RadScout continuous dynamic walking qualification.",flush=True)
    return 0

if __name__=="__main__":
    raise SystemExit(main(trial_fn=trial,description=__doc__,configure_parser=lambda p:p.add_argument("--speed",type=float,default=TARGET)))
