#!/usr/bin/env python3
"""Lease-supervised interactive dynamic drive, isolated simulation world only."""
from copy import copy
import json
import math
import signal
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException, ShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import xacro
from check_balance import BalanceMonitor, main, pause
from check_fixture import FixtureCheck
from check_step import supported_pose, guard
from teleop_operator import verify_release_bridge, arm_and_settle, native_pose, hold_standing
from executor_lifecycle import MonitorWorker
from leg_kinematics import JOINTS, LEGS, load_geometries
from quasistatic_step import mass_properties
from dynamic_core import (Feedback, feedback, measured_feet, limit_target, PERIOD, DUTY, DT,
    MAX_TILT, MAX_GYRO, MAX_YAW, MIN_CLEARANCE, PAIRS, FOOT_RADIUS, phase)
from dynamic_drive_core import Gate, Oscillator, DriveGait, angle_delta, CMD_TOPIC, PREFIX, ARENA, START_RADIUS, align_feedback
from pose_stream import HoldRecorder
from survey_core import SurveyRecorder
from navigation_ros import NavigationRecorder
from dynamic_navigation_core import DynamicCorridor
from route_core import TARGET_TOPIC, decode_target, acknowledged, target_goal, HOME


class DriveMonitor(BalanceMonitor):
    scope="dynamic_drive"
    def __init__(self,report=None,route=False):
        super().__init__()
        self.gate=Gate()
        self.telemetry_pub=self.create_publisher(String,PREFIX+"/telemetry",10)
        self.create_subscription(Twist,CMD_TOPIC,self.receive,1)
        self.create_service(Trigger,PREFIX+"/enable",self.enable)
        self.create_service(Trigger,PREFIX+"/stop",self.stop)
        self.path=[];self.cycles=0;self.session=0;self.native=None;self.metrics={}
        self.positive_feet=[]
        self.navigation=NavigationRecorder(self,report) if report else None
        self.survey=SurveyRecorder(report/"survey.csv") if report else None
        self.endpoint=0
        self.route=route;self.route_packet=None
        self.route_sub=self.create_subscription(String,TARGET_TOPIC,self.on_route_target,1) if route else None
    def on_route_target(self,msg):
        self.route_packet=(decode_target(msg.data),time.monotonic())
    def route_ack(self):
        if not self.route:return None
        return acknowledged(self.route_packet,time.monotonic(),self.endpoint+1,self.count_publishers(TARGET_TOPIC))
    def receive(self,msg):
        if self.count_publishers(CMD_TOPIC)!=1:
            self.gate.stop("Exactly one command publisher required");return
        self.gate.receive((msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z))
    def enable(self,req,res):
        res.success,res.message=self.gate.enable();return res
    def stop(self,req,res):
        self.gate.stop("Operator stop");res.success=True;res.message="Stop requested";return res
    def checked(self,pose):
        imu=self.imu.checked(pose)
        if not .32<=pose.xyz[2]<=.40 or max(map(abs,pose.rpy[:2]))>MAX_TILT or math.hypot(*imu.gyro)>MAX_GYRO or math.hypot(*pose.xyz[:2])>ARENA:
            raise RuntimeError(f"Dynamic drive attitude/arena guard: {pose.xyz}, {pose.rpy}, {imu.gyro}")
        self.latest={"stamp_ns":imu.stamp_ns,"imu_rpy":imu.rpy,"odom_rpy":pose.rpy,"gyro_rad_s":imu.gyro,"xyz":pose.xyz}
        return imu
    def positive(self):
        now=time.monotonic()
        with self.contacts.condition:
            return {l for l,s in self.contacts.samples.items() if s[1] and 0<=now-s[0]<=.20}
    def publish(self):
        # Called by the monitor executor; all gait commands originate in the main loop.
        data=self.gate.snapshot()
        data.update(gait="dynamic",cycles=self.cycles,session=self.session,path=self.path[-800:],
                    native=self.native,metrics=self.metrics)
        try:
            pose=self.buffer.fresh(timeout=0.,require_clock=True);imu=self.imu.checked(pose)
            live={"rpy":imu.rpy,"gyro":imu.gyro,"xyz":pose.xyz,"stamp_ns":imu.stamp_ns}
            data.update(xyz=pose.xyz,yaw_deg=math.degrees(pose.rpy[2]),sim_s=pose.stamp_ns/1e9,pose_stamp_ns=pose.stamp_ns)
        except RuntimeError:
            live=None
        if self.navigation:
            state=data["state"]
            data.update(gait_cycles=self.cycles,cycles=self.endpoint,mobility="dynamic",
                executing_cycle=self.session if state in ("RUNNING","STOPPING","HOLDING") else None,
                navigation=self.navigation.snapshot(),survey=self.survey.snapshot(),pose_stale=live is None,
                route_ack=self.route_ack())
        data["adaptive"]={"live":live,"contact_states":{l:("CONTACT" if l in self.positive_feet else "OPEN") for l in LEGS},
            "trim_rad":self.command,"stage":data["state"]}
        self.telemetry_pub.publish(String(data=json.dumps(data,allow_nan=False)))

def qualification_hold(node,monitor,nominal,reference,duration=2.):
    """Same stationary pose/joint guards as the prior ten-second hold;
    repeated interactive stops use two measured simulated seconds."""
    xyz,yaw=reference
    stream=monitor.buffer;_,stamp=node.fresh_state()
    rec=HoldRecorder(guard(stream,radius=ARENA,yaw_limit=math.pi+1e-6),stamp,xyz,heading_ref=yaw,yaw_tolerance=.025)
    deadline=time.monotonic()+40;elapsed=0.
    while elapsed<duration:
        if time.monotonic()>deadline:raise RuntimeError("Stationary hold timeout")
        q,stamp=node.fresh_state(rec.last_joint)
        pose=guard(stream,rec.last,radius=ARENA,yaw_limit=math.pi+1e-6)
        monitor.checked(pose);monitor.positive_feet=sorted(monitor.positive())
        elapsed=rec.record(pose,stamp,max(abs(q[n]-nominal[n]) for n in JOINTS))
        time.sleep(.04)
    monitor.contacts.wait(LEGS,time.monotonic())
    verified=native_pose(stream)
    if math.dist(verified[0],xyz)>.015 or abs(angle_delta(verified[1],yaw))>.025 or len(rec.samples)<5:
        raise RuntimeError("Native pose drift or deficient standing hold")
    return verified,{"duration_s":elapsed,"observations":len(rec.samples)}

def trial(args):
    if args.survey_route and not args.navigation:raise ValueError("Survey requires navigation")
    parent=Path("log/radscout-dynamic-drive");parent.mkdir(parents=True,exist_ok=True)
    out=args.report_dir or Path(tempfile.mkdtemp(prefix="run-",dir=parent))
    out.mkdir(parents=True,exist_ok=True)
    if any((out/p).exists() for p in ("sessions.jsonl","failure.json","samples.jsonl","arming.jsonl","cleanup.json")):
        raise SystemExit("Refusing to overwrite interactive evidence")
    def log(name,row):
        with (out/name).open("a") as f:f.write(json.dumps(row,allow_nan=False)+"\n")
    print("Dynamic drive evidence:",out.resolve(),flush=True)
    share=Path(get_package_share_directory("radscout_description"))
    nominal=json.loads((share/"config/nominal_pose.json").read_text())["joint_positions"]
    root=ET.fromstring(xacro.process_file(str(share/"urdf/radscout.urdf.xacro")).toxml())
    g,m=load_geometries(root),mass_properties(root)
    gait=DriveGait(g,m,nominal)
    print(f"PASS: all 24 interactive direction/speed plans reachable; peak nominal joint rate {gait.preflight_live():.2f} rad/s.",flush=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);monitor=DriveMonitor(out if args.navigation else None,args.survey_route)
    executor=SingleThreadedExecutor();executor.add_node(monitor)
    stream=monitor.buffer;worker=MonitorWorker(executor,rclpy.ok,stream.fail,(ExternalShutdownException,ShutdownException));worker.start()
    joint_qos=copy(qos_profile_sensor_data);joint_qos.depth=1
    node=FixtureCheck(pose_guard=lambda:supported_pose(stream),joint_qos=joint_qos)
    topic="/fixture_trajectory/joint_trajectory";pub=node.create_publisher(JointTrajectory,topic,1)
    released=False;last_row=None;failure_sample=None;total_travel=0.;corridor=None
    def current(previous=-1):
        pose=guard(stream,previous,radius=ARENA,yaw_limit=math.pi+1e-6)
        monitor.checked(pose)
        return pose
    def native_record(v):
        monitor.native={"xyz":list(v[0]),"yaw_deg":math.degrees(v[1])}
    def record_endpoint(index,v):
        if monitor.navigation:
            p=current()
            monitor.navigation.record(index,p.stamp_ns,v[0],v[1],p.xyz,p.rpy[2])
            monitor.survey.record(index,p.stamp_ns,v[0],p.xyz)
            monitor.endpoint=index
    def contact_check(legs=LEGS):
        monitor.contacts.wait(legs,time.monotonic());monitor.checked(current())
    def publish_joints(command):
        if node.count_publishers(topic)!=1 or pub.get_subscription_count()!=1:
            raise RuntimeError("Dynamic trajectory ownership changed")
        msg=JointTrajectory();msg.joint_names=list(JOINTS)
        msg.points=[JointTrajectoryPoint(positions=list(command),time_from_start=Duration(nanosec=40_000_000))]
        pub.publish(msg)
    try:
        monitor.wait_sensor();node.verify_controllers();supported_pose(stream)
        node.move(nominal,"supported nominal pose");verify_release_bridge(monitor)
        deadline=time.monotonic()+15
        while pub.get_subscription_count()!=1:
            if time.monotonic()>deadline or pub.get_subscription_count()>1:raise RuntimeError("Trajectory subscriber unavailable")
            time.sleep(.05)
        if node.count_publishers(topic)!=1:raise RuntimeError("Exclusive dynamic trajectory publisher required")
        monitor.gate.supported();print("SUPPORTED — waiting for Enable drive.",flush=True)
        while rclpy.ok() and monitor.gate.snapshot()["state"]=="SUPPORTED":
            supported_pose(stream);time.sleep(.10)
        if not rclpy.ok():return 0
        released=True;arm_and_settle(node,monitor,nominal,log)
        monitor.contacts.wait(LEGS,time.monotonic(),timeout=12.)
        start,init=hold_standing(node,stream,nominal,contact_check,native_pose(stream),extra_guard=monitor.checked)
        native_record(start);log("initial_hold.jsonl",init)
        record_endpoint(0,start)
        if monitor.navigation:corridor=DynamicCorridor(start[0][:2])
        monitor.gate.ready();print("READY — dynamic drive standing verified.",flush=True)
        while rclpy.ok():
            pose=current();monitor.positive_feet=sorted(monitor.positive())
            if monitor.count_publishers(CMD_TOPIC)!=1:monitor.gate.stop("Exactly one command publisher required")
            segment_goal=None;route_token=monitor.route_ack()
            def admission(req):
                nonlocal segment_goal
                if monitor.route:
                    fresh=monitor.route_ack()
                    if fresh is None or fresh!=route_token:return "No fresh acknowledged survey target"
                    token,_=fresh
                    if (token==HOME)!=(req.direction=="reverse"):return "Survey target direction mismatch"
                    segment_goal=target_goal(token,corridor.home)
                return corridor.admission(monitor.navigation.snapshot(),pose.xyz,pose.rpy[2],req,monitor.endpoint,segment_goal)
            request=monitor.gate.start(math.hypot(*pose.xyz[:2])<START_RADIUS,admit=admission if corridor else None)
            if request is None:
                # Verify idle geometry instead of silently accepting drift.
                if math.dist(pose.xyz,start[0])>.025 or abs(angle_delta(pose.rpy[2],start[1]))>.045:
                    raise RuntimeError("Uncommanded standing drift")
                time.sleep(.04);continue
            monitor.metrics={"session_sim_s":0.,"measured_speed_mps":0.,"command_mps":0.,"command_turn_rad_s":0.,"ramp":0.,"total_travel_m":total_travel}
            monitor.session+=1
            initial=stream.fresh(require_clock=True);heading_ref=initial.rpy[2]
            begin_ns=initial.stamp_ns;prev_pose=begin_ns;prev_joint=-1
            last_t=0.;last_support=0.;last_command=gait.nominal;trim=Feedback()
            oscillator=Oscillator(request);windows={};max_tracking=0.;max_tilt=0.;steady=[];sample_total=0
            prev_xyz=initial.xyz;previous_heading=initial.rpy[2]
            max_skew=0.;failure_sample=None
            motion_length=0.;heading_change=0.;cycle_base=monitor.cycles;directions=set();speed_presets=set()
            print(f"RUN {monitor.session}: {request.direction} {request.speed}",flush=True)
            frozen_since=None
            while rclpy.ok():
                pose=current(prev_pose);t=(pose.stamp_ns-begin_ns)/1e9
                if t-last_t<DT-.001:
                    prev_pose=pose.stamp_ns;continue
                pose,q,stamp=align_feedback(pose,prev_joint,node.fresh_state,current)
                t=(pose.stamp_ns-begin_ns)/1e9;dt=t-last_t
                if dt>.20:raise RuntimeError(f"Dynamic sample gap {dt:.3f} s")
                prev_joint=stamp;prev_pose=pose.stamp_ns
                skew=(stamp-pose.stamp_ns)/1e9;max_skew=max(max_skew,abs(skew))
                imu=monitor.checked(pose)
                if math.hypot(*pose.xyz[:2])>=START_RADIUS:monitor.gate.stop("Arena boundary")
                if monitor.count_publishers(CMD_TOPIC)!=1:monitor.gate.stop("Command publisher unavailable or ambiguous")
                if corridor:
                    reason=corridor.guard(monitor.navigation.snapshot(),pose.xyz,pose.rpy[2],request.direction,
                        oscillator.progress,t,oscillator.stopping,segment_goal)
                    if reason:monitor.gate.stop(reason)
                desired=monitor.gate.next()
                if desired and corridor and desired!=request:
                    monitor.gate.stop("Navigation segment command changed");desired=None
                if desired:
                    directions.add(desired.direction);speed_presets.add(desired.speed)
                oscillator.step(dt,desired)
                # Straights hold the start heading. During turns, the angular
                # velocity request changes placement and heading is measured,
                # not forced to a precomputed world orientation.
                if abs(oscillator.w)>.005:heading_ref=imu.rpy[2]
                rel=angle_delta(imu.rpy[2],heading_ref)
                if abs(rel)>MAX_YAW:raise RuntimeError("Straight heading drift outside bound")
                trim=feedback(trim,(imu.rpy[0],imu.rpy[1],rel),
                    (imu.gyro[0],imu.gyro[1],imu.gyro[2]-oscillator.w*oscillator.a),pose.xyz[2],dt)
                target=gait.live_joints(*oscillator.future(.06),trim)
                expected=gait.live_joints(oscillator.t,oscillator.a,oscillator.vx,oscillator.w,trim)
                error_expected={n:abs(q[n]-v) for n,v in zip(JOINTS,expected)}
                error_command={n:abs(q[n]-v) for n,v in zip(JOINTS,last_command)}
                joint_error={n:max(error_expected[n],error_command[n]) for n in JOINTS}
                worst=max(joint_error,key=joint_error.get);tracking=joint_error[worst]
                actual_v=max(abs(v) for v in node.sample[0].velocity)
                failure_sample={"session":monitor.session,"sim_s":t,"pose_stamp_ns":pose.stamp_ns,"joint_stamp_ns":stamp,
                    "joint_pose_skew_s":skew,"gap_s":dt,"tracking_error_rad":tracking,"worst_joint":worst,
                    "joint_rad":[q[n] for n in JOINTS],"expected_rad":list(expected),"previous_command_rad":list(last_command),
                    "target_rad":list(target),"max_joint_rate_rad_s":actual_v,"amplitude":oscillator.a,
                    "vx":oscillator.vx,"w":oscillator.w,"xyz":pose.xyz,"rpy":imu.rpy,"gyro":imu.gyro}
                if tracking>.20 or actual_v>3.1:
                    raise RuntimeError(f"Dynamic tracking/rate guard: tracking={tracking:.3f}, joint={worst}, rate={actual_v:.3f}, skew={skew:.3f} s, direction={request.direction}, t={t:.2f}")
                feet=measured_feet(g,q,pose.xyz,pose.rpy);positive=monitor.positive()
                monitor.positive_feet=sorted(positive)
                if len(positive)>=2:last_support=t
                if t-last_support>.16:raise RuntimeError("Sustained loss of positive foot support")
                clear={l:feet[l][2]-FOOT_RADIUS for l in LEGS}
                if oscillator.a>.995 and not oscillator.stopping:
                    for p,pair in enumerate(PAIRS):
                        if all(phase(l,t)>=DUTY for l in pair) and set(LEGS)-set(pair)<=positive and min(clear[l] for l in pair)>=MIN_CLEARANCE:
                            key=(int(t/PERIOD),p)
                            windows.setdefault(key,[]).append(t)
                    steady.append((t,pose.xyz,pose.rpy[2]))
                    # Bounded telemetry history; all raw rows persisted below.
                    if len(steady)>5000:steady=steady[-5000:]
                step_dx=pose.xyz[0]-prev_xyz[0];step_dy=pose.xyz[1]-prev_xyz[1]
                ds=math.hypot(step_dx,step_dy);motion_length+=ds;heading_change+=angle_delta(pose.rpy[2],previous_heading)
                prev_xyz=pose.xyz;previous_heading=pose.rpy[2]
                max_tracking=max(max_tracking,tracking);max_tilt=max(max_tilt,max(map(abs,imu.rpy[:2])));sample_total+=1
                command=limit_target(last_command,target,dt);publish_joints(command)
                last_command=command;last_t=t
                monitor.command=(trim.roll,trim.pitch);monitor.cycles=cycle_base+int(t/PERIOD)
                if not monitor.path or math.dist(pose.xyz[:2],monitor.path[-1])>.008:monitor.path=(monitor.path+[list(pose.xyz[:2])])[-800:]
                monitor.metrics={"measured_speed_mps":ds/dt,"command_mps":oscillator.vx*oscillator.a,
                    "command_turn_rad_s":oscillator.w*oscillator.a,"ramp":oscillator.a,"tracking_rad":tracking,
                    "session_sim_s":t,"total_travel_m":total_travel+motion_length}
                last_row={"session":monitor.session,"sim_s":t,"xyz":pose.xyz,"rpy":imu.rpy,"gyro":imu.gyro,
                    "positive_contacts":sorted(positive),"estimated_clearance_m":clear,"tracking_error_rad":tracking,
                    "amplitude":oscillator.a,"vx":oscillator.vx,"w":oscillator.w,"command_rad":list(command),"joint_rad":[q[n] for n in JOINTS],
                    "pose_stamp_ns":pose.stamp_ns,"joint_stamp_ns":stamp,"joint_pose_skew_s":skew,
                    "gap_s":dt,"worst_joint":worst,"expected_rad":list(expected),"previous_command_rad":failure_sample["previous_command_rad"],
                    "max_joint_rate_rad_s":actual_v}
                log("samples.jsonl",last_row)
                if oscillator.done:
                    if frozen_since is None:frozen_since=t
                    if t-frozen_since>=.70:
                        if math.dist(command,gait.nominal)>1e-8 or tracking>.045:raise RuntimeError("Nominal stance recovery failed")
                        break
            if not rclpy.ok():break
            reason=monitor.gate.snapshot()["stop_reason"];monitor.gate.holding();monitor.publish()
            end=native_pose(stream)
            held,hold=qualification_hold(node,monitor,nominal,end)
            dx=held[0][0]-start[0][0];dy=held[0][1]-start[0][1]
            local_forward=dx*math.cos(start[1])+dy*math.sin(start[1])
            local_lateral=-dx*math.sin(start[1])+dy*math.cos(start[1])
            paired=0
            for times in windows.values():
                run=[]
                for s in times:
                    if run and s-run[-1]>.10:run=[]
                    run.append(s)
                    if len(run)>=3 and run[-1]-run[0]>=.06:paired+=1;break
            steady_speed=None
            if len(steady)>1:
                duration=steady[-1][0]-steady[0][0]
                a,b=steady[0][1],steady[-1][1]
                if duration>.1:steady_speed=math.dist(a[:2],b[:2])/duration
            row={"status":"pass","session":monitor.session,"initial_request":request.direction,"speed":request.speed,
                "requests":sorted(directions),"speed_presets":sorted(speed_presets),"stop_reason":reason,
                "native_start":start,"native_end":held,"forward_m":local_forward,"lateral_m":local_lateral,
                "heading_change_rad":heading_change,"native_heading_delta_rad":angle_delta(held[1],start[1]),
                "sim_s":last_t,"steady_speed_mps":steady_speed,"elapsed_samples":sample_total,"paired_lifts":paired,
                "max_tracking_error_rad":max_tracking,"max_roll_pitch_rad":max_tilt,"max_joint_pose_skew_s":max_skew,"hold":hold}
            if monitor.route:row.update(route_target=route_token[0],route_goal=list(segment_goal))
            log("sessions.jsonl",row);print("STOPPED:",json.dumps(row),flush=True)
            total_travel+=math.hypot(dx,dy);start=held;native_record(held)
            record_endpoint(monitor.session,held)
            monitor.metrics={**monitor.metrics,"measured_speed_mps":0.,"command_mps":0.,"command_turn_rad_s":0.,
                "paired_lifts":paired,"verified_avg_forward_mps":abs(local_forward)/last_t,"total_travel_m":total_travel}
            monitor.gate.ready(stopped=True)
        if released:pause()
    except (RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        monitor.gate.fail(str(exc));monitor.publish()
        (out/"failure.json").write_text(json.dumps({"status":"fail","reason":str(exc),"last_row":last_row,
            "failed_sample":failure_sample,"latest":monitor.latest,"pose_stream":stream.diagnostics()},indent=2)+"\n")
        print("FAIL:",exc,flush=True)
        if released:pause()
        return 1
    except KeyboardInterrupt:
        # Launch may signal twice as the GUI and world shut down together.
        # Finish joining the worker while the ROS context is still valid.
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        if released:pause(quiet=True)
        return 0
    finally:
        worker.close();node.destroy_node();monitor.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        (out/"cleanup.json").write_text(json.dumps({"status":"pass","monitor_worker_joined":True})+"\n")
    return 0

def configure(p):
    p.add_argument("--navigation",action="store_true")
    p.add_argument("--survey-route",action="store_true")

if __name__=="__main__":
    raise SystemExit(main(trial_fn=trial,description=__doc__,configure_parser=configure))
