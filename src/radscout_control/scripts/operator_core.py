"""Simulation-only bounded walking session, contact receipt checks and trajectory scaling."""
from dataclasses import replace
import math
import json
import threading
import time

from leg_kinematics import LEGS, JOINTS

CYCLES=8
TARGET_M=.25
RADIUS_M=.42
TEMPO=1.5
SPEEDS=("slow","normal","fast")
FAST_MAX_TEMPO=2.2
FAST_DESIGN_JOINT_SPEED=1.10
MAX_JOINT_SPEED=1.2



def speed_slider_target(index,state,selected,request_pending=False):
    """Map a released slider thumb to a preset, never to an arbitrary tempo."""
    if request_pending or state not in ("READY","STOPPED"):
        return None
    if type(index) is not int or not 0<=index<len(SPEEDS):
        return None
    target=SPEEDS[index]
    return target if target!=selected else None


class WalkGate:
    def __init__(self, limit=CYCLES, speed="normal"):
        if speed not in SPEEDS:
            raise ValueError("Unknown speed preset")
        self.speed=speed
        self.lock=threading.RLock()
        self.limit=limit
        self.state="STARTUP"
        self.completed=0
        self.detail="Waiting for controller and pose stream"

    def set(self,state,detail):
        with self.lock:
            self.state,self.detail=state,detail

    def select_speed(self,speed):
        with self.lock:
            if speed not in SPEEDS:
                return False,"Unknown speed preset."
            if self.state not in ("READY","STOPPED") or self.completed>=self.limit:
                return False,"Speed selection requires READY or verified STOPPED."
            self.speed=speed
            self.detail=f"{speed.capitalize()} speed selected; click {'Resume' if self.state=='STOPPED' else 'Run'}"
            return True,self.detail

    def run(self):
        with self.lock:
            if self.state not in ("READY","STOPPED") or self.completed>=self.limit:
                return False,"Run requires a ready or verified stopped simulation with cycles remaining."
            resuming=self.state=="STOPPED"
            self.state="RUNNING"
            self.detail="Resume accepted" if resuming else "Run accepted"
            return True,self.detail

    def stop(self):
        with self.lock:
            if self.state not in ("RUNNING","STOP_PENDING"):
                return False,"No walking cycle is running."
            self.state="STOP_PENDING"
            self.detail="Stop requested; completing current cycle"
            return True,self.detail

    def cycle_finished(self):
        with self.lock:
            if self.state not in ("RUNNING","STOP_PENDING"):
                raise RuntimeError("Cycle finished outside running state")
            self.completed+=1
            if self.completed>self.limit:
                raise RuntimeError("Cycle budget exceeded")
            stop=self.state=="STOP_PENDING" and self.completed<self.limit
            done=stop or self.completed==self.limit
            if done:
                self.state="HOLDING"
                self.detail="Verifying stable hold"
            return done,stop

    def snapshot(self):
        with self.lock:
            return {"state":self.state,"completed":self.completed,"limit":self.limit,"detail":self.detail,"speed":self.speed}


def _stage_peaks(stages,nominal):
    qprev=tuple(nominal[n] for n in JOINTS)
    result=[]
    for stage in stages:
        peak=0.
        tprev=0.
        for t,q in stage.points:
            if len(q)!=len(JOINTS) or not math.isfinite(t) or t<=tprev or not all(map(math.isfinite,q)):
                raise ValueError("Invalid trajectory sample")
            peak=max(peak,max(abs(a-b)/(t-tprev) for a,b in zip(q,qprev)))
            tprev,qprev=t,q
        if not stage.points:
            raise ValueError("Empty trajectory stage")
        result.append(peak)
    return result


def _retime(stages,tempos,nominal):
    if len(stages)!=len(tempos):
        raise ValueError("A tempo is required for every stage")
    result=[]
    for stage,tempo in zip(stages,tempos):
        if not math.isfinite(tempo) or tempo<=0:
            raise ValueError("Invalid trajectory tempo")
        result.append(replace(stage,points=tuple((round(t/tempo,6),q) for t,q in stage.points)))
    if max(_stage_peaks(result,nominal),default=0.)>MAX_JOINT_SPEED:
        raise ValueError("Rescaled trajectory exceeds joint velocity limit")
    return result


def scaled_plan(stages,nominal,tempo=TEMPO):
    """Legacy uniformly scaled normal/slow plan."""
    if not 1<=tempo<=TEMPO:
        raise ValueError("Unsupported walking tempo")
    return _retime(stages,[tempo]*len(stages),nominal)


def plan_for_speed(stages,nominal,speed):
    """Retiming only; keep all joint samples, leg order, and Cartesian endpoints."""
    if speed not in SPEEDS:
        raise ValueError("Unknown speed preset")
    if speed=="fast":
        # Limit each stage independently, with headroom below the hard cap.
        # Small time rounding is included in the final segment speed check.
        tempos=[min(FAST_MAX_TEMPO,FAST_DESIGN_JOINT_SPEED/p) if p>0 else FAST_MAX_TEMPO
                for p in _stage_peaks(stages,nominal)]
        result=_retime(stages,tempos,nominal)
    else:
        tempos=[1. if speed=="slow" else TEMPO]*len(stages)
        result=_retime(stages,tempos,nominal)
    return result,{"name":speed,"planned_cycle_s":sum(s.points[-1][0] for s in result),
                   "peak_joint_rad_s":max(_stage_peaks(result,nominal)),
                   "stage_tempos":tempos}


COMPACT_SPEED_LIMITS = {"slow":(1.5,.68), "normal":(2.4,.90), "fast":(3.5,1.08)}
COMPACT_MIN_STAGE_S = .70


def compact_plan_for_speed(stages,nominal,speed,*,boost=False):
    """Use less sway and remove unused stage time, keeping hard joint limits."""
    if speed not in COMPACT_SPEED_LIMITS:
        raise ValueError("Unknown speed preset")
    max_tempo,design_speed=COMPACT_SPEED_LIMITS[speed]
    minimum=COMPACT_MIN_STAGE_S
    if boost and speed=="fast":
        max_tempo,design_speed,minimum=5.,1.13,.55
    peaks=_stage_peaks(stages,nominal)
    tempos=[min(max_tempo,design_speed/p if p else max_tempo,
                stage.points[-1][0]/minimum)
            for stage,p in zip(stages,peaks)]
    result=_retime(stages,tempos,nominal)
    return result,{"name":speed,"planned_cycle_s":sum(s.points[-1][0] for s in result),
                   "peak_joint_rad_s":max(_stage_peaks(result,nominal)),
                   "stage_tempos":tempos,"minimum_stage_s":min(s.points[-1][0] for s in result),
                   "timing_profile":"boost" if boost and speed=="fast" else "standard"}


def sway_distance(x,y,dx,dy):
    chord=math.hypot(dx,dy)
    return abs(dx*y-dy*x)/chord if chord>1e-9 else abs(y)


def plan_sway(stages):
    """Maximum lateral departure from the straight line between cycle ends."""
    dx,dy=stages[-1].body[:2]
    return max(sway_distance(*s.body[:2],dx,dy) for s in stages)


def cycle_timing(sim_start_ns,sim_end_ns,wall_start,wall_end,advance_m,turning=False):
    """Measured verified active cycle interval, excluding inter-cycle holds."""
    sim_s=(sim_end_ns-sim_start_ns)/1e9
    wall_s=wall_end-wall_start
    if not all(map(math.isfinite,(sim_s,wall_s,advance_m))) or min(sim_s,wall_s,advance_m)<=0:
        raise RuntimeError("Invalid measured cycle timing or displacement")
    return {"active_sim_s":sim_s,"active_wall_s":wall_s,("verified_turn_radps" if turning else "verified_forward_mps"):advance_m/sim_s}


def summarize_timing(cycles,turning=False):
    sim=sum(c["active_sim_s"] for c in cycles)
    wall=sum(c["active_wall_s"] for c in cycles)
    if turning:
        angle=sum(c["native_world_turn_rad"] for c in cycles)
        return {"active_sim_s":sim,"active_wall_s":wall,
                "verified_avg_degps":math.degrees(angle/sim) if sim>0 else None,
                "last_cycle_degps":math.degrees(cycles[-1]["verified_turn_radps"]) if cycles else None}
    travel=sum(c["native_world_advance_m"] for c in cycles)
    return {"active_sim_s":sim,"active_wall_s":wall,
            "verified_avg_mps":travel/sim if sim>0 else None,
            "last_cycle_mps":cycles[-1]["verified_forward_mps"] if cycles else None}


def contact_pair(leg,pairs):
    # Each subscription is dedicated to the identified spherical foot collision.
    for a,b in pairs:
        if (("ground" in a and "floor_collision" in a and leg+"_" in b) or
            ("ground" in b and "floor_collision" in b and leg+"_" in a)):
            return True
    return False


class ContactBuffer:
    """Fresh positive named contact receipt windows; no inference from an absent message."""
    def __init__(self):
        self.condition=threading.Condition()
        self.samples={}
        self.counts={l:0 for l in LEGS}
        self.last_positive={}

    def ingest(self,leg,pairs,receipt=None):
        pairs=tuple(pairs)
        with self.condition:
            self.samples[leg]=(time.monotonic() if receipt is None else receipt,
                               contact_pair(leg,pairs),pairs)
            if self.samples[leg][1]:
                self.last_positive[leg]=self.samples[leg][0]
            self.counts[leg]+=1
            self.condition.notify_all()

    def message_counts(self):
        with self.condition:
            return dict(self.counts)

    def snapshot(self,now=None):
        """Latest receipt-based evidence, never infer contact from silence."""
        with self.condition:
            now=time.monotonic() if now is None else now
            return {l:("CONTACT" if self.samples[l][1] else "NO_CONTACT")
                    if l in self.samples and 0<=now-self.samples[l][0]<=.5
                    else "STALE" for l in LEGS}

    def guard_support(self,legs,now=None):
        """Adaptive mode only: detect sustained missing or negative support."""
        with self.condition:
            now=time.monotonic() if now is None else now
            for l in legs:
                last=self.last_positive.get(l)
                latest=self.samples.get(l)
                if last is None or now-last>1.2 or now<last:
                    raise RuntimeError(f"Missing advancing support contact: {l}")
                if latest is not None and not latest[1] and now-last>.35:
                    raise RuntimeError(f"Sustained negative support contact: {l}")

    def wait(self,legs,after,timeout=5.):
        deadline=time.monotonic()+timeout
        with self.condition:
            while True:
                now=time.monotonic()
                samples=[self.samples.get(l) for l in legs]
                if all(s is not None and s[1] and s[0]>=after and now-s[0]<=.5 for s in samples):
                    times=[s[0] for s in samples]
                    if max(times)-min(times)<=.30:
                        return dict(zip(legs,times))
                if now>=deadline:
                    raise RuntimeError(f"Missing fresh named contact evidence: {dict(zip(legs,samples))}")
                self.condition.wait(min(.05,deadline-now))


def initial_contact_source(buffer, native_check, after, timeout=12.):
    """Choose one verified contact source for a run; absence is never evidence."""
    try:
        buffer.wait(LEGS, after, timeout=timeout)
    except RuntimeError:
        # Only allow the native Gazebo route when the ROS contact bridge has
        # delivered no messages whatsoever. Partial, stale or negative ROS
        # evidence must not be silently ignored.
        if any(buffer.message_counts().values()):
            raise
        native_check(LEGS)  # raises unless all four actual contacts are observed
        return "native_gazebo"
    return "ros_stream"


def check_world_pose(world_xyz,odom_before,odom_after, tolerance=.010):
    """Cross-check a native Gazebo model pose at a stationary cycle endpoint."""
    values=(*world_xyz,*odom_before,*odom_after)
    if len(values)!=9 or not all(map(math.isfinite,values)):
        raise RuntimeError("Invalid native/streamed pose comparison")
    if math.dist(odom_before,odom_after)>tolerance:
        raise RuntimeError(f"Body did not remain stationary during native pose query: {odom_before}, {odom_after}")
    if max(math.dist(world_xyz,odom_before),math.dist(world_xyz,odom_after))>tolerance:
        raise RuntimeError(f"Native Gazebo pose disagrees with odometry: model={world_xyz}; stream={odom_before}, {odom_after}")


def world_cycle_advance(previous,current,min_advance=.015,max_advance=.065,direction=1):
    """Verify world translation independently of planned joint motion and odometry."""
    advance=direction*(current[0]-previous[0])
    lateral=abs(current[1]-previous[1])
    if not all(map(math.isfinite,(*previous,*current))) or not min_advance<=advance<=max_advance or lateral>.035:
        raise RuntimeError(f"Native Gazebo world displacement outside cycle limits: dx={advance:.4f}, dy={lateral:.4f}")
    return advance


def retryable_native_pose_response(raw, world):
    """Recognise empty output or the exact transient named-model lookup miss."""
    if not raw.strip():
        return True
    return (f"world [{world}]" in raw and "No model named <radscout> was found" in raw
            and "Pose [ XYZ" not in raw)


def scene_model_position(raw, name="radscout"):
    """Read only the uniquely named top-level model in a SceneBroadcaster Pose_V."""
    data=json.loads(raw)
    if not isinstance(data,dict) or not isinstance(data.get("pose"),list):
        raise ValueError("Invalid scene Pose_V object")
    poses=[p for p in data["pose"] if isinstance(p,dict) and p.get("name")==name]
    if len(poses)!=1 or "position" not in poses[0]:
        raise ValueError(f"Expected one named {name} scene model position, found {len(poses)}")
    p=poses[0]["position"]
    if not isinstance(p,dict):
        raise ValueError("Invalid scene position")
    # Protobuf JSON can omit scalar zero fields.
    xyz=tuple(float(p.get(axis,0.)) for axis in ("x","y","z"))
    if not all(map(math.isfinite,xyz)):
        raise ValueError("Nonfinite scene model position")
    return xyz
