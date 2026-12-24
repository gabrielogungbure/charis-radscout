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


class WalkGate:
    def __init__(self, limit=CYCLES):
        self.lock=threading.RLock()
        self.limit=limit
        self.state="STARTUP"
        self.completed=0
        self.detail="Waiting for controller and pose stream"

    def set(self,state,detail):
        with self.lock:
            self.state,self.detail=state,detail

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
            return {"state":self.state,"completed":self.completed,"limit":self.limit,"detail":self.detail}


def scaled_plan(stages,nominal,tempo=TEMPO):
    if not 1<=tempo<=TEMPO:
        raise ValueError("Unsupported walking tempo")
    qprev=tuple(nominal[n] for n in JOINTS)
    result=[]
    for stage in stages:
        points=[]
        tprev=0.
        for t,q in stage.points:
            ts=round(t/tempo,6)
            if ts<=tprev or max(abs(a-b)/(ts-tprev) for a,b in zip(q,qprev))>1.2:
                raise ValueError("Rescaled trajectory exceeds joint velocity limit")
            points.append((ts,q))
            tprev,qprev=ts,q
        result.append(replace(stage,points=tuple(points)))
    return result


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

    def ingest(self,leg,pairs,receipt=None):
        pairs=tuple(pairs)
        with self.condition:
            self.samples[leg]=(time.monotonic() if receipt is None else receipt,
                               contact_pair(leg,pairs),pairs)
            self.counts[leg]+=1
            self.condition.notify_all()

    def message_counts(self):
        with self.condition:
            return dict(self.counts)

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


def world_cycle_advance(previous,current,min_advance=.015,max_advance=.065):
    """Verify world translation independently of planned joint motion and odometry."""
    advance=current[0]-previous[0]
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
