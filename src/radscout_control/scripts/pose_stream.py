"""Thread-safe timestamped simulated pose stream verification (ROS-independent core)."""
from dataclasses import dataclass
import math
import threading
import time


@dataclass(frozen=True)
class PoseSample:
    stamp_ns: int
    xyz: tuple
    rpy: tuple
    receipt: float


def quaternion_rpy(q):
    x,y,z,w=q
    if not all(map(math.isfinite,q)) or not math.isclose(sum(v*v for v in q),1.,abs_tol=.002):
        raise ValueError("Invalid pose quaternion")
    return (math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
            math.asin(max(-1.,min(1.,2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


class PoseBuffer:
    """Reject malformed/backwards messages, duplicates cannot refresh age."""
    def __init__(self, expected_frame, expected_child):
        self.frame=expected_frame
        self.child=expected_child
        self.condition=threading.Condition()
        self.sample=None
        self.error=None

    def ingest(self,stamp_ns,frame,child,xyz,quaternion,receipt=None):
        with self.condition:
            try:
                if (frame,child)!=(self.frame,self.child):
                    raise ValueError(f"Unexpected pose frames: {frame}, {child}")
                if stamp_ns<0 or len(xyz)!=3 or not all(map(math.isfinite,xyz)):
                    raise ValueError("Invalid streamed pose")
                rpy=quaternion_rpy(quaternion)
                if self.sample and stamp_ns<self.sample.stamp_ns:
                    raise ValueError("Pose simulation time moved backwards")
                if not self.sample or stamp_ns>self.sample.stamp_ns:
                    self.sample=PoseSample(stamp_ns,tuple(xyz),rpy,time.monotonic() if receipt is None else receipt)
            except ValueError as exc:
                self.error=str(exc)
            self.condition.notify_all()

    def fresh(self,previous=-1,timeout=3.,max_age=1.):
        deadline=time.monotonic()+timeout
        with self.condition:
            while True:
                if self.error:
                    raise RuntimeError(self.error)
                now=time.monotonic()
                sample=self.sample
                if sample and sample.stamp_ns>previous and now-sample.receipt<=max_age:
                    return sample
                if now>=deadline:
                    raise RuntimeError("Missing, stale or nonadvancing streamed body pose")
                self.condition.wait(min(.1,deadline-now))


class HoldRecorder:
    """Check independently timestamped pose and joint samples; no CLI polling."""
    def __init__(self, start, joint_start_ns, initial_xyz):
        self.start=start.stamp_ns
        self.last=self.start
        self.last_joint=joint_start_ns
        self.initial_xyz=initial_xyz
        self.samples=[]

    def record(self,sample,joint_stamp,error):
        gap=(sample.stamp_ns-self.last)/1e9
        jgap=(joint_stamp-self.last_joint)/1e9
        skew=abs(sample.stamp_ns-joint_stamp)/1e9
        elapsed=(sample.stamp_ns-self.start)/1e9
        row={"sim_s":elapsed,"xyz":sample.xyz,"rpy":sample.rpy,"gap_s":gap,
             "joint_gap_s":jgap,"pose_joint_skew_s":skew,"joint_error_rad":error}
        self.samples.append(row)
        if not (0<gap<=3 and 0<jgap<=3 and skew<=.25 and .30<=sample.xyz[2]<=.40
                and math.dist(sample.xyz,self.initial_xyz)<=.015 and max(map(abs,sample.rpy))<=.12
                and math.isfinite(error) and error<=.12):
            raise RuntimeError(f"Post-step stationary hold failed: {row}")
        self.last=sample.stamp_ns
        self.last_joint=joint_stamp
        return elapsed

    def summary(self):
        if len(self.samples)<5 or (self.last-self.start)/1e9<10:
            raise RuntimeError("Inadequate stationary hold sampling")
        return {"duration_s":(self.last-self.start)/1e9,"observations":len(self.samples),
                "max_pose_gap_s":max(r["gap_s"] for r in self.samples),
                "max_joint_gap_s":max(r["joint_gap_s"] for r in self.samples),
                "max_pose_joint_skew_s":max(r["pose_joint_skew_s"] for r in self.samples)}
