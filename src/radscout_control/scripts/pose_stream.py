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


# A delayed DDS sample must never replace the newest accepted pose.
# Bound reordering by the existing pose/joint skew budget.
MAX_REORDER_NS=250_000_000


class PoseBuffer:
    """Monotonic accepted poses; distinguish delayed messages from clock resets."""
    def __init__(self, expected_frame, expected_child):
        self.frame=expected_frame
        self.child=expected_child
        self.condition=threading.Condition()
        self.sample=None
        self.error=None
        self.pose_publisher=None
        self.clock_publisher=None
        self.clock_ns=None
        self.clock_receipt=None
        self.late_pose=0
        self.late_clock=0
        self.max_pose_reorder_ns=0
        self.max_clock_reorder_ns=0
        self.duplicate_pose=0
        self.duplicate_clock=0

    def fail(self,message):
        with self.condition:
            if self.error is None:
                self.error=str(message)
            self.condition.notify_all()

    def _publisher(self,kind,publisher):
        if not publisher or not any(publisher):
            return # RMW may not supply an ID; graph publisher counts are also checked.
        key=kind+"_publisher"
        gid=tuple(publisher)
        former=getattr(self,key)
        if former is not None and former!=gid:
            raise ValueError(f"{kind} publisher changed or multiple publishers detected: {former} -> {gid}")
        setattr(self,key,gid)

    def _advance(self,kind,stamp,previous):
        if previous is None or stamp>previous:
            return True
        if stamp==previous:
            key="duplicate_"+kind
            setattr(self,key,getattr(self,key)+1)
            return False
        lag=previous-stamp
        key="max_"+kind+"_reorder_ns"
        setattr(self,key,max(getattr(self,key),lag))
        if lag>MAX_REORDER_NS:
            raise ValueError(f"{kind} timestamp rollback exceeds reorder window: "
                             f"accepted={previous/1e9:.6f}s received={stamp/1e9:.6f}s "
                             f"rollback={lag/1e9:.6f}s")
        key="late_"+kind
        setattr(self,key,getattr(self,key)+1)
        return False

    def ingest_clock(self, stamp_ns, publisher=None, receipt=None):
        with self.condition:
            try:
                self._publisher("clock",publisher)
                if stamp_ns<0:
                    raise ValueError("Invalid simulation clock")
                if self._advance("clock",stamp_ns,self.clock_ns):
                    self.clock_ns=stamp_ns
                    self.clock_receipt=time.monotonic() if receipt is None else receipt
            except ValueError as exc:
                if self.error is None:
                    self.error=str(exc)
            self.condition.notify_all()

    def ingest(self,stamp_ns,frame,child,xyz,quaternion,receipt=None,publisher=None):
        with self.condition:
            try:
                self._publisher("pose",publisher)
                if (frame,child)!=(self.frame,self.child):
                    raise ValueError(f"Unexpected pose frames: {frame}, {child}")
                if stamp_ns<0 or len(xyz)!=3 or not all(map(math.isfinite,xyz)):
                    raise ValueError("Invalid streamed pose")
                rpy=quaternion_rpy(quaternion)
                previous=self.sample.stamp_ns if self.sample else None
                if self._advance("pose",stamp_ns,previous):
                    self.sample=PoseSample(stamp_ns,tuple(xyz),rpy,time.monotonic() if receipt is None else receipt)
            except ValueError as exc:
                if self.error is None:
                    self.error=str(exc)
            self.condition.notify_all()

    def fresh(self,previous=-1,timeout=3.,max_age=1.,require_clock=False):
        deadline=time.monotonic()+timeout
        with self.condition:
            while True:
                if self.error:
                    raise RuntimeError(self.error)
                now=time.monotonic()
                sample=self.sample
                clock_ok=(not require_clock or
                          (self.clock_ns is not None and now-self.clock_receipt<=max_age
                           and sample is not None and abs(sample.stamp_ns-self.clock_ns)<=MAX_REORDER_NS))
                if sample and sample.stamp_ns>previous and now-sample.receipt<=max_age and clock_ok:
                    return sample
                if now>=deadline:
                    raise RuntimeError("Missing, stale, nonadvancing or unsynchronised streamed body pose/clock: "
                                       f"pose_ns={sample.stamp_ns if sample else None}, clock_ns={self.clock_ns}")
                self.condition.wait(min(.1,deadline-now))

    def diagnostics(self):
        with self.condition:
            return {"late_pose_packets_discarded":self.late_pose,"late_clock_packets_discarded":self.late_clock,
                    "duplicate_pose_packets_discarded":self.duplicate_pose,"duplicate_clock_packets_discarded":self.duplicate_clock,
                    "max_pose_reorder_s":self.max_pose_reorder_ns/1e9,"max_clock_reorder_s":self.max_clock_reorder_ns/1e9,
                    "latest_pose_stamp_ns":self.sample.stamp_ns if self.sample else None,
                    "latest_clock_stamp_ns":self.clock_ns,"pose_publisher_gid":self.pose_publisher,
                    "clock_publisher_gid":self.clock_publisher,"error":self.error}


class HoldRecorder:
    """Check independently timestamped pose and joint samples; no CLI polling."""
    def __init__(self, start, joint_start_ns, initial_xyz, heading_ref=0., yaw_tolerance=.12):
        self.start=start.stamp_ns
        self.last=self.start
        self.last_joint=joint_start_ns
        self.initial_xyz=initial_xyz
        self.heading_ref=heading_ref
        self.yaw_tolerance=yaw_tolerance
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
                and math.dist(sample.xyz,self.initial_xyz)<=.015 and max(map(abs,sample.rpy[:2]))<=.12
                and abs(math.atan2(math.sin(sample.rpy[2]-self.heading_ref),math.cos(sample.rpy[2]-self.heading_ref)))<=self.yaw_tolerance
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
