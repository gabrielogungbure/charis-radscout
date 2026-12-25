"""Bounded four-foot posture feedback; no ROS dependencies or dynamic-trot claim."""
from dataclasses import dataclass
import math
import threading
import time

from crawl_gait import smoothstep
from leg_kinematics import JOINTS, LEGS
from pose_stream import quaternion_rpy
from quasistatic_step import Stage, rx, ry, com_body, margin, world_point, BODY_HEIGHT_M

MAX_ANGLE=.09
MAX_INCREMENT=.035
GAIN=.75
TILT_TOLERANCE=.014
MAX_IMU_SKEW_NS=250_000_000
MAX_IMU_AGE_S=1.
MAX_JOINT_SPEED=.65
MIN_COM_MARGIN=.045
BIASES=((.065,0.),(0.,-.065))  # measured positive roll and negative pitch


@dataclass(frozen=True)
class ImuSample:
    stamp_ns: int
    rpy: tuple
    gyro: tuple
    acceleration: tuple
    receipt: float


class ImuBuffer:
    """Reject invalid, duplicate-source, rolled-back or stale IMU samples."""
    def __init__(self):
        self.lock=threading.Lock()
        self.sample=None
        self.publisher=None
        self.error=None
        self.late=0

    def fail(self,reason):
        with self.lock:
            if self.error is None:
                self.error=str(reason)

    def ingest(self,stamp,frame,q,gyro,accel,publisher=None,receipt=None):
        with self.lock:
            try:
                # Harmonic usually supplies model::link::sensor. Accept the scoped
                # equivalent with slash separators or the explicit sensor name.
                names=frame.replace("::","/").strip("/").split("/")
                if not (names==["body_imu"] or (len(names)>=3 and names[-3:] in
                       (["radscout","base_link","body_imu"],["radscout","body_link","body_imu"]))):
                    raise ValueError(f"Unexpected IMU frame: {frame!r}")
                if publisher and any(publisher):
                    gid=tuple(publisher)
                    if self.publisher is not None and gid!=self.publisher:
                        raise ValueError("Multiple or changed IMU publishers")
                    self.publisher=gid
                if stamp<0 or len(q)!=4 or len(gyro)!=3 or len(accel)!=3 or not all(map(math.isfinite,(*gyro,*accel))):
                    raise ValueError("Invalid IMU sample")
                rpy=quaternion_rpy(q)
                if self.sample and stamp<=self.sample.stamp_ns:
                    if self.sample.stamp_ns-stamp>MAX_IMU_SKEW_NS:
                        raise ValueError("IMU simulation timestamp rollback")
                    self.late+=1
                    return
                self.sample=ImuSample(stamp,rpy,tuple(gyro),tuple(accel),time.monotonic() if receipt is None else receipt)
            except (ValueError,TypeError) as exc:
                self.error=self.error or str(exc)

    def checked(self,pose,now=None):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            s=self.sample
            now=time.monotonic() if now is None else now
            if s is None or now-s.receipt>MAX_IMU_AGE_S or abs(s.stamp_ns-pose.stamp_ns)>MAX_IMU_SKEW_NS:
                raise RuntimeError("Missing/stale or unsynchronised IMU")
            diff=max(abs(math.atan2(math.sin(a-b),math.cos(a-b))) for a,b in zip(s.rpy,pose.rpy))
            if diff>.035:
                raise RuntimeError(f"IMU/odometry orientation disagreement: {diff:.4f} rad")
            if max(map(abs,s.rpy[:2]))>.16 or math.hypot(*s.gyro)>2.:
                raise RuntimeError("IMU tilt/angular rate outside posture guard")
            return s


def correction(command, measured, target=(0.,0.)):
    """Incremental proportional correction in roll/pitch, based on measured IMU."""
    if any(len(x)!=2 for x in (command,measured,target)) or not all(map(math.isfinite,(*command,*measured,*target))):
        raise ValueError("Invalid posture feedback")
    if max(map(abs,command))>MAX_ANGLE or max(map(abs,target))>MAX_ANGLE or max(map(abs,measured))>.16:
        raise ValueError("Posture feedback outside bounded experiment")
    clip=lambda v,m:max(-m,min(m,v))
    return tuple(clip(c+clip(GAIN*(t-m),MAX_INCREMENT),MAX_ANGLE) for c,m,t in zip(command,measured,target))


def nominal_feet(geometries,nominal):
    return {l:g.forward([nominal[n] for n in g.names]) for l,g in geometries.items()}


def posture_joints(geometries,feet,angles):
    """Inverse R_y R_x: all four nominal world feet remain fixed, body centre fixed."""
    if len(angles)!=2 or not all(map(math.isfinite,angles)) or max(map(abs,angles))>MAX_ANGLE+1e-10:
        raise ValueError("Requested posture outside envelope")
    a,b=angles
    return tuple(v for l in LEGS for v in geometries[l].inverse(rx(ry(feet[l],-b),-a)))


def posture_stage(geometries,masses,feet,previous,target,label):
    """Smooth bounded transition, verifying sampled IK, speed and four-foot COM."""
    duration=1.5
    count=30
    qprev=posture_joints(geometries,feet,previous)
    points=[]; peak=0.; margins=[]
    for i in range(1,count+1):
        u=smoothstep(i/count)
        angles=tuple(a+u*(b-a) for a,b in zip(previous,target))
        q=posture_joints(geometries,feet,angles)
        speeds=[abs(a-b)/.05 for a,b in zip(q,qprev)]
        if any(speed>min(MAX_JOINT_SPEED,limit) for speed,limit in zip(speeds,[v for l in LEGS for v in geometries[l].velocities])):
            raise ValueError("Posture joint speed exceeds bound")
        peak=max(peak,max(speeds))
        com=world_point(com_body(geometries,masses,dict(zip(JOINTS,q))),(0.,0.,0.),(*angles,0.))
        margins.append(margin(com,[feet[l] for l in LEGS]))
        if margins[-1]<MIN_COM_MARGIN:
            raise ValueError("Insufficient four-foot planned COM margin")
        points.append((round(i*.05,6),q));qprev=q
    stage=Stage(label,"","posture",(0.,0.,BODY_HEIGHT_M),
                {l:(p[0],p[1],p[2]+BODY_HEIGHT_M) for l,p in feet.items()},tuple(points),min(margins),0.)
    return stage,{"peak_joint_rad_s":peak,"min_com_margin_m":min(margins)}
