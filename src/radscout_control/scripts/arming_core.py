"""ROS-independent startup release verification; no locomotion authorization."""
import math
from build_standing import HEIGHT

MAX_ATTEMPTS=5
RETRY_SIM_S=2.
RETRY_WALL_S=2.
MAX_WALL_S=75.
MAX_SETTLE_SIM_S=12.
STABLE_SIM_S=2.
MIN_Z=.34
MAX_Z=.38
MAX_RPY=.05

def supported(xyz,rpy):
    return max(abs(a-b) for a,b in zip(xyz,(0.,0.,HEIGHT)))<=.015 and max(map(abs,rpy))<=.03

def nominal(xyz,rpy,joint_error):
    return MIN_Z<=xyz[2]<=MAX_Z and max(map(abs,rpy))<=MAX_RPY and joint_error<=.08

class ArmingVerifier:
    """Retry detach only while demonstrably at the supported pose.

    Wait for measured downward displacement, then for a continuous window
    of nominal, stationary samples. A successful publish is not release
    evidence. Floor contacts and the independent ten-second hold are
    verified by the caller, after this phase.
    """
    def __init__(self,start_wall):
        self.start_wall=start_wall
        self.last_stamp=None
        self.attempts=0
        self.attempt_stamp=None
        self.attempt_wall=None
        self.release_stamp=None
        self.stable_stamp=None
        self.stable_xyz=None
        self.stable_rpy=None
        self.stable_samples=0
        self.last=None

    def record_attempt(self,stamp,xyz,rpy,now):
        if self.release_stamp is not None or not supported(xyz,rpy):
            raise RuntimeError("Refusing detach retry after body departed supported pose")
        if self.attempts>=MAX_ATTEMPTS:
            raise RuntimeError("Detach request budget exhausted")
        self.attempts+=1
        self.attempt_stamp=stamp
        self.attempt_wall=now

    def observe(self,stamp,xyz,rpy,joint_error,now):
        xyz,rpy=tuple(xyz),tuple(rpy)
        self.last={"stamp_ns":stamp,"xyz":xyz,"rpy":rpy,"joint_error_rad":joint_error,
                   "attempts":self.attempts,"release_observed":self.release_stamp is not None}
        if not self.attempts:
            raise RuntimeError("Release observation before explicit request")
        if len(xyz)!=3 or len(rpy)!=3 or not all(map(math.isfinite,(*xyz,*rpy,joint_error,now))) or joint_error<0:
            raise RuntimeError("Invalid startup sample")
        if self.last_stamp is not None and stamp<=self.last_stamp:
            raise RuntimeError("Nonadvancing arming sample")
        gap=(stamp-self.last_stamp)/1e9 if self.last_stamp is not None else 0.
        self.last_stamp=stamp
        if now-self.start_wall>MAX_WALL_S:
            raise RuntimeError("Arming wall-time deadline exceeded")
        if not .27<=xyz[2]<=.44 or max(map(abs,rpy[:2]))>.22 or abs(rpy[2])>.22 or math.hypot(*xyz[:2])>.23 or joint_error>.25:
            raise RuntimeError("Unsafe startup pose or joint tracking")
        if self.release_stamp is None:
            if xyz[2]<HEIGHT-.015:
                self.release_stamp=stamp
                self.last["release_observed"]=True
            elif not supported(xyz,rpy):
                raise RuntimeError("Unexpected movement without downward support release")
            elif (stamp-self.attempt_stamp)/1e9>=RETRY_SIM_S and now-self.attempt_wall>=RETRY_WALL_S:
                if self.attempts>=MAX_ATTEMPTS:
                    raise RuntimeError("Support did not release after bounded detach requests")
                return "RETRY"
            else:
                return "WAITING"
        elif supported(xyz,rpy):
            raise RuntimeError("Body returned to supported height after release")
        if (stamp-self.release_stamp)/1e9>MAX_SETTLE_SIM_S:
            raise RuntimeError("Released body failed to reach stable nominal pose")
        if nominal(xyz,rpy,joint_error):
            if (self.stable_stamp is None or gap>.5 or math.dist(xyz,self.stable_xyz)>.007 or
                    max(abs(a-b) for a,b in zip(rpy,self.stable_rpy))>.025):
                self.stable_stamp=stamp
                self.stable_xyz=xyz
                self.stable_rpy=rpy
                self.stable_samples=1
            else:
                self.stable_samples+=1
                if self.stable_samples>=5 and (stamp-self.stable_stamp)/1e9>=STABLE_SIM_S:
                    return "SETTLED"
        else:
            self.stable_stamp=self.stable_xyz=self.stable_rpy=None
            self.stable_samples=0
        return "SETTLING"
