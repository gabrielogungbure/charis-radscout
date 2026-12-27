"""Interactive simulation-only gait: body-frame commands, continuous oscillator, sticky deadman."""
from dataclasses import dataclass
import math
import threading
import time
from dynamic_core import (Gait, Feedback, feedback, phase, smooth, clip, PERIOD, DUTY, LIFT,
    REAR_LIFT, COM_X_BIAS_M, DT, MAX_RATE, MAX_YAW, measured_feet, limit_target, MIN_CLEARANCE)
from leg_kinematics import LEGS, JOINTS
from quasistatic_step import rx, ry
from teleop_core import AXES, DIRECTIONS, SPEEDS

LINEAR=(.030,.045,.055)
ANGULAR=(.060,.090,.120)
TIMEOUT=.8
RAMP=2*PERIOD
ARENA=2.
START_RADIUS=1.65
MAX_JOINT_POSE_SKEW_NS=25_000_000
MAX_FEEDBACK_WAIT_S=1.5
CMD_TOPIC="/radscout/dynamic/cmd_vel"
PREFIX="/radscout/dynamic"

def align_feedback(pose, previous_joint, next_joint, next_pose, clock=time.monotonic):
    """Match advancing samples without extrapolation or raising tracking limits.

    next_joint(after_stamp, timeout) must deliver an advancing joint sample;
    next_pose(after_stamp) delivers an independently checked advancing pose.
    Skip whichever stream is older, never compare a queued old joint sample
    to a newer body pose/gait phase. Bound skew in simulated time and waiting
    in wall time; the outer loop independently checks gaps and all limits.
    """
    deadline=clock()+MAX_FEEDBACK_WAIT_S
    q=None;stamp=previous_joint
    while clock()<deadline:
        if q is None or stamp<pose.stamp_ns-MAX_JOINT_POSE_SKEW_NS:
            after=max(stamp,pose.stamp_ns-MAX_JOINT_POSE_SKEW_NS-1)
            q,stamp=next_joint(after,max(.001,deadline-clock()))
            if stamp<=after:raise RuntimeError("Nonadvancing joint feedback")
        if clock()>=deadline:break
        skew=stamp-pose.stamp_ns
        if abs(skew)<=MAX_JOINT_POSE_SKEW_NS:
            return pose,q,stamp
        if skew>MAX_JOINT_POSE_SKEW_NS:
            old=pose.stamp_ns;pose=next_pose(old)
            if pose.stamp_ns<=old:raise RuntimeError("Nonadvancing body feedback")
    raise RuntimeError("Could not synchronise advancing joint and pose feedback")


def angle_delta(a,b):return math.atan2(math.sin(a-b),math.cos(a-b))

def encode(direction,speed):
    if direction is None:return (0.,)*6
    i=SPEEDS.index(speed);x,w=AXES[direction]
    return (x*LINEAR[i],0.,0.,0.,0.,w*ANGULAR[i])

@dataclass(frozen=True)
class Request:
    direction:str
    speed:str
    @property
    def axes(self):return AXES[self.direction]
    @property
    def velocity(self):
        x,w=self.axes;i=SPEEDS.index(self.speed)
        # Curves share the bounded foot workspace. Reverse is conservative.
        vx=x*LINEAR[i]*(.80 if w else 1.)
        if x<0:vx=max(vx,-.045)
        return vx,w*ANGULAR[i]*(.75 if x else 1.)

def decode(values):
    if len(values)!=6 or not all(map(math.isfinite,values)):raise ValueError("Invalid Twist")
    x,y,z,rx_,ry_,w=values
    if max(map(abs,(y,z,rx_,ry_)))>1e-6:raise ValueError("Unsupported Twist axes")
    if abs(x)>LINEAR[-1]+1e-9 or abs(w)>ANGULAR[-1]+1e-9:raise ValueError("Twist outside dynamic bounds")
    if abs(x)<1e-6 and abs(w)<1e-6:return None
    ix=min(range(3),key=lambda i:abs(abs(x)-LINEAR[i])) if abs(x)>=1e-6 else None
    iw=min(range(3),key=lambda i:abs(abs(w)-ANGULAR[i])) if abs(w)>=1e-6 else None
    if ((ix is not None and abs(abs(x)-LINEAR[ix])>1e-5) or
        (iw is not None and abs(abs(w)-ANGULAR[iw])>1e-5) or
        (ix is not None and iw is not None and ix!=iw)):
        raise ValueError("Use matching bounded speed presets")
    return Request(DIRECTIONS[(0 if ix is None else (1 if x>0 else -1),0 if iw is None else (1 if w>0 else -1))],SPEEDS[ix if ix is not None else iw])

class Gate:
    def __init__(self,clock=time.monotonic):
        self.clock=clock;self.lock=threading.RLock()
        self.state="STARTUP";self.detail="Waiting for simulator"
        self.desired=None;self.active=None;self.neutral=False;self.last=None
        self.reason=None
    def supported(self):
        with self.lock:self.state="SUPPORTED";self.detail="Enable drive to release support"
    def enable(self):
        with self.lock:
            if self.state!="SUPPORTED":return False,"Enable requires supported startup"
            self.state="ARMING";self.detail="Verifying standing";return True,self.detail
    def arming_detail(self,detail):
        with self.lock:
            if self.state=="ARMING":self.detail=detail
    def ready(self,stopped=False):
        with self.lock:
            self.state="STOPPED" if stopped else "READY"
            self.detail="Standing verified; release keys before new motion"
            self.active=self.desired=None;self.neutral=False;self.last=None
    def stop(self,reason):
        with self.lock:
            if self.state=="RUNNING":self.state="STOPPING";self.detail=reason+"; decelerating";self.reason=reason
            self.desired=None;self.neutral=False;self.last=None
    def tick(self,now=None):
        with self.lock:
            now=self.clock() if now is None else now
            if self.last is not None and now-self.last>TIMEOUT:self.stop("Command timeout")
    def receive(self,values):
        with self.lock:
            self.tick()
            try:request=decode(values)
            except ValueError as e:self.stop("Rejected command: "+str(e));return False
            if self.state in ("READY","STOPPED"):
                if request is None:self.neutral=True;self.desired=None;self.last=self.clock()
                elif self.neutral:self.desired=request;self.last=self.clock()
                else:return False
            elif self.state=="RUNNING":
                if request is None:self.stop("Neutral command")
                elif any(a*b<0 for a,b in zip(self.active.axes,request.axes)):
                    self.stop("Opposite direction; release keys before restarting")
                else:self.desired=request;self.last=self.clock()
            return True
    def start(self,can_start,admit=None):
        with self.lock:
            self.tick()
            if self.state in ("READY","STOPPED") and self.neutral and self.desired is not None:
                if not can_start:self.stop("Arena boundary");self.detail="Arena boundary; relaunch";return None
                reason=admit(self.desired) if admit else None
                if reason:
                    self.stop(reason);self.reason=reason;self.detail=reason;return None
                self.active=self.desired;self.state="RUNNING";self.detail="Continuous diagonal gait";self.reason=None
                return self.active
            return None
    def next(self):
        with self.lock:
            self.tick()
            if self.state=="RUNNING" and self.desired:
                self.active=self.desired
                return self.active
            return None
    def holding(self):
        with self.lock:self.state="HOLDING";self.detail="Verifying standing"
    def fail(self,reason):
        with self.lock:self.stop(reason);self.state="FAILED";self.detail=reason
    def snapshot(self):
        with self.lock:
            return dict(state=self.state,detail=self.detail,neutral=self.neutral,active=self.active.direction if self.active else None,
                speed=self.active.speed if self.active else None,requested=self.desired.direction if self.desired else None,stop_reason=self.reason)

class Oscillator:
    """Continuous phase, smooth amplitude ramp, rate-limited body-frame command.
    A stop is sticky; no command can restart the same ramp."""
    def __init__(self,request):
        self.t=0.;self.a=0.;self.progress=0.;self.vx,self.w=request.velocity
        self.stopping=False
    def step(self,dt,request):
        if not 0<dt<=.20:raise ValueError("Stale oscillator sample")
        if request is None:self.stopping=True
        if not self.stopping:
            vx,w=request.velocity
            self.vx+=clip(vx-self.vx,.04*dt)
            self.w+=clip(w-self.w,.10*dt)
        self.progress=max(0.,min(1.,self.progress+(-1 if self.stopping else 1)*dt/RAMP))
        self.a=smooth(self.progress);self.t+=dt
    @property
    def done(self):return self.stopping and self.progress<=1e-9
    def future(self,lead):
        a=smooth(max(0.,min(1.,self.progress+(-1 if self.stopping else 1)*lead/RAMP)))
        return self.t+lead,a,self.vx,self.w

class DriveGait(Gait):
    """The v0.10 placement geometry generalized to planar rigid-body twist.
    With yaw=0 and a=v0.10 envelope, straight forward is identical."""
    def live_targets(self,t,a,vx,w,trim=Feedback()):
        if not all(map(math.isfinite,(t,a,vx,w))) or not 0<=a<=1 or abs(vx)>.055001 or abs(w)>.120001:raise ValueError("Invalid gait request")
        if a==0:return dict(self.feet)
        # Reverse shifts the load toward the opposite support geometry.
        # Blend the opposite swing bias continuously; forward/turn only
        # retain the owner-qualified v0.10 forward geometry exactly.
        reverse=smooth(max(0.,-vx)/.025)
        bias=COM_X_BIAS_M*(1.-2.*reverse)
        front_lift=LIFT+reverse*(.038-LIFT)
        rear_lift=REAR_LIFT+reverse*(.025-REAR_LIFT)
        feet={};swing=tuple(l for l in LEGS if phase(l,t)>=DUTY)
        for l in LEGS:
            p=phase(l,t);x0,y0,z0=self.feet[l]
            ux,uy=vx-w*y0,w*x0
            if p<DUTY:
                scale=PERIOD*DUTY*(.5-p/DUTY);z=0.
            else:
                u=(p-DUTY)/(1-DUTY)
                scale=PERIOD*DUTY*(smooth(u)-.5)-PERIOD*(1-DUTY)*(2*u**3-3*u*u+u)
                z=(rear_lift if l.startswith("r") else front_lift)*math.sin(math.pi*u)**2
            feet[l]=(x0+a*(ux*scale+self.com[0]-bias),y0+a*uy*scale,z0+a*z)
        shift=0.
        if swing:
            p,q=(feet[l] for l in LEGS if l not in swing)
            crossing=p[1]+(q[1]-p[1])/(q[0]-p[0])*(self.com[0]-p[0])
            u=(phase(swing[0],t)-DUTY)/(1-DUTY)
            shift=clip(-.75*crossing*math.sin(math.pi*u)**2,.016)*a
        result={}
        for l,(x,y,z) in feet.items():
            y+=shift;z+=a*trim.height
            c,s=math.cos(a*trim.yaw),math.sin(a*trim.yaw)
            local=(c*x+s*y,-s*x+c*y,z)
            base=rx(ry(local,-a*trim.pitch),-a*trim.roll)
            u=(phase(l,t)-DUTY)/(1-DUTY)
            weight=math.sin(math.pi*u)**2 if l in swing else 0.
            level=rx(ry(local,-a*trim.observed_pitch),-a*trim.observed_roll)
            result[l]=(base[0],base[1],base[2]+weight*clip(level[2]-base[2],.016))
        return result
    def live_joints(self,t,a,vx,w,trim=Feedback()):
        feet=self.live_targets(t,a,vx,w,trim)
        return tuple(q for l in LEGS for q in self.g[l].inverse(feet[l]))
    def preflight_live(self):
        peak=0.
        for direction in AXES:
            for speed in SPEEDS:
                vx,w=Request(direction,speed).velocity
                prev=self.live_joints(0,1,vx,w)
                for i in range(1,161):
                    q=self.live_joints(i*.01,1,vx,w)
                    peak=max(peak,max(abs(x-y)/.01 for x,y in zip(q,prev)));prev=q
        if peak>MAX_RATE:raise ValueError(f"Live plan peak rate {peak:.3f} exceeds command bound")
        return peak
