"""Pure simulation teleoperation policies. No ROS dependency or actuator access."""
from dataclasses import dataclass
import math
import threading
import time
from operator_core import SPEEDS
from walk_cycle import angle_delta, cycle_metrics, rotation_advance
from walk_profile import get_profile

TIMEOUT_S = 1.0
ARENA_RADIUS_M = 2.0
START_RADIUS_M = 1.70  # reserve for the full body sway and a further cycle
LINEAR_REQUESTS = (.002, .0035, .005)
ANGULAR_REQUESTS = (.004, .007, .010)
DEAD_BAND = .0001
MOTION_PROFILES = {"forward":"wide", "reverse":"reverse", "left":"left", "right":"right"}

# Tk keysym values are normalised to lower case by the panel. Keep aliases
# separate in the held-key map so releasing one does not release the other.
KEYS = {
    "w": "forward", "up": "forward",
    "a": "left", "left": "left",
    "s": "reverse", "down": "reverse",
    "d": "right", "right": "right",
}


def held_direction(pressed, blocked, pointer=None):
    """One distinct direction only; conflicting requests produce neutral."""
    directions = {motion for key, motion in pressed.items() if key not in blocked}
    if pointer:
        directions.add(pointer)
    return next(iter(directions)) if len(directions) == 1 else None


@dataclass(frozen=True)
class Command:
    direction: str
    speed: str

def decode(values):
    """Twist components (linear xyz, angular xyz); reject combined/unsupported motion."""
    if len(values)!=6 or not all(map(math.isfinite,values)):
        raise ValueError("Nonfinite or incomplete Twist")
    x,y,z,rx,ry,w=values
    if any(abs(v)>DEAD_BAND for v in (y,z,rx,ry)):
        raise ValueError("Only body linear.x and angular.z are supported")
    if abs(x)>LINEAR_REQUESTS[-1]+1e-9 or abs(w)>ANGULAR_REQUESTS[-1]+1e-9:
        raise ValueError("Command exceeds research speed bound")
    if abs(x)>DEAD_BAND and abs(w)>DEAD_BAND:
        raise ValueError("Combined translation/rotation unsupported")
    if abs(x)<=DEAD_BAND and abs(w)<=DEAD_BAND:
        return None
    levels=LINEAR_REQUESTS if abs(x)>DEAD_BAND else ANGULAR_REQUESTS
    value=x if abs(x)>DEAD_BAND else w
    direction=("forward" if x>0 else "reverse") if abs(x)>DEAD_BAND else ("left" if w>0 else "right")
    speed=SPEEDS[min(range(len(levels)),key=lambda i:abs(levels[i]-abs(value)))]
    return Command(direction,speed)

def encode(direction,speed):
    if direction is None:
        return (0.,)*6
    i=SPEEDS.index(speed)
    return ({"forward":LINEAR_REQUESTS[i],"reverse":-LINEAR_REQUESTS[i]}.get(direction,0.),0.,0.,0.,0.,
            {"left":ANGULAR_REQUESTS[i],"right":-ANGULAR_REQUESTS[i]}.get(direction,0.))

class DriveGate:
    """Thread-safe lease, sticky stop, neutral re-arm and cycle-boundary admission.

    On command loss/zero/change, complete at most the current cycle. Never
    execute queued commands after a verified stop; require a new neutral
    receipt followed by a fresh nonzero command.
    """
    def __init__(self, clock=time.monotonic):
        self.clock=clock
        self.lock=threading.RLock()
        self.state="STARTUP"
        self.detail="Waiting for simulator"
        self.neutral=False
        self.desired=None
        self.active=None
        self.last=None
        self.completed=0
        self.stop_reason=None

    def supported(self):
        with self.lock:
            self.state="SUPPORTED"
            self.detail="Enable drive to release simulation support"

    def enable(self):
        with self.lock:
            if self.state!="SUPPORTED":
                return False,"Enable requires supported startup"
            self.state="ARMING"
            self.detail="Releasing support and verifying standing"
            return True,self.detail

    def arming_detail(self,detail):
        with self.lock:
            if self.state=="ARMING":
                self.detail=detail

    def ready(self):
        with self.lock:
            self.state="READY"
            self.detail="Standing verified; neutral command required"
            self.active=self.desired=None
            self.neutral=False
            self.last=None

    def _stop(self,reason):
        if self.state=="RUNNING":
            self.state="STOP_PENDING"
            self.stop_reason=reason
            self.detail=f"{reason}; completing current cycle"
        if self.state in ("READY","STOPPED"):
            self.desired=None
            self.neutral=False
        self.last=None

    def stop(self,reason="Stop requested"):
        with self.lock:
            self._stop(reason)

    def receive(self,values,now=None):
        now=self.clock() if now is None else now
        with self.lock:
            # Do not let a delayed callback refresh an expired lease even
            # when the periodic watchdog callback was itself delayed.
            if self.last is not None and now-self.last>TIMEOUT_S:
                self._stop("Command timeout")
            try:
                command=decode(values)
            except ValueError as exc:
                self._stop(f"Rejected command: {exc}")
                return False
            if self.state in ("READY","STOPPED"):
                if command is None:
                    self.neutral=True
                    self.desired=None
                    self.detail="Standing verified; ready for direction"
                    self.last=now
                elif self.neutral:
                    self.desired=command
                    self.last=now
                else:
                    return False
            elif self.state=="RUNNING":
                if command is None:
                    self._stop("Neutral command")
                elif command!=self.active:
                    self._stop("Direction or speed changed")
                else:
                    self.last=now
            return True

    def tick(self,now=None):
        now=self.clock() if now is None else now
        with self.lock:
            if self.last is not None and now-self.last>TIMEOUT_S:
                self._stop("Command timeout")

    def next_cycle(self,can_start=True):
        """Atomically admit exactly one new cycle, or transition to stable hold."""
        with self.lock:
            self.tick()
            if self.state=="RUNNING":
                if can_start:
                    return self.active
                self._stop("Arena boundary")
            if self.state=="STOP_PENDING":
                self.state="HOLDING"
                self.detail=f"{self.stop_reason}; verifying standing"
                return None
            if self.state in ("READY","STOPPED") and self.neutral and self.desired is not None:
                if not can_start:
                    self._stop("Arena boundary")
                    self.detail="Arena boundary reached; end this session and relaunch"
                    return None
                self.active=self.desired
                self.state="RUNNING"
                self.stop_reason=None
                self.detail="Executing bounded crawl cycles"
                return self.active
            return None

    def finish_cycle(self):
        with self.lock:
            if self.state not in ("RUNNING","STOP_PENDING"):
                raise RuntimeError("Completed cycle outside running state")
            self.completed+=1

    def held(self):
        with self.lock:
            if self.state!="HOLDING":
                raise RuntimeError("Hold outside stopped boundary")
            self.state="STOPPED"
            self.detail="Stable standing verified; release controls before resuming"
            self.neutral=False
            self.active=self.desired=None
            self.last=None

    def fail(self,reason):
        with self.lock:
            self.state="FAILED"
            self.detail=str(reason)
            self.neutral=False
            self.active=self.desired=None
            self.last=None

    def snapshot(self):
        with self.lock:
            return {"state":self.state,"detail":self.detail,"cycles":self.completed,
                    "neutral":self.neutral,"active":self.active.direction if self.active else None,
                    "speed":self.active.speed if self.active else None,"stop_reason":self.stop_reason}

def local_point(p,origin,yaw):
    x,y=p[0]-origin[0],p[1]-origin[1]
    c,s=math.cos(yaw),math.sin(yaw)
    return (c*x+s*y,-s*x+c*y,p[2]-origin[2])

def linear_metrics(profile,begin,end,nominal):
    xyz,rpy,feet,_,_=begin
    endxyz,endrpy,endfeet,_,joints=end
    project=lambda p:local_point(p,xyz,rpy[2])
    return cycle_metrics((0.,0.,0.),{l:project(p) for l,p in feet.items()},
                         project(endxyz),(endrpy[0],endrpy[1],angle_delta(endrpy[2],rpy[2])),
                         {l:project(p) for l,p in endfeet.items()},joints,nominal,
                         profile.min_cycle_m,profile.max_cycle_m,profile.min_foot_m,profile.direction)

def native_metrics(profile,start,finish):
    xyz,yaw=start
    endpoint,heading=finish
    if profile.turning:
        angle=rotation_advance(xyz,endpoint,yaw,heading,profile.direction)
        return {"native_turn_deg":profile.direction*math.degrees(angle),"native_advance_m":0.,
                "native_lateral_m":math.dist(xyz[:2],endpoint[:2])}
    x,y,_=local_point(endpoint,xyz,yaw)
    advance=profile.direction*x
    if not profile.min_cycle_m<=advance<=profile.max_cycle_m or abs(y)>.035 or abs(angle_delta(heading,yaw))>.12:
        raise RuntimeError(f"Native translation outside cycle bounds: {advance}, {y}, {heading}")
    return {"native_turn_deg":0.,"native_advance_m":advance,"native_lateral_m":y}

def can_start_cycle(xyz):
    return len(xyz)==3 and all(map(math.isfinite,xyz)) and math.hypot(*xyz[:2])<=START_RADIUS_M
