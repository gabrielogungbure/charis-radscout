"""Pure simulation teleoperation policies. No ROS dependency or actuator access."""
from dataclasses import dataclass
import math
import threading
import time
from operator_core import SPEEDS
from walk_cycle import angle_delta, cycle_metrics, rotation_advance, placement_projection
from quasistatic_step import arc_endpoint, world_point
from leg_kinematics import JOINTS, LEGS
from walk_profile import ARC_PROFILES

TIMEOUT_S = 1.0
ARENA_RADIUS_M = 2.0
START_RADIUS_M = 1.70  # reserve for the full body sway and a further cycle
LINEAR_REQUESTS = (.002, .0035, .005)
ANGULAR_REQUESTS = (.004, .007, .010)
DEAD_BAND = .0001
MOTION_PROFILES = {"forward":"wide", "reverse":"reverse", "left":"left", "right":"right",
                   **{key:key for key in ARC_PROFILES}}
AXES = {"forward":(1,0), "reverse":(-1,0), "left":(0,1), "right":(0,-1),
        "forward_left":(1,1), "forward_right":(1,-1),
        "reverse_left":(-1,1), "reverse_right":(-1,-1)}
DIRECTIONS = {v:k for k,v in AXES.items()}

# Tk keysym values are normalised to lower case by the panel. Keep aliases
# separate in the held-key map so releasing one does not release the other.
KEYS = {
    "w": "forward", "up": "forward",
    "a": "left", "left": "left",
    "s": "reverse", "down": "reverse",
    "d": "right", "right": "right",
}


def held_direction(pressed, blocked, pointer=None):
    """One longitudinal and one yaw request may form an arc; opposites stop."""
    directions = {motion for key, motion in pressed.items() if key not in blocked}
    if pointer:
        directions.add(pointer)
    if not directions <= {"forward","reverse","left","right"}:
        return None
    if {"forward","reverse"} <= directions or {"left","right"} <= directions:
        return None
    axes=(int("forward" in directions)-int("reverse" in directions),
          int("left" in directions)-int("right" in directions))
    return DIRECTIONS.get(axes)


@dataclass(frozen=True)
class Command:
    direction: str
    speed: str

def decode(values):
    """Bounded body-frame Twist; combined axes must agree on a speed preset."""
    if len(values)!=6 or not all(map(math.isfinite,values)):
        raise ValueError("Nonfinite or incomplete Twist")
    x,y,z,rx,ry,w=values
    if any(abs(v)>DEAD_BAND for v in (y,z,rx,ry)):
        raise ValueError("Only body linear.x and angular.z are supported")
    if abs(x)>LINEAR_REQUESTS[-1]+1e-9 or abs(w)>ANGULAR_REQUESTS[-1]+1e-9:
        raise ValueError("Command exceeds research speed bound")
    active_x=abs(x)>DEAD_BAND
    active_w=abs(w)>DEAD_BAND
    if not active_x and not active_w:
        return None
    linear_index=min(range(len(SPEEDS)),key=lambda i:abs(LINEAR_REQUESTS[i]-abs(x))) if active_x else None
    angular_index=min(range(len(SPEEDS)),key=lambda i:abs(ANGULAR_REQUESTS[i]-abs(w))) if active_w else None
    if active_x and active_w and linear_index!=angular_index:
        raise ValueError("Combined command must select the same speed preset on both axes")
    axes=((1 if x>0 else -1) if active_x else 0,(1 if w>0 else -1) if active_w else 0)
    return Command(DIRECTIONS[axes],SPEEDS[linear_index if active_x else angular_index])


def encode(direction,speed):
    if direction is None:
        return (0.,)*6
    i=SPEEDS.index(speed)
    x,w=AXES[direction]
    return (x*LINEAR_REQUESTS[i],0.,0.,0.,0.,w*ANGULAR_REQUESTS[i])


def compatible_transition(active, command):
    """Only add/remove one axis of a same-speed chord, with no sign reversal.

    The new request is applied after the current complete, verified cycle.
    A zero command or unrelated change still requires a verified stop/re-arm.
    """
    if active is None or command is None or active.speed!=command.speed:
        return False
    a,b=AXES[active.direction],AXES[command.direction]
    if a==b:
        return True
    return (sum(x!=y for x,y in zip(a,b))==1 and
            any(x==y!=0 for x,y in zip(a,b)) and
            all(x*y>=0 for x,y in zip(a,b)))


class DriveGate:
    """Thread-safe lease, sticky stop, neutral re-arm and cycle-boundary admission.

    On command loss/zero/incompatible change, complete at most the current
    cycle. Compatible chord updates are applied only at the next verified
    cycle boundary. Never execute queued commands after a stop; require a new neutral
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
            self.desired=None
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
                elif not compatible_transition(self.active,command):
                    self._stop("Direction or speed changed")
                else:
                    self.desired=command
                    self.last=now
            return True

    def tick(self,now=None):
        now=self.clock() if now is None else now
        with self.lock:
            if self.last is not None and now-self.last>TIMEOUT_S:
                self._stop("Command timeout")

    def next_cycle(self,can_start=True,admit=None):
        """Atomically admit exactly one new cycle, or transition to stable hold."""
        with self.lock:
            self.tick()
            if self.state=="RUNNING":
                if can_start and self.desired is not None:
                    reason=admit(self.desired) if admit else None
                    if not reason:
                        self.active=self.desired
                        return self.active
                    self._stop(reason)
                else:
                    self._stop("Arena boundary" if not can_start else "No current command")
            if self.state=="STOP_PENDING":
                self.state="HOLDING"
                self.detail=f"{self.stop_reason}; verifying standing"
                return None
            if self.state in ("READY","STOPPED") and self.neutral and self.desired is not None:
                if not can_start:
                    self._stop("Arena boundary")
                    self.detail="Arena boundary reached; end this session and relaunch"
                    return None
                reason=admit(self.desired) if admit else None
                if reason:
                    self._stop(reason)
                    self.stop_reason=reason
                    self.detail=reason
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
                    "speed":self.active.speed if self.active else None,"stop_reason":self.stop_reason,
                    "requested":self.desired.direction if self.desired else None}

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

def arc_motion_metrics(profile,start,finish):
    xyz,yaw=start
    endpoint,heading=finish
    if not all(map(math.isfinite,(*xyz,*endpoint,yaw,heading))):
        raise RuntimeError("Nonfinite arc pose")
    x,y,_=local_point(endpoint,xyz,yaw)
    measured_turn=angle_delta(heading,yaw)
    target=arc_endpoint(profile.direction*profile.stride_m,profile.turn_rad)
    advance=profile.direction*x
    error=math.dist((x,y),target)
    signed_turn=math.copysign(1.,profile.turn_rad)*measured_turn
    if (not profile.min_cycle_m<=advance<=profile.max_cycle_m or error>.025 or
            signed_turn<math.radians(3) or abs(angle_delta(measured_turn,profile.turn_rad))>math.radians(4)):
        raise RuntimeError(f"Arc outside cycle bounds: advance={advance:.4f}, lateral={y:.4f}, "
                           f"turn={math.degrees(measured_turn):.2f} deg, target error={error:.4f}")
    return advance,y,measured_turn,error


def curved_metrics(profile,begin,end,nominal):
    xyz,rpy,feet,_,_=begin
    endxyz,endrpy,endfeet,_,joints=end
    advance,y,turn,error=arc_motion_metrics(profile,(xyz,rpy[2]),(endxyz,endrpy[2]))
    dx,dy=arc_endpoint(profile.direction*profile.stride_m,profile.turn_rad)
    projected={}
    for leg in LEGS:
        f=local_point(feet[leg],xyz,rpy[2])
        target=world_point(f,(dx,dy,0.),(0.,0.,profile.turn_rad))
        target=world_point(target,xyz,(0.,0.,rpy[2]))
        projected[leg]=placement_projection(feet[leg],endfeet[leg],target)
    joint_error=max(abs(joints[n]-nominal[n]) for n in JOINTS)
    if (not all(map(math.isfinite,(*projected.values(),*endrpy,joint_error))) or
            min(projected.values())<profile.min_foot_m or joint_error>.08 or max(map(abs,endrpy[:2]))>.12):
        raise RuntimeError(f"Arc foot/stance check failed: {projected}, error={joint_error}, rpy={endrpy}")
    return {"body_advance_m":advance,"body_turn_rad":turn,"lateral_m":y,
            "arc_target_error_m":error,"estimated_foot_advances_m":projected,
            "nominal_return_error_rad":joint_error}


def native_metrics(profile,start,finish):
    xyz,yaw=start
    endpoint,heading=finish
    if profile.curving:
        advance,y,turn,error=arc_motion_metrics(profile,start,finish)
        return {"native_turn_deg":math.degrees(turn),"native_advance_m":advance,
                "native_lateral_m":y,"native_arc_target_error_m":error,
                "native_chord_m":math.dist(start[0][:2],finish[0][:2])}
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


def drive_profile(motion,gait):
    """Leave the accepted crawl geometry intact; compact uses the verified long forward stride."""
    if gait not in ("crawl","compact","adaptive"):
        raise ValueError("Unknown gait")
    from walk_profile import get_teleop_profile
    return get_teleop_profile("long" if gait in ("compact","adaptive") and motion=="forward" else MOTION_PROFILES[motion])
