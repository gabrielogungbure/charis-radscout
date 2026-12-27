"""Ideal CPU planar range sensor and conservative static-scene waypoint policy.

The shared obstacle dimensions are used by the Gazebo collision generator.
Navigation decisions only use observed grid cells, never those dimensions.
No dynamic obstacles, localisation, SLAM or hardware safety claims.
"""
from dataclasses import dataclass
import math

SENSOR_FRAME="radscout_sim_body"
MAP_FRAME="radscout_sim_world"
BEAMS=360
ANGLE_MIN=-math.pi
ANGLE_STEP=2*math.pi/BEAMS
RANGE_MAX=2.5
RANGE_MIN=.02
RESOLUTION=.05
SIZE=100
ORIGIN=-SIZE*RESOLUTION/2
# Approximate conservative planar envelope for this compact flat-floor trial,
# including legs, measured sway, and pose uncertainty; not a certified footprint.
GUARD_RADIUS=.39
CYCLE_RESERVE=.12
SAFE_GOAL=(.25,0.)
BLOCKED_GOAL=(.95,0.)

@dataclass(frozen=True)
class Box:
    name: str
    x: float
    y: float
    sx: float
    sy: float
    height: float
    @property
    def bounds(self):
        return (self.x-self.sx/2,self.y-self.sy/2,self.x+self.sx/2,self.y+self.sy/2)

BOXES=(Box("inspection_barrier",.90,0.,.24,.42,.72),
       Box("equipment_cabinet",.20,.92,.34,.32,.68),
       Box("service_cabinet",-.72,-.90,.34,.38,.68))

def ray_box(x,y,dx,dy,box):
    a,b,c,d=box.bounds
    lo,hi=0.,RANGE_MAX
    for p,v,mn,mx in ((x,dx,a,c),(y,dy,b,d)):
        if abs(v)<1e-12:
            if not mn<=p<=mx:return None
            continue
        t1,t2=sorted(((mn-p)/v,(mx-p)/v))
        lo=max(lo,t1);hi=min(hi,t2)
        if lo>hi:return None
    return lo if lo<RANGE_MAX else None

def scan_at(x,y,yaw,boxes=BOXES):
    if not all(map(math.isfinite,(x,y,yaw))):raise ValueError("Invalid scan pose")
    result=[]
    for i in range(BEAMS):
        a=yaw+ANGLE_MIN+i*ANGLE_STEP;dx,dy=math.cos(a),math.sin(a)
        hits=[t for box in boxes if (t:=ray_box(x,y,dx,dy,box)) is not None]
        result.append(max(RANGE_MIN,min(hits)) if hits else None)
    return result

def cell(x,y):
    i,j=math.floor((x-ORIGIN)/RESOLUTION),math.floor((y-ORIGIN)/RESOLUTION)
    return j*SIZE+i if 0<=i<SIZE and 0<=j<SIZE else None

def center(idx):
    return (ORIGIN+(idx%SIZE+.5)*RESOLUTION,ORIGIN+(idx//SIZE+.5)*RESOLUTION)

def integrate(grid,x,y,yaw,ranges):
    if len(grid)!=SIZE*SIZE or len(ranges)!=BEAMS:raise ValueError("Invalid scan or grid length")
    free,occupied=set(),set()
    for i,r in enumerate(ranges):
        if r is not None and (not math.isfinite(r) or not RANGE_MIN<=r<RANGE_MAX):
            raise ValueError("Invalid measured range")
        a=yaw+ANGLE_MIN+i*ANGLE_STEP;dx,dy=math.cos(a),math.sin(a)
        distance=RANGE_MAX if r is None else r
        for k in range(math.ceil(distance/(RESOLUTION/3))):
            t=k*RESOLUTION/3
            idx=cell(x+t*dx,y+t*dy)
            if idx is not None:free.add(idx)
        if r is not None:
            idx=cell(x+(r+.0001)*dx,y+(r+.0001)*dy)
            if idx is not None:occupied.add(idx)
    # Persistent occupied evidence in this strictly static world. Never clear
    # a hit with a neighbouring ray or a later pass.
    for idx in free-occupied:
        if grid[idx]!=100:grid[idx]=0
    for idx in occupied:grid[idx]=100
    return grid

def segment_distance(p,a,b):
    vx,vy=b[0]-a[0],b[1]-a[1]
    l=vx*vx+vy*vy
    t=max(0.,min(1.,((p[0]-a[0])*vx+(p[1]-a[1])*vy)/l)) if l else 0.
    return math.hypot(p[0]-a[0]-t*vx,p[1]-a[1]-t*vy)

def corridor_reason(grid,start,goal):
    """Require all cells intersecting the inflated straight corridor to be free."""
    if len(grid)!=SIZE*SIZE or not all(map(math.isfinite,(*start,*goal))):return "Invalid map or goal"
    margin=GUARD_RADIUS+RESOLUTION/math.sqrt(2)
    if any(not ORIGIN+margin<=v<=-ORIGIN-margin for v in (*start,*goal)):
        return "Outside mapped envelope"
    unknown=False
    for idx,v in enumerate(grid):
        if v==0:continue
        if segment_distance(center(idx),start,goal)<=margin:
            if v==100:return "Obstacle in planned corridor"
            unknown=True
    return "Unobserved corridor" if unknown else None

def cycle_reason(snapshot,xyz,yaw,direction,cycle):
    if direction not in ("forward","reverse"):return "Navigation trial supports straight cycles only"
    if (not snapshot or snapshot["cycle"]!=cycle or
        math.dist(xyz[:2],snapshot["xyz"][:2])>.015 or abs(math.remainder(yaw-snapshot["yaw_rad"],2*math.pi))>.025):
        return "Missing corroborated boundary scan"
    sign=1 if direction=="forward" else -1
    end=(xyz[0]+sign*CYCLE_RESERVE*math.cos(yaw),xyz[1]+sign*CYCLE_RESERVE*math.sin(yaw))
    return corridor_reason(snapshot["grid"],xyz[:2],end)

def waypoint_decision(snapshot,goal,tolerance=.035):
    if not snapshot or len(goal)!=2 or not all(map(math.isfinite,goal)):
        return "blocked","Missing map or invalid goal"
    x,y=snapshot["xyz"][:2];yaw=snapshot["yaw_rad"]
    if math.dist((x,y),goal)<=tolerance:return "reached","Within verified waypoint tolerance"
    if abs(math.remainder(yaw,2*math.pi))>math.radians(5) or abs(goal[1]-y)>.04:
        return "blocked","Only near-axis straight waypoints qualified"
    reason=corridor_reason(snapshot["grid"],(x,y),goal)
    if reason:return "blocked",reason
    direction="forward" if goal[0]>x else "reverse"
    reason=cycle_reason(snapshot,snapshot["xyz"],yaw,direction,snapshot["cycle"])
    return ("blocked",reason) if reason else (direction,"Observed clear corridor")

class Mapper:
    def __init__(self):
        self.grid=[-1]*(SIZE*SIZE);self.latest=None
    def record(self,cycle,stamp,xyz,yaw,measured_xyz,measured_yaw):
        if (type(cycle)!=int or type(stamp)!=int or stamp<0 or
            cycle!=(0 if self.latest is None else self.latest["cycle"]+1) or
            (self.latest is not None and stamp<=self.latest["stamp_ns"])):
            raise RuntimeError("Navigation requires ordered verified boundary scans")
        if (not all(map(math.isfinite,(*xyz,yaw,*measured_xyz,measured_yaw))) or
            len(xyz)!=3 or len(measured_xyz)!=3 or not .33<=xyz[2]<=.39 or
            math.dist(xyz,measured_xyz)>.015 or abs(math.remainder(yaw-measured_yaw,2*math.pi))>.025):
            raise RuntimeError("Navigation pose not corroborated")
        ranges=scan_at(*xyz[:2],yaw)
        integrate(self.grid,*xyz[:2],yaw,ranges)
        self.latest={"mode":"ideal_cpu_static_range","cycle":cycle,"stamp_ns":stamp,
                     "xyz":list(xyz),"yaw_rad":yaw,"ranges":ranges,"grid":list(self.grid),
                     "resolution":RESOLUTION,"size":SIZE,"origin":ORIGIN}
        return self.latest


# Continuous mission admission runs in the drive process, not in the
# asynchronous mission status consumer. Even a late command cannot carry
# the robot beyond an already verified goal or into an unobserved corridor.
WAYPOINT_STOP="Waypoint reached"
HOME_TOL=.075
MAX_SEGMENT_CYCLES=6

class ContinuousCorridor:
    def __init__(self,home):
        self.home=tuple(home)
        self.segment_start=None

    def reason(self,snapshot,xyz,yaw,direction,cycle,starting):
        reason=cycle_reason(snapshot,xyz,yaw,direction,cycle)
        # Check corroboration before considering the destination. A reached
        # waypoint may legitimately have no clearance for one further cycle.
        if reason=="Missing corroborated boundary scan" or direction not in ("forward","reverse"):
            return reason
        if not snapshot or snapshot["cycle"]!=cycle:
            return "Missing corroborated boundary scan"
        goal=SAFE_GOAL if direction=="forward" else self.home
        decision,why=waypoint_decision(snapshot,goal,.035 if direction=="forward" else HOME_TOL)
        if decision=="reached":return WAYPOINT_STOP
        if reason:return reason
        if decision!=direction:return why if decision=="blocked" else "Requested direction would pass waypoint"
        if starting:self.segment_start=cycle
        if self.segment_start is None or cycle-self.segment_start>=MAX_SEGMENT_CYCLES:
            return "Continuous segment cycle limit reached"
        return None
