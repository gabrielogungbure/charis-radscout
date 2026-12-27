"""Drive-side braking and observed static-corridor guards for dynamic missions."""
import math
from navigation_core import (SAFE_GOAL, HOME_TOL, GUARD_RADIUS, RESOLUTION, ORIGIN, SIZE,
    center, segment_distance)
from dynamic_drive_core import RAMP

WAYPOINT_BRAKE="Waypoint braking"
GOAL_TOL=.035
MAX_SEGMENT_S=24.
# Conservative speed envelope derived from the qualified flat-floor motion.
# The actual braking corridor is checked against the body-centre map on each
# sample, including all deceleration samples. These are simulation-only bounds.
# CI measured full-amplitude stop excursions up to 55 mm forward and
# 65 mm reverse. Reserve at least a further 35 mm at full amplitude,
# independently of nominal endpoint prediction.
MAX_FORWARD_MPS=.038
MAX_REVERSE_MPS=.044
BRAKE_ALLOWANCE=.04
STOP_BIAS=.006

def observed_corridor(grid,start,goal):
    """Equivalent inflation to the existing corridor check, visit local cells only."""
    if len(grid)!=SIZE*SIZE or len(start)!=2 or len(goal)!=2 or not all(map(math.isfinite,(*start,*goal))):
        return "Invalid map or goal"
    margin=GUARD_RADIUS+RESOLUTION/math.sqrt(2)
    if any(not ORIGIN+margin<=v<=-ORIGIN-margin for v in (*start,*goal)):
        return "Outside mapped envelope"
    limits=[]
    for a,b in zip(start,goal):
        limits.append((max(0,math.floor((min(a,b)-margin-ORIGIN)/RESOLUTION)),
                       min(SIZE-1,math.floor((max(a,b)+margin-ORIGIN)/RESOLUTION))))
    unknown=False
    for j in range(limits[1][0],limits[1][1]+1):
        for i in range(limits[0][0],limits[0][1]+1):
            idx=j*SIZE+i;v=grid[idx]
            if v==0:continue
            if segment_distance(center(idx),start,goal)<=margin:
                if v==100:return "Obstacle in planned corridor"
                unknown=True
    return "Unobserved corridor" if unknown else None

def mission_waypoint(snapshot,goal,tolerance):
    if not snapshot or not goal or len(goal)!=2 or not all(map(math.isfinite,goal)):
        return "blocked","Missing map or invalid goal"
    xyz=snapshot["xyz"];yaw=snapshot["yaw_rad"]
    if math.dist(xyz[:2],goal)<=tolerance:return "reached","Within verified waypoint tolerance"
    if abs(math.remainder(yaw,2*math.pi))>math.radians(5) or abs(goal[1]-xyz[1])>.06:
        return "blocked","Only near-axis straight waypoints qualified"
    reason=observed_corridor(snapshot["grid"],xyz[:2],goal)
    if reason:return "blocked",reason
    return ("forward" if goal[0]>xyz[0] else "reverse"),"Observed clear corridor"

def remaining_brake_time(progress):
    p=max(0.,min(1.,progress))
    # Integral of smoothstep(p) during linear ramp-down, in simulated seconds.
    return RAMP*(p**3-.5*p**4)

def stopping_distance(direction,progress,conservative=False):
    speed=(MAX_FORWARD_MPS if direction=="forward" else MAX_REVERSE_MPS) if conservative else (
        .030 if direction=="forward" else .030)
    return speed*remaining_brake_time(progress)+(BRAKE_ALLOWANCE if conservative else STOP_BIAS)

class DynamicCorridor:
    def __init__(self,home):
        self.home=tuple(home)
    def goal(self,direction):
        return SAFE_GOAL if direction=="forward" else self.home
    def admission(self,snapshot,xyz,yaw,request,cycle,goal=None):
        if request.direction not in ("forward","reverse"):return "Dynamic navigation supports straight segments only"
        if request.speed!="fast":return "Mission requires qualified Fast profile"
        if (not snapshot or snapshot["cycle"]!=cycle or math.dist(xyz,snapshot["xyz"])>.015 or
                abs(math.remainder(yaw-snapshot["yaw_rad"],2*math.pi))>.025):
            return "Missing corroborated boundary scan"
        goal=self.goal(request.direction) if goal is None else goal
        decision,why=mission_waypoint(snapshot,goal,GOAL_TOL if request.direction=="forward" else HOME_TOL)
        if decision=="reached":return "Waypoint already reached"
        if decision!=request.direction:return why if decision=="blocked" else "Requested direction would pass waypoint"
        return None
    def guard(self,snapshot,xyz,yaw,direction,progress,elapsed,stopping,goal=None):
        """Return controlled-stop reason; fail immediately on lost live clearance."""
        if not snapshot:raise RuntimeError("Dynamic navigation lost observed map")
        grid=snapshot["grid"];xy=xyz[:2]
        if observed_corridor(grid,xy,xy):
            raise RuntimeError("Live body envelope outside observed clear corridor")
        if abs(yaw)>math.radians(8) or abs(xy[1]-self.home[1])>.075:
            raise RuntimeError("Dynamic navigation departure from straight corridor")
        sign=1 if direction=="forward" else -1
        reserve=stopping_distance(direction,progress,True)
        end=(xy[0]+sign*reserve*math.cos(yaw),xy[1]+sign*reserve*math.sin(yaw))
        if stopping:return None
        if elapsed>MAX_SEGMENT_S:return "Dynamic segment time limit reached"
        goal=self.goal(direction) if goal is None else goal
        remain=sign*(goal[0]-xy[0])
        # The intent is to brake before the waypoint; the supervisor checks
        # actual corroborated endpoint tolerance and never assumes arrival.
        if observed_corridor(grid,xy,end):return "Braking corridor no longer observed clear"
        if remain<=stopping_distance(direction,progress):return WAYPOINT_BRAKE
        return None
