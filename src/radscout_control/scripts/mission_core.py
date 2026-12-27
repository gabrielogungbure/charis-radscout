"""Pure supervised mission FSM. Every motion request uses a single bounded cycle.

No actuator access, dynamic obstacle claim or hardware safety certification.
A mission is autonomous only within the qualified straight static-scene corridor.
"""
import math
from navigation_core import SAFE_GOAL, BLOCKED_GOAL, waypoint_decision, WAYPOINT_STOP, HOME_TOL

DWELL_S=5.
ACTIVE={"ARMING","OUTBOUND","DWELL","RETURN"}
HALTING={"PAUSING","ABORTING"}
IDLE_STATES={"IDLE","COMPLETE","BLOCKED","ABORTED"}
STABLE={"READY","STOPPED"}

def boundary(data):
    n=data.get("navigation")
    live=data.get("xyz")
    native=(data.get("native") or {}).get("xyz")
    survey=(data.get("survey") or {}).get("latest")
    stamp=data.get("pose_stamp_ns")
    if (data.get("state") not in STABLE or data.get("pose_stale") or not n or
        n.get("cycle")!=data.get("cycles") or not live or not native or
        not survey or survey.get("cycle")!=n["cycle"] or type(stamp)!=int or stamp<n["stamp_ns"] or
        math.dist(n["xyz"],native)>.015 or math.dist(live,native)>.015):
        return None
    if not all(map(math.isfinite,(*live,*native))):return None
    return n

class Mission:
    def __init__(self):
        self.state="IDLE";self.detail="Waiting for operator start"
        self.phase="OUTBOUND";self.goal=SAFE_GOAL;self.home=None;self.id=0
        self.step=None;self.dwell_start=None;self.dwell_pose=None
        self.dwell_s=0.;self.halt_since=None;self.halt_step=None
        self.events=[];self.enable_sent=False;self.mode="inspection"
        self.start_cycles=0;self.outbound=None;self.arrival_cycle=None
        self.halt_deadline=None
    def event(self,name,data,**fields):
        n=data.get("navigation") or {}
        self.events.append({"event":name,"mission_id":self.id,"mode":self.mode,
            "state":self.state,"cycle":data.get("cycles"),"sim_stamp_ns":data.get("pose_stamp_ns"),
            "xyz":n.get("xyz"),**fields})
    def transition(self,state,detail,data):
        self.state=state;self.detail=detail
        self.event("transition",data,detail=detail)
    def start(self,data,lease,goal=SAFE_GOAL):
        if not lease:return False,"Supervision heartbeat missing"
        if self.state not in IDLE_STATES:return False,"Mission already active or paused"
        n=boundary(data)
        if data.get("state")!="SUPPORTED" and n is None:
            return False,"Verified supported or standing pose required"
        if self.home is not None and (n is None or math.dist(n["xyz"][:2],self.home)>HOME_TOL):
            return False,"Return home before another inspection"
        self.id+=1;self.goal=goal;self.mode="inspection";self.phase="OUTBOUND"
        self.step=None;self.dwell_start=None;self.dwell_pose=None;self.dwell_s=0.
        self.enable_sent=False;self.outbound=None;self.arrival_cycle=None
        self.start_cycles=data.get("cycles",0)
        self.event("start_requested",data,goal=list(goal))
        if n:
            if self.home is None:self.home=tuple(n["xyz"][:2])
            self.transition("OUTBOUND","Checking inspection corridor",data)
        else:self.transition("ARMING","Releasing support; verifying stable standing",data)
        return True,"Mission request accepted"
    def halt(self,kind,reason,data,now):
        if self.state not in ACTIVE|{"PAUSED","PAUSING"}:
            return False,"No active or paused mission"
        if kind=="PAUSING" and self.state not in {"OUTBOUND","DWELL","RETURN"}:
            return False,"Pause requires inspection or return"
        self.halt_step=self.step.copy() if self.step else None
        self.halt_since=None;self.halt_deadline=now+180.
        self.transition(kind,reason,data)
        return True,reason
    def resume(self,data,lease):
        if not lease or self.state!="PAUSED" or boundary(data) is None:
            return False,"Resume requires supervised, verified paused standing"
        self.step=None;self.dwell_start=None;self.dwell_s=0.
        self.transition(self.phase,"Resuming mission",data)
        return True,"Resume accepted"
    def return_home(self,data,lease):
        if (not lease or self.state not in {"ABORTED","BLOCKED","PAUSED"} or
            self.home is None or boundary(data) is None):
            return False,"Return requires verified stopped pose and supervision"
        self.mode="recovery";self.phase="RETURN";self.step=None;self.dwell_start=None
        self.event("return_requested",data,home=list(self.home))
        self.transition("RETURN","Checking return corridor",data)
        return True,"Return accepted"
    def fail(self,reason,data):
        self.step=None;self.transition("FAILED",reason,data)
    def tick(self,data,now,lease,telemetry):
        """Return (motion or None, enable-request flag). Caller publishes neutral otherwise."""
        if data.get("state")=="FAILED" and self.state!="FAILED":
            self.fail("Drive failed: "+str(data.get("detail","")),data)
        if self.state in ACTIVE and (not lease or not telemetry):
            self.halt("ABORTING","Supervision or telemetry lost; stop at cycle end",data,now)
        if self.state in HALTING:
            if now>self.halt_deadline:
                self.fail("Unable to verify stopped posture after halt",data)
                return None,False
            n=boundary(data) if telemetry else None
            # A command in transit can still be admitted. Require a stable
            # neutral observation for 0.6 wall seconds, and completion of a
            # positively observed executing cycle before confirming a halt.
            expected=self.halt_step["cycle"] if self.halt_step and self.halt_step["started"] else None
            if (n and data.get("neutral") and data.get("executing_cycle") is None and
                (expected is None or n["cycle"]>=expected)):
                if self.halt_since is None:self.halt_since=now
                if now-self.halt_since>=.6:
                    terminal="PAUSED" if self.state=="PAUSING" else "ABORTED"
                    self.step=None;self.halt_step=None;self.halt_since=None
                    self.transition(terminal,"Verified standing after pause" if terminal=="PAUSED" else "Verified standing after abort",data)
            else:self.halt_since=None
            return None,False
        if self.state not in ACTIVE:return None,False
        if not telemetry:return None,False
        if self.state=="ARMING":
            if data.get("state")=="SUPPORTED" and not self.enable_sent:
                self.enable_sent=True;return None,True
            n=boundary(data)
            if n:
                self.home=tuple(n["xyz"][:2])
                self.transition("OUTBOUND","Standing verified; checking waypoint",data)
            return None,False
        n=boundary(data)
        if self.state=="DWELL":
            self.phase="DWELL"
            if not n:
                self.fail("Verified stationary posture lost during dwell",data);return None,False
            stamp=data["pose_stamp_ns"]
            if self.dwell_start is None:
                self.dwell_start=stamp;self.dwell_pose=tuple(n["xyz"])
                self.event("dwell_started",data,required_sim_s=DWELL_S)
            if stamp<self.dwell_start or math.dist(data["xyz"],self.dwell_pose)>.015:
                self.fail("Dwell clock or pose guard failed",data);return None,False
            self.dwell_s=(stamp-self.dwell_start)/1e9
            if self.dwell_s>=DWELL_S:
                self.event("dwell_verified",data,sim_s=self.dwell_s,arrival_xyz=list(self.dwell_pose),
                           synthetic_index=data["survey"]["latest"]["synthetic_index"])
                self.after_dwell(data)
            return None,False
        # A request is pulsed until exactly one cycle is observed executing,
        # then immediately neutralised. No further request until stable hold.
        if self.step is not None:
            s=self.step;count=data.get("cycles",-1)
            if count>s["cycle"]:
                self.fail("Unexpected extra cycle",data);return None,False
            if n and n["cycle"]==s["cycle"]:
                self.event("cycle_verified",data,direction=s["direction"])
                self.step=None;return None,False
            if data.get("executing_cycle")==s["cycle"] and data.get("state") in {"RUNNING","STOP_PENDING"}:
                if not s["started"]:
                    s["started"]=True;self.event("cycle_started",data,direction=s["direction"],requested_cycle=s["cycle"])
                return None,False
            if s["started"]:return None,False
            if n and data.get("detail") in {"Obstacle in planned corridor","Unobserved corridor","Missing corroborated boundary scan","Outside mapped envelope"}:
                self.step=None;self.transition("BLOCKED",data["detail"],data);return None,False
            if now-s["time"]>12.:
                self.halt("ABORTING","Cycle admission not confirmed",data,now);return None,False
            return s["direction"],False
        if not n:return None,False
        goal=self.goal if self.state=="OUTBOUND" else self.home
        tolerance=.035 if self.state=="OUTBOUND" else HOME_TOL
        direction,reason=waypoint_decision(n,goal,tolerance)
        if direction=="blocked":
            self.transition("BLOCKED",reason,data);return None,False
        if direction=="reached":
            if self.state=="OUTBOUND":
                self.outbound=math.dist(n["xyz"][:2],self.home)
                self.arrival_cycle=n["cycle"];self.phase="DWELL";self.dwell_start=None
                self.event("waypoint_reached",data,goal=list(goal),error_m=math.dist(n["xyz"][:2],goal))
                self.transition("DWELL","Stable inspection dwell",data)
            else:
                self.event("home_verified",data,home=list(self.home),error_m=math.dist(n["xyz"][:2],self.home))
                self.transition("COMPLETE","Returned; stable standing verified",data)
            return None,False
        if n["cycle"]-self.start_cycles>=14:
            self.transition("BLOCKED","Mission cycle limit reached",data);return None,False
        if not data.get("neutral"):return None,False
        self.step={"cycle":n["cycle"]+1,"direction":direction,"time":now,"started":False}
        self.event("cycle_requested",data,direction=direction,requested_cycle=self.step["cycle"])
        return direction,False
    def after_dwell(self,data):
        self.phase="RETURN";self.transition("RETURN","Dwell complete; returning home",data)
    def snapshot(self,data):
        n=data.get("navigation") or {}
        return {"mission_id":self.id,"state":self.state,"detail":self.detail,"mode":self.mode,
            "phase":self.phase,"goal":list(self.goal),"home":self.home,"dwell_sim_s":self.dwell_s,
            "dwell_required_s":DWELL_S,"cycles":data.get("cycles",0),"drive_state":data.get("state","STARTUP"),
            "outbound_m":self.outbound,"arrival_cycle":self.arrival_cycle,
            "home_error_m":math.dist(n["xyz"][:2],self.home) if n and self.home else None}

class ContinuousMission(Mission):
    """Stream one bounded direction until the drive-side waypoint guard stops.

    The ordinary mission FSM still owns arming, dwell, pause, abort, lease
    expiry, and recovery. Actual waypoint admission remains in the driver.
    """
    def tick(self,data,now,lease,telemetry):
        if self.state not in {"OUTBOUND","RETURN"} or not lease or not telemetry or data.get("state")=="FAILED":
            return super().tick(data,now,lease,telemetry)
        if self.step is None:
            return super().tick(data,now,lease,telemetry)
        s=self.step;state=data.get("state");executing=data.get("executing_cycle")
        n=boundary(data)
        if state=="RUNNING":
            if data.get("active")!=s["direction"]:
                self.halt("ABORTING","Unexpected active direction",data,now)
                return None,False
            if isinstance(executing,int) and (not s["started"] or executing>s["cycle"]):
                s["cycle"]=executing;s["started"]=True
                self.event("cycle_started",data,direction=s["direction"],requested_cycle=executing)
            return s["direction"],False
        if state in {"STOP_PENDING","HOLDING"}:
            # Ensure neutral during the mandatory terminal standing hold.
            if isinstance(executing,int):
                s["cycle"]=max(s["cycle"],executing);s["started"]=True
            return None,False
        if n and (s["started"] or n["cycle"]>=s["cycle"]):
            self.event("segment_verified",data,direction=s["direction"])
            self.step=None
            goal=self.goal if self.state=="OUTBOUND" else self.home
            decision,_=waypoint_decision(n,goal,.035 if self.state=="OUTBOUND" else HOME_TOL)
            if decision=="reached" and data.get("stop_reason")==WAYPOINT_STOP:
                return super().tick(data,now,lease,telemetry)
            # Any unexpected stop is latched; never automatically recommence
            # motion after a watchdog, blocked corridor, or exhausted budget.
            self.transition("BLOCKED",data.get("stop_reason") or "Continuous segment stopped before waypoint",data)
            return None,False
        return super().tick(data,now,lease,telemetry)

    def snapshot(self,data):
        return {**super().snapshot(data),"mobility":"continuous"}


class DynamicMission(Mission):
    """Continuously commanded, independently braked segments.

    Reuse the established explicit arming, dwell, pause, abort and supervision
    state machine. A completed segment is an endpoint, not an oscillator cycle.
    Never restart an unexpected stop or infer arrival from command duration.
    A planned brake that undershoots may request a bounded correction.
    """
    def tick(self,data,now,lease,telemetry):
        from dynamic_navigation_core import mission_waypoint, WAYPOINT_BRAKE, GOAL_TOL
        if self.state in ACTIVE and (not lease or not telemetry):
            self.halt("ABORTING","Supervision or telemetry lost; controlled deceleration",data,now)
        if self.state not in {"OUTBOUND","RETURN"} or data.get("state")=="FAILED":
            return super().tick(data,now,lease,telemetry)
        n=boundary(data);state=data.get("state")
        goal=self.goal if self.state=="OUTBOUND" else self.home
        tolerance=GOAL_TOL if self.state=="OUTBOUND" else HOME_TOL
        if self.step is not None:
            s=self.step
            if state=="RUNNING":
                if (not s["started"] and data.get("active")==s["direction"] and
                    data.get("executing_cycle")==s["cycle"]-1 and now-s["time"]<1.):
                    return s["direction"],False
                if data.get("active")!=s["direction"] or data.get("executing_cycle")!=s["cycle"]:
                    self.halt("ABORTING","Unexpected dynamic segment",data,now)
                    return None,False
                if not s["started"]:
                    s["started"]=True;self.event("segment_started",data,direction=s["direction"],requested_cycle=s["cycle"])
                return s["direction"],False
            if state in {"STOPPING","HOLDING"}:
                if data.get("executing_cycle")==s["cycle"]:s["started"]=True
                return None,False
            if n and n["cycle"]==s["cycle"]:
                self.event("segment_verified",data,direction=s["direction"],stop_reason=data.get("stop_reason"))
                self.step=None
                decision,_=mission_waypoint(n,goal,tolerance)
                if decision=="reached" and data.get("stop_reason")==WAYPOINT_BRAKE:
                    return self.arrive(data,n,goal)
                if (data.get("stop_reason")==WAYPOINT_BRAKE and decision==s["direction"] and
                    not s.get("correction") and n["cycle"]-self.start_cycles<8 and math.dist(n["xyz"][:2],goal)<=.10 and
                    math.dist(n["xyz"][:2],goal)<s["start_error"]-.015):
                    self.step={"cycle":n["cycle"]+1,"direction":decision,"time":now,"started":False,
                               "correction":True,"start_error":math.dist(n["xyz"][:2],goal)}
                    self.event("waypoint_correction",data,direction=decision,remaining_m=self.step["start_error"])
                    return None,False
                self.transition("BLOCKED",data.get("stop_reason") or "Dynamic segment stopped before waypoint",data)
                return None,False
            if now-s["time"]>12. and not s["started"]:
                self.halt("ABORTING","Dynamic segment admission not confirmed",data,now)
                return None,False
            return (None if s["started"] or not data.get("neutral") else s["direction"]),False
        if n is None:return None,False
        decision,reason=mission_waypoint(n,goal,tolerance)
        if decision=="blocked":
            self.transition("BLOCKED",reason,data);return None,False
        if decision=="reached":return self.arrive(data,n,goal)
        # The mission driver accepts only the original fixed inspection waypoint
        # and home. No approximate or arbitrary goals enter the velocity path.
        if (self.state=="OUTBOUND" and not self.allowed_outbound(goal)) or (self.state=="OUTBOUND" and decision!="forward") or (self.state=="RETURN" and decision!="reverse"):
            self.transition("BLOCKED","Dynamic mission only qualifies forward inspection and reverse return",data);return None,False
        if not data.get("neutral"):return None,False
        if n["cycle"]-self.start_cycles>=8:
            self.transition("BLOCKED","Dynamic mission segment limit reached",data);return None,False
        self.step={"cycle":n["cycle"]+1,"direction":decision,"time":now,"started":False,
                   "correction":False,"start_error":math.dist(n["xyz"][:2],goal)}
        self.event("segment_requested",data,direction=decision,requested_cycle=self.step["cycle"])
        return decision,False
    def allowed_outbound(self,goal):return tuple(goal)==SAFE_GOAL
    def arrive(self,data,n,goal):
        if self.state=="OUTBOUND":
            self.outbound=math.dist(n["xyz"][:2],self.home)
            self.arrival_cycle=n["cycle"];self.phase="DWELL";self.dwell_start=None
            self.event("waypoint_reached",data,goal=list(goal),error_m=math.dist(n["xyz"][:2],goal))
            self.transition("DWELL","Stable inspection dwell",data)
        else:
            self.event("home_verified",data,home=list(self.home),error_m=math.dist(n["xyz"][:2],self.home))
            self.transition("COMPLETE","Returned; stable standing verified",data)
        return None,False
    def snapshot(self,data):
        return {**super().snapshot(data),"mobility":"dynamic","gait_cycles":data.get("gait_cycles",0)}

class SurveyMission(DynamicMission):
    """Supervised, ordered, two-waypoint inspection on the qualified corridor."""
    def __init__(self):
        super().__init__()
        self.route_index=0;self.checkpoints=[];self.route_blocked=False
    def start(self,data,lease,goal=SAFE_GOAL):
        from route_core import ROUTE_POINTS
        blocked=tuple(goal)==BLOCKED_GOAL
        result=super().start(data,lease,BLOCKED_GOAL if blocked else ROUTE_POINTS[0])
        if result[0]:
            self.route_index=0;self.checkpoints=[];self.route_blocked=blocked
        return result
    def allowed_outbound(self,goal):
        from route_core import ROUTE_POINTS
        return not self.route_blocked and tuple(goal)==ROUTE_POINTS[self.route_index]
    def target_packet(self):
        from route_core import target_name
        # The packet does not authorize movement. It labels the exact next
        # segment; the exclusive Twist lease and drive admission remain required.
        if self.state not in {"OUTBOUND","RETURN"} or not self.step:return None
        goal=self.goal if self.state=="OUTBOUND" else self.home
        name=target_name(goal,self.home,self.state=="RETURN")
        return (name,self.step["cycle"]) if name else None
    def after_dwell(self,data):
        from route_core import ROUTE_POINTS
        from survey_core import HIGH_INDEX
        n=boundary(data);sample=data["survey"]["latest"]
        row={"waypoint":self.route_index+1,"target":list(self.goal),
             "cycle":n["cycle"],"xyz":n["xyz"],"index":sample["synthetic_index"],
             "band":"HIGH" if sample["synthetic_index"]>=HIGH_INDEX else "BACKGROUND",
             "dwell_sim_s":self.dwell_s}
        self.checkpoints.append(row);self.event("survey_checkpoint",data,**row)
        if self.route_index+1<len(ROUTE_POINTS):
            self.route_index+=1;self.goal=ROUTE_POINTS[self.route_index]
            self.phase="OUTBOUND";self.dwell_start=None;self.dwell_s=0.
            self.transition("OUTBOUND",f"Checking survey waypoint {self.route_index+1}",data)
        else:super().after_dwell(data)
    def snapshot(self,data):
        from route_core import ROUTE_POINTS
        return {**super().snapshot(data),"mobility":"survey","route":list(ROUTE_POINTS),
                "waypoint":self.route_index+1,"checkpoints":self.checkpoints}
