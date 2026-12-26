"""First free-base diagonal support experiment; not a dynamic gait or trot."""
from dataclasses import dataclass
import math

from crawl_gait import smoothstep
from leg_kinematics import JOINTS, LEGS
from quasistatic_step import BODY_HEIGHT_M, add, sub, com_body, margin

PAIRS=(("fl","rr"),("fr","rl"))
LIFT_M=.025
FOOT_RADIUS_M=.028
HOLD_S=.60
FORWARD_STEP_M=.020
PULSE_S=.20  # distinct transient qualification, not the sustained hold
SWING_DURATION_S=.65  # reduced exposure to unstable diagonal support; original limits retained
REPEATED_LIFT_M=.020
REPEATED_RISE_S=.60
REPEATED_LOWER_S=.40
BASE_TRANSFER_S=2.0
FAST_RECOVERY_S=.85
# Fastest accepted v0.5.9 headless run, commit bcd1d220; see FAST_DIAGONAL.md.
BASELINE_ACTIVE_SIM_S=34.88
BASELINE_SPEED_MPS=.06731/34.88
MAX_FAST_ACTIVE_SIM_S=.85*BASELINE_ACTIVE_SIM_S
MIN_FAST_SPEED_MPS=1.15*BASELINE_SPEED_MPS
PLAN_LINE_LIMIT_M=.001
MAX_BODY_SHIFT_M=.040
MAX_JOINT_SPEED=.85
MIN_CLEARANCE_M=.012
MAX_LINE_ERROR_M=.020
MAX_SUPPORT_DRIFT_M=.025
MAX_TILT_RAD=.10
MAX_GYRO_RAD_S=.40
MAX_SAMPLE_GAP_S=.25


def line_coordinates(point,a,b):
    """Signed distance to the infinite support line and fraction along segment."""
    if any(len(p)<2 or not all(map(math.isfinite,p)) for p in (point,a,b)):
        raise ValueError("Invalid diagonal support geometry")
    dx,dy=b[0]-a[0],b[1]-a[1]
    length=math.hypot(dx,dy)
    if length<.10:
        raise ValueError("Degenerate diagonal support segment")
    px,py=point[0]-a[0],point[1]-a[1]
    return (dx*py-dy*px)/length,(px*dx+py*dy)/(length*length),(-dy/length,dx/length)


def aligned_body(g,m,feet,support,reference=(0.,0.,BODY_HEIGHT_M)):
    """Solve a small COM-centering translation using both support foot centres."""
    if tuple(support) not in PAIRS:
        raise ValueError("Expected opposite diagonal support pair")
    body=reference
    for _ in range(30):
        q={n:v for l in LEGS for n,v in zip(g[l].names,g[l].inverse(sub(feet[l],body)))}
        d,u,normal=line_coordinates(add(body,com_body(g,m,q)),*(feet[l] for l in support))
        if abs(d)<1e-7:
            if not .20<=u<=.80 or math.dist(body[:2],reference[:2])>MAX_BODY_SHIFT_M:
                raise ValueError("COM alignment outside segment/body translation envelope")
            return body
        body=(body[0]-d*normal[0],body[1]-d*normal[1],BODY_HEIGHT_M)
    raise ValueError("COM-centering iteration did not converge")


@dataclass(frozen=True)
class DiagonalStage:
    label:str
    kind:str
    swing:tuple
    support:tuple
    body:tuple
    feet:dict
    points:tuple
    max_line_error_m:float|None
    min_four_foot_margin_m:float|None
    peak_joint_rad_s:float


def plan_diagonal(g,m,nominal,step_m=0.,*,repeated=False,fast=False):
    """One bounded lift/step per diagonal; four-foot recovery between pairs."""
    if step_m not in (0.,FORWARD_STEP_M):
        raise ValueError("Only stationary or 20 mm forward diagonal qualification supported")
    if repeated and step_m!=FORWARD_STEP_M:
        raise ValueError("Repeated timing is forward-only")
    if fast and not repeated:
        raise ValueError("Fast transfer timing is restricted to the repeated forward trial")
    recovery=FAST_RECOVERY_S if fast else BASE_TRANSFER_S
    lift_height=REPEATED_LIFT_M if repeated else LIFT_M
    rise=REPEATED_RISE_S if repeated else SWING_DURATION_S
    lower=REPEATED_LOWER_S if repeated else SWING_DURATION_S
    centre=(0.,0.,BODY_HEIGHT_M)
    feet0={l:add(centre,g[l].forward([nominal[n] for n in g[l].names])) for l in LEGS}
    if any(abs(p[2]-FOOT_RADIUS_M)>.001 for p in feet0.values()):
        raise ValueError("Nominal feet not on expected flat floor")
    body,feet,q0=centre,feet0,tuple(nominal[n] for n in JOINTS)
    result=[]
    for index,swing in enumerate(PAIRS):
        support=tuple(l for l in LEGS if l not in swing)
        current=dict(feet)
        start_centre=(index*step_m/2,0.,BODY_HEIGHT_M)
        finish_centre=((index+1)*step_m/2,0.,BODY_HEIGHT_M)
        placed={l:(p[0]+(step_m if l in swing else 0.),p[1],p[2]) for l,p in current.items()}
        lifted={l:(p[0],p[1],p[2]+(lift_height if l in swing else 0.)) for l,p in placed.items()}
        for kind,target,duration in (("align",current,BASE_TRANSFER_S),("lift",lifted,rise),("lower",placed,lower),("centre",placed,recovery)):
            start_body,start_feet=body,feet
            end_body=finish_centre if kind=="centre" else aligned_body(g,m,target,support,start_centre)
            samples=[];line_errors=[];margins=[];peak=0.
            for i in range(1,round(duration/.05)+1):
                u=smoothstep(i/round(duration/.05))
                feet={l:add(start_feet[l],tuple(u*v for v in sub(target[l],start_feet[l]))) for l in LEGS}
                body=(aligned_body(g,m,feet,support,start_centre) if kind in ("lift","lower") else
                      add(start_body,tuple(u*v for v in sub(end_body,start_body))))
                q=tuple(v for l in LEGS for v in g[l].inverse(sub(feet[l],body)))
                rates=[abs(a-b)/.05 for a,b in zip(q,q0)]
                if any(r>min(MAX_JOINT_SPEED,lim) for r,lim in zip(rates,[v for l in LEGS for v in g[l].velocities])):
                    raise ValueError("Diagonal plan exceeds joint velocity envelope")
                peak=max(peak,max(rates))
                com=add(body,com_body(g,m,dict(zip(JOINTS,q))))
                if kind in ("lift","lower"):
                    d,u_line,_=line_coordinates(com,*(feet[l] for l in support))
                    if abs(d)>PLAN_LINE_LIMIT_M or not .20<=u_line<=.80:
                        raise ValueError("Planned COM too far from diagonal support segment")
                    line_errors.append(abs(d))
                else:
                    margins.append(margin(com,[feet[l] for l in LEGS]))
                    if margins[-1]<.025:
                        raise ValueError("Insufficient planned four-foot support margin")
                samples.append((round(i*.05,6),q));q0=q
            result.append(DiagonalStage(f"{'+'.join(swing).upper()} {kind}",kind,swing,support,body,dict(feet),
                         tuple(samples),max(line_errors) if line_errors else None,min(margins) if margins else None,peak))
    if math.dist(q0,tuple(nominal[n] for n in JOINTS))>1e-8:
        raise ValueError("Diagonal plan does not return to nominal stance")
    return result


def lift_evidence(stage,feet,com,reference,contacts,rpy,gyro):
    """Require measured FK clearance of BOTH feet, plus fresh support contacts."""
    if stage.kind!="lift" or tuple(stage.swing) not in PAIRS or set(stage.support)!=set(LEGS)-set(stage.swing):
        raise ValueError("Invalid diagonal lift stage")
    if any(not all(map(math.isfinite,p)) for p in (*feet.values(),com,*reference.values(),rpy,gyro)):
        raise RuntimeError("Invalid measured lift geometry")
    if any(contacts.get(l)!="CONTACT" for l in stage.support):
        raise RuntimeError("Missing fresh diagonal support contact")
    if any(contacts.get(l) not in ("NO_CONTACT","STALE") for l in stage.swing):
        raise RuntimeError("Swing foot still reports contact")
    clearances={l:feet[l][2]-FOOT_RADIUS_M for l in stage.swing}
    if any(not MIN_CLEARANCE_M<=v<=.045 for v in clearances.values()):
        raise RuntimeError(f"Both lifted feet need 12–45 mm estimated clearance: {clearances}")
    drift=max(math.dist(feet[l],reference[l]) for l in stage.support)
    if drift>MAX_SUPPORT_DRIFT_M or any(abs(feet[l][2]-FOOT_RADIUS_M)>.012 for l in stage.support):
        raise RuntimeError("Estimated support-foot drift/height exceeded bound")
    d,u,_=line_coordinates(com,*(feet[l] for l in stage.support))
    if abs(d)>MAX_LINE_ERROR_M or not .15<=u<=.85:
        raise RuntimeError(f"Estimated COM outside diagonal alignment bound: {d:.4f} m, fraction {u:.3f}")
    if max(map(abs,rpy[:2]))>MAX_TILT_RAD or math.hypot(*gyro)>MAX_GYRO_RAD_S:
        raise RuntimeError("IMU tilt or angular rate exceeded diagonal hold envelope")
    return {"clearance_m":clearances,"support_foot_drift_m":drift,"com_line_error_m":abs(d),
            "com_segment_fraction":u,"contacts":dict(contacts)}


class LiftWindow:
    """Reject sparse or nonadvancing samples; hold begins at first valid evidence."""
    def __init__(self,hold_s=HOLD_S):
        if hold_s not in (HOLD_S,PULSE_S):
            raise ValueError("Unknown diagonal qualification duration")
        self.hold_s=hold_s
        self.max_gap_s=.10 if hold_s==PULSE_S else MAX_SAMPLE_GAP_S
        self.rows=[]

    def record(self,stamp,row):
        if type(stamp)!=int or stamp<0 or (self.rows and not 0<stamp-self.rows[-1]["stamp_ns"]<=self.max_gap_s*1e9):
            raise RuntimeError("Diagonal hold pose timestamps nonadvancing or too sparse")
        self.rows.append({"stamp_ns":stamp,**row})
        return (stamp-self.rows[0]["stamp_ns"])/1e9

    def summary(self):
        if len(self.rows)<5 or (self.rows[-1]["stamp_ns"]-self.rows[0]["stamp_ns"])/1e9<self.hold_s:
            raise RuntimeError("Incomplete measured diagonal hold")
        return {"required_sim_s":self.hold_s,"observations":len(self.rows),"hold_sim_s":(self.rows[-1]["stamp_ns"]-self.rows[0]["stamp_ns"])/1e9,
                "min_clearance_m":min(v for r in self.rows for v in r["clearance_m"].values()),
                "max_com_line_error_m":max(r["com_line_error_m"] for r in self.rows),
                "max_support_drift_m":max(r["support_foot_drift_m"] for r in self.rows)}


def forward_placement(stage,feet,reference):
    """Actual-pose + measured-joint reconstructed placement, not planned motion."""
    if stage.kind!="lower" or tuple(stage.swing) not in PAIRS or set(stage.support)!=set(LEGS)-set(stage.swing):
        raise ValueError("Not a diagonal placement stage")
    if set(feet)!=set(LEGS) or set(reference)!=set(LEGS) or any(
        len(p)!=3 or not all(map(math.isfinite,p)) for p in (*feet.values(),*reference.values())):
        raise RuntimeError("Invalid measured placement geometry")
    advances={l:feet[l][0]-reference[l][0] for l in stage.swing}
    lateral={l:abs(feet[l][1]-reference[l][1]) for l in stage.swing}
    drift=max(math.dist(feet[l],reference[l]) for l in stage.support)
    if any(not .012<=v<=.035 for v in advances.values()):
        raise RuntimeError(f"Both swing feet must actually advance 12–35 mm: {advances}")
    if max(lateral.values())>.012 or drift>.012:
        raise RuntimeError(f"Lateral placement/support drift exceeded 12 mm: {lateral}, {drift:.4f} m")
    if any(abs(p[2]-FOOT_RADIUS_M)>.012 for p in feet.values()):
        raise RuntimeError("Estimated foot height outside floor tolerance at placement")
    return {"advance_m":advances,"lateral_m":lateral,"support_drift_m":drift}


def forward_world_result(start,finish):
    """Native Gazebo stationary model pose endpoints, already cross-checked."""
    a,yaw_a=start;b,yaw_b=finish
    if len(a)!=3 or len(b)!=3 or not all(map(math.isfinite,(*a,*b,yaw_a,yaw_b))):
        raise RuntimeError("Invalid native forward endpoint")
    dx,dy,dz=sub(b,a)
    yaw=math.atan2(math.sin(yaw_b-yaw_a),math.cos(yaw_b-yaw_a))
    if not .012<=dx<=.035 or abs(dy)>.012 or abs(dz)>.015 or abs(yaw)>.035:
        raise RuntimeError(f"Native forward displacement outside acceptance: dx={dx:.4f}, dy={dy:.4f}, dz={dz:.4f}, yaw={yaw:.4f}")
    return {"native_forward_m":dx,"native_lateral_m":dy,"native_height_change_m":dz,"native_heading_change_rad":yaw}


REPEATED_CYCLES=3
REPEATED_RADIUS_M=.15


def repeated_forward_result(start,finish,cycles):
    """Require exactly three contiguous, individually verified native cycles."""
    if len(cycles)!=REPEATED_CYCLES:
        raise RuntimeError("Three complete forward diagonal cycles required")
    previous=start
    total=0.
    for i,row in enumerate(cycles,1):
        if row.get("cycle")!=i:
            raise RuntimeError("Missing or out-of-order forward diagonal cycle")
        a,b=row["native_start"],row["native_finish"]
        if math.dist(a[0],previous[0])>1e-8 or abs(a[1]-previous[1])>1e-8:
            raise RuntimeError("Native cycle pose chain discontinuity")
        result=forward_world_result(a,b)
        total+=result["native_forward_m"]
        previous=b
    if math.dist(previous[0],finish[0])>.006 or abs(previous[1]-finish[1])>.015:
        raise RuntimeError("Body moved after completing final diagonal cycle")
    a,yaw_a=start;b,yaw_b=finish
    dx,dy,dz=sub(b,a)
    yaw=math.atan2(math.sin(yaw_b-yaw_a),math.cos(yaw_b-yaw_a))
    if not all(map(math.isfinite,(dx,dy,dz,yaw))) or not (
        .012*REPEATED_CYCLES<=dx<=.035*REPEATED_CYCLES and abs(dy)<=.020
        and abs(dz)<=.015 and abs(yaw)<=.065 and abs(dx-total)<=.006
    ):
        raise RuntimeError(f"Cumulative native forward motion outside limits: dx={dx:.4f}, dy={dy:.4f}, yaw={yaw:.4f}")
    return {"native_forward_m":dx,"native_lateral_m":dy,"native_height_change_m":dz,"native_heading_change_rad":yaw,
            "sum_cycle_advance_m":total,"completed_cycles":len(cycles)}

def fast_timing_result(cycles):
    """Reject speed claims without three valid independently measured cycles."""
    if len(cycles)!=REPEATED_CYCLES:
        raise RuntimeError("Fast timing requires three complete cycles")
    total=sim=wall=0.
    for i,row in enumerate(cycles,1):
        if row.get("cycle")!=i:
            raise RuntimeError("Fast timing cycle sequence invalid")
        measured=forward_world_result(row["native_start"],row["native_finish"])
        dt,wt=row["active_sim_s"],row["active_wall_s"]
        if not all(map(math.isfinite,(dt,wt))) or min(dt,wt)<=0 or dt<2*(BASE_TRANSFER_S+FAST_RECOVERY_S+REPEATED_RISE_S+REPEATED_LOWER_S+PULSE_S)-.10:
            raise RuntimeError("Missing or invalid measured cycle duration")
        total+=measured["native_forward_m"];sim+=dt;wall+=wt
    speed=total/sim
    metrics={"active_sim_s":sim,"active_wall_s":wall,"verified_avg_forward_mps":speed,
        "baseline_active_sim_s":BASELINE_ACTIVE_SIM_S,"baseline_verified_avg_forward_mps":BASELINE_SPEED_MPS,
        "time_reduction_fraction":1-sim/BASELINE_ACTIVE_SIM_S,
        "speed_gain_fraction":speed/BASELINE_SPEED_MPS-1}
    if sim>MAX_FAST_ACTIVE_SIM_S or speed<MIN_FAST_SPEED_MPS:
        raise RuntimeError(f"Measured speed improvement not sufficient: {sim:.2f} sim s, {speed*1000:.2f} mm/s; need <= {MAX_FAST_ACTIVE_SIM_S:.2f} s and >= {MIN_FAST_SPEED_MPS*1000:.2f} mm/s")
    return metrics
