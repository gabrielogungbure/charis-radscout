"""First free-base diagonal support experiment; not a dynamic gait or trot."""
from dataclasses import dataclass
import math
import hashlib
import json
from pathlib import Path

from crawl_gait import smoothstep
from leg_kinematics import JOINTS, LEGS
from quasistatic_step import BODY_HEIGHT_M, add, sub, com_body, margin

PAIRS=(("fl","rr"),("fr","rl"))
LIFT_M=.025
FOOT_RADIUS_M=.028
HOLD_S=.60
FORWARD_STEP_M=.020
WIDE_STEP_M=.025
# Shift the wide second-pair projection seed along the support segment rearward.
WIDE_SECOND_PAIR_SEED_BACK_M=.010
STANDARD_CYCLE_TRANSLATION_M=.050
MAX_WIDE_CYCLE_TRANSLATION_M=.055
WIDE_MIN_PAIR_ADVANCE_M=.020
WIDE_MIN_CYCLE_ADVANCE_M=.022
WIDE_MIN_TOTAL_ADVANCE_M=.075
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
    peak_body_xy_m:float


def plan_diagonal(g,m,nominal,step_m=0.,*,repeated=False,fast=False):
    """One bounded lift/step per diagonal; four-foot recovery between pairs."""
    if step_m not in (0.,FORWARD_STEP_M,WIDE_STEP_M):
        raise ValueError("Only stationary, 20 mm standard or 25 mm wide forward diagonal qualification supported")
    if repeated and step_m not in (FORWARD_STEP_M,WIDE_STEP_M):
        raise ValueError("Repeated timing is forward-only")
    if step_m==WIDE_STEP_M and not (repeated and fast):
        raise ValueError("Wide diagonal plan requires repeated faster recovery")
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
        align_reference=(start_centre[0]-WIDE_SECOND_PAIR_SEED_BACK_M,0.,BODY_HEIGHT_M) if step_m==WIDE_STEP_M and index==1 else start_centre
        placed={l:(p[0]+(step_m if l in swing else 0.),p[1],p[2]) for l,p in current.items()}
        lifted={l:(p[0],p[1],p[2]+(lift_height if l in swing else 0.)) for l,p in placed.items()}
        for kind,target,duration in (("align",current,BASE_TRANSFER_S),("lift",lifted,rise),("lower",placed,lower),("centre",placed,recovery)):
            start_body,start_feet=body,feet
            end_body=finish_centre if kind=="centre" else aligned_body(g,m,target,support,align_reference)
            samples=[];line_errors=[];margins=[];peak=0.
            peak_body=math.hypot(*start_body[:2])
            for i in range(1,round(duration/.05)+1):
                u=smoothstep(i/round(duration/.05))
                feet={l:add(start_feet[l],tuple(u*v for v in sub(target[l],start_feet[l]))) for l in LEGS}
                body=(aligned_body(g,m,feet,support,align_reference) if kind in ("lift","lower") else
                      add(start_body,tuple(u*v for v in sub(end_body,start_body))))
                peak_body=max(peak_body,math.hypot(*body[:2]))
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
                         tuple(samples),max(line_errors) if line_errors else None,min(margins) if margins else None,peak,peak_body))
    if math.dist(q0,tuple(nominal[n] for n in JOINTS))>1e-8:
        raise ValueError("Diagonal plan does not return to nominal stance")
    return result


def wide_motion_envelope(standard,wide):
    """Retain the standard planned-excursion residual, not a fixed standing radius.

    Wide-only limit is determined before release by sampled planned motion.
    No increase in error allowance; absolute adjustment capped at five mm.
    """
    if [s.label for s in standard]!=[s.label for s in wide] or len(wide)!=8:
        raise ValueError("Incompatible plans for wide motion envelope")
    base=max(s.peak_body_xy_m for s in standard)
    peak=max(s.peak_body_xy_m for s in wide)
    residual=STANDARD_CYCLE_TRANSLATION_M-base
    limit=peak+residual
    if not 0<residual or not STANDARD_CYCLE_TRANSLATION_M<=limit<=MAX_WIDE_CYCLE_TRANSLATION_M:
        raise ValueError("Wide planned body excursion outside the bounded envelope")
    return {"standard_planned_peak_xy_m":base,"wide_planned_peak_xy_m":peak,
            "planned_residual_allowance_m":residual,"cycle_translation_limit_m":limit}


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

def wide_travel_result(world,cycles,placements,final_advances):
    """A wider stride must actually cover the larger course, not just move the legs."""
    if len(cycles)!=REPEATED_CYCLES or world["native_forward_m"]<WIDE_MIN_TOTAL_ADVANCE_M:
        raise RuntimeError("Wide trial requires three cycles and at least 75 mm native travel")
    for row in cycles:
        advances=row["estimated_foot_advances_m"]
        dx=forward_world_result(row["native_start"],row["native_finish"])["native_forward_m"]
        if dx<WIDE_MIN_CYCLE_ADVANCE_M or set(advances)!=set(LEGS) or any(not WIDE_MIN_PAIR_ADVANCE_M<=v<=.035 for v in advances.values()):
            raise RuntimeError("Wide cycle lacks measured body or four-foot advance")
    if [(r["cycle"],tuple(r["pair"])) for r in placements]!=[(i,p) for i in range(1,REPEATED_CYCLES+1) for p in PAIRS]:
        raise RuntimeError("Wide trial lacks the six paired placements")
    if any(set(r["advance_m"])!=set(r["pair"]) or any(not WIDE_MIN_PAIR_ADVANCE_M<=v<=.035 for v in r["advance_m"].values()) for r in placements):
        raise RuntimeError("Wide pair placement advance below 20 mm")
    if set(final_advances)!=set(LEGS) or any(not WIDE_MIN_PAIR_ADVANCE_M*REPEATED_CYCLES<=v<=.035*REPEATED_CYCLES for v in final_advances.values()):
        raise RuntimeError("Wide trial final four-foot advance below bound")
    return {"wide_stride_m":WIDE_STEP_M,"planned_travel_m":REPEATED_CYCLES*WIDE_STEP_M,
            "minimum_required_native_travel_m":WIDE_MIN_TOTAL_ADVANCE_M}


def measured_timing(cycles, *, recovery_s):
    """Sum verified, contiguous native cycle measurements, not commands."""
    if len(cycles)!=REPEATED_CYCLES:
        raise RuntimeError("Timing requires three complete cycles")
    world=repeated_forward_result(cycles[0]["native_start"],cycles[-1]["native_finish"],cycles)
    sim=wall=0.
    for row in cycles:
        dt,wt=row["active_sim_s"],row["active_wall_s"]
        if not all(map(math.isfinite,(dt,wt))) or min(dt,wt)<=0 or dt<2*(BASE_TRANSFER_S+recovery_s+REPEATED_RISE_S+REPEATED_LOWER_S+PULSE_S)-.10:
            raise RuntimeError("Missing or invalid measured cycle duration")
        sim+=dt;wall+=wt
    total=world["sum_cycle_advance_m"]
    return {"active_sim_s":sim,"active_wall_s":wall,"verified_avg_forward_mps":total/sim,
            "sum_cycle_advance_m":total}


def load_standard_baseline(report, *, expected_plan=None):
    """Load an explicitly selected, completed standard-run evidence directory.

    The operator must ensure both trials used equivalent simulator settings
    and hardware; the files alone cannot establish that provenance.
    """
    report=Path(report).resolve()
    try:
        raw=report.read_bytes()
        data=json.loads(raw)
        directory=report.parent
        if (directory/"failure.json").exists():
            raise RuntimeError("Baseline directory contains failure evidence")
        cleanup=json.loads((directory/"cleanup.json").read_text())
        plan=json.loads((directory/"plan.json").read_text())
        recorded=[json.loads(line) for line in (directory/"cycles.jsonl").read_text().splitlines() if line.strip()]
        if (data["status"]!="pass" or data["scope"]!="unsupported three-cycle forward diagonal step; not dynamic trot"
            or data["contact_source"]!="ros_stream" or data["completed_cycles"]!=REPEATED_CYCLES
            or data["pose_stream"]["error"] is not None or cleanup["status"]!="pass"
            or cleanup["monitor_worker_joined"] is not True):
            raise RuntimeError("Baseline must be a successful standard repeated diagonal trial with clean shutdown")
        if any(not math.isfinite(data[k]["duration_s"]) or data[k]["duration_s"]<10.
               for k in ("initial_hold","final_hold")):
            raise RuntimeError("Baseline lacks verified standing holds")
        if data["cycles"]!=recorded:
            raise RuntimeError("Baseline cycle log does not match summary")
        if plan["cycles"]!=REPEATED_CYCLES or not math.isclose(plan["planned_travel_m"],FORWARD_STEP_M*REPEATED_CYCLES,abs_tol=1e-9):
            raise RuntimeError("Baseline plan must use the same number and length of steps")
        labels=[f"{a.upper()}+{b.upper()} {kind}" for a,b in PAIRS for kind in ("align","lift","lower","centre")]
        durations=[BASE_TRANSFER_S,REPEATED_RISE_S,REPEATED_LOWER_S,BASE_TRANSFER_S]*2
        stages=plan["relative_cycle"]
        if [s["label"] for s in stages]!=labels or any(not math.isclose(s["duration_s"],d,abs_tol=1e-9) for s,d in zip(stages,durations)):
            raise RuntimeError("Baseline must use standard diagonal stage timing")
        if expected_plan is not None:
            # Compare geometry and support identities, ignoring centre duration.
            keys=("label","swing","support","body","feet")
            canonical=lambda rows:json.dumps([{k:r[k] for k in keys} for r in rows],sort_keys=True)
            if canonical(stages)!=canonical(expected_plan):
                raise RuntimeError("Baseline and current gait geometry differ")
        expected_pairs=[(i,p) for i in range(1,REPEATED_CYCLES+1) for p in PAIRS]
        lifts=data["diagonal_lifts"];placements=data["placements"]
        if ([(r["cycle"],tuple(r["lifted"])) for r in lifts]!=expected_pairs
            or [(r["cycle"],tuple(r["pair"])) for r in placements]!=expected_pairs
            or any(not (math.isfinite(r["hold_sim_s"]) and r["hold_sim_s"]>=PULSE_S and r["observations"]>=5
                        and MIN_CLEARANCE_M<=r["min_clearance_m"]<=.045
                        and r["max_com_line_error_m"]<=MAX_LINE_ERROR_M
                        and r["max_support_drift_m"]<=.012) for r in lifts)):
            raise RuntimeError("Baseline lacks the six verified diagonal lifts and placements")
        if any(set(r["advance_m"])!=set(r["pair"]) or set(r["lateral_m"])!=set(r["pair"])
               or any(not .012<=v<=.035 for v in r["advance_m"].values())
               or any(not 0.<=v<=.012 for v in r["lateral_m"].values())
               or not 0.<=r["support_drift_m"]<=.012 for r in placements):
            raise RuntimeError("Baseline placement evidence outside acceptance")
        metrics=measured_timing(recorded,recovery_s=BASE_TRANSFER_S)
        for key,value in metrics.items():
            if not math.isclose(data[key],value,rel_tol=1e-8,abs_tol=1e-9):
                raise RuntimeError(f"Baseline {key} does not match measured cycles")
        # Final measured result is independently checked after the last centre.
        start=recorded[0]["native_start"]
        finish=([start[0][i]+data[k] for i,k in enumerate(
            ("native_forward_m","native_lateral_m","native_height_change_m"))],
            start[1]+data["native_heading_change_rad"])
        repeated_forward_result(start,finish,recorded)
        return {"source":"operator-selected standard run","report":str(report),
                "summary_sha256":hashlib.sha256(raw).hexdigest(),**metrics}
    except (OSError,ValueError,TypeError,KeyError,IndexError,OverflowError) as exc:
        raise RuntimeError(f"Invalid standard baseline evidence: {exc}") from exc


def fast_timing_result(cycles, *, baseline=None, require_pass=True):
    """Keep the 15% time AND speed requirement, with explicit baseline provenance."""
    measured=measured_timing(cycles,recovery_s=FAST_RECOVERY_S)
    if baseline is None:
        baseline={"source":"fixed headless CI reference (v0.5.9 bcd1d220)",
                  "active_sim_s":BASELINE_ACTIVE_SIM_S,
                  "verified_avg_forward_mps":BASELINE_SPEED_MPS}
    base_sim=baseline["active_sim_s"];base_speed=baseline["verified_avg_forward_mps"]
    if not all(math.isfinite(v) and v>0 for v in (base_sim,base_speed)):
        raise RuntimeError("Invalid timing baseline")
    max_time=.85*base_sim;min_speed=1.15*base_speed
    sim=measured["active_sim_s"];speed=measured["verified_avg_forward_mps"]
    passed=sim<=max_time and speed>=min_speed
    reason=None if passed else (f"Measured speed improvement not sufficient: {sim:.2f} sim s, {speed*1000:.2f} mm/s; "
                                f"need <= {max_time:.2f} s and >= {min_speed*1000:.2f} mm/s")
    metrics={**measured,"baseline":baseline,"baseline_active_sim_s":base_sim,"baseline_verified_avg_forward_mps":base_speed,
        "max_fast_active_sim_s":max_time,"min_fast_speed_mps":min_speed,
        "time_reduction_fraction":1-sim/base_sim,"speed_gain_fraction":speed/base_speed-1,
        "performance_status":"pass" if passed else "fail","performance_failure_reason":reason}
    if not passed and require_pass:
        raise RuntimeError(reason)
    return metrics
