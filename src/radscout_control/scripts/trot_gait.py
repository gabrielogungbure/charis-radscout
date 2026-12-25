"""Fixed-base diagonal-pair rehearsal only; never commands free locomotion."""
import math
from crawl_gait import PlannedPoint, smoothstep, CYCLES, DT_S, TRANSITION_S
from crawl_metrics import CrawlTracker
from leg_kinematics import JOINTS, LEGS

PAIRS=(frozenset(("fl","rr")),frozenset(("fr","rl")))
PERIOD_S=5.
DUTY=.60
STROKE_M=.080
LIFT_M=.040
MAX_SPEED=1.2


def foot_target(leg,t,nominal):
    offset=0. if leg in PAIRS[0] else .5
    phase=(t/PERIOD_S-offset+DUTY)%1.
    if math.isclose(phase,1.,abs_tol=1e-12):
        phase=0.
    if math.isclose(phase,DUTY,abs_tol=1e-12):
        phase=DUTY
    swing=phase>=DUTY
    u=(phase-DUTY)/(1-DUTY) if swing else phase/DUTY
    x=STROKE_M*((-.5+smoothstep(u)) if swing else (.5-smoothstep(u)))
    z=LIFT_M*math.sin(math.pi*u)**2 if swing else 0.
    return (nominal[0]+x,nominal[1],nominal[2]+z),swing


def plan_trot(geometries,nominal):
    if set(geometries)!=set(LEGS) or set(nominal)!=set(JOINTS):
        raise ValueError("Incomplete geometry")
    feet0={l:g.forward(g.check_angles([nominal[n] for n in g.names])) for l,g in geometries.items()}
    q0=tuple(nominal[n] for n in JOINTS)
    plan=[PlannedPoint(0.,q0,feet0,())]
    residual=0.
    def add(t,feet,swing):
        nonlocal residual
        if swing and frozenset(swing) not in PAIRS:
            raise ValueError("Non-diagonal planned swing")
        q=[]
        for l in LEGS:
            g=geometries[l]
            angles=g.inverse(feet[l])
            q.extend(angles)
            residual=max(residual,math.dist(g.forward(angles),feet[l]))
        plan.append(PlannedPoint(t,tuple(q),feet,tuple(swing)))
    start={l:foot_target(l,0.,feet0[l])[0] for l in LEGS}
    # At t=0 both pairs are at floor height; ramps never lift a foot.
    for i in range(1,round(TRANSITION_S/DT_S)+1):
        t=i*DT_S
        add(t,{l:tuple(a+(b-a)*smoothstep(t/TRANSITION_S) for a,b in zip(feet0[l],start[l])) for l in LEGS},())
    for i in range(1,round(PERIOD_S*CYCLES/DT_S)+1):
        t=i*DT_S
        targets={l:foot_target(l,t,feet0[l]) for l in LEGS}
        add(TRANSITION_S+t,{l:targets[l][0] for l in LEGS},[l for l in LEGS if targets[l][1]])
    last=plan[-1].feet
    for i in range(1,round(TRANSITION_S/DT_S)+1):
        t=i*DT_S
        add(TRANSITION_S+PERIOD_S*CYCLES+t,
            {l:tuple(a+(b-a)*smoothstep(t/TRANSITION_S) for a,b in zip(last[l],feet0[l])) for l in LEGS},())
    vmax=[min(MAX_SPEED,.5*v) for l in LEGS for v in geometries[l].velocities]
    peak=0.
    for a,b in zip(plan,plan[1:]):
        dt=b.time_s-a.time_s
        if dt<=0: raise ValueError("Non-increasing trot trajectory")
        for x,y,limit in zip(a.positions,b.positions,vmax):
            speed=abs(y-x)/dt
            if speed>limit: raise ValueError(f"Trot speed limit exceeded: {speed:.4f}")
            peak=max(peak,speed)
    return plan,{"planned_cycles":CYCLES,"planned_points":len(plan),"planned_duration_s":plan[-1].time_s,
                 "max_ik_residual_m":residual,"max_planned_joint_speed_rad_s":peak,
                 "diagonal_pairs":[sorted(p) for p in PAIRS]}


class TrotTracker(CrawlTracker):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.pair_counts=[0,0]

    def record(self,stamp,names,desired,measured):
        n=len(self.stamps)
        super().record(stamp,names,desired,measured)
        if len(self.stamps)==n: return
        q=dict(zip(names,measured))
        raised=frozenset(l for l,g in self.geometries.items()
                         if g.forward([q[n] for n in g.names])[2]-self.nominal_feet[l][2]>=.020)
        if len(raised)>1:
            if raised not in PAIRS: raise ValueError("Measured mixed diagonal swing")
            self.pair_counts[PAIRS.index(raised)]+=1

    def summary(self,cycles):
        data=super().summary(cycles)
        if min(self.pair_counts)<10:
            raise ValueError("Insufficient measured simultaneous diagonal lift")
        return {**data,"diagonal_lift_samples":{"+".join(sorted(p)):n for p,n in zip(PAIRS,self.pair_counts)}}
