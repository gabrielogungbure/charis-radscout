"""Continuous forward diagonal gait, bounded feedback and independent evidence.

Simulation-only: a kinematic outer loop over existing position-controlled legs.
No force/torque controller, hardware qualification or exact velocity guarantee.
"""
from dataclasses import dataclass
import math
from leg_kinematics import LEGS, JOINTS
from quasistatic_step import rx, ry, com_body, world_point

PAIRS=(("fl","rr"),("fr","rl"))
PERIOD=1.60
DUTY=.65
LIFT=.025
REAR_LIFT=.036
COM_X_BIAS_M=.018
TARGET=.055
MIN_SPEED=.050
RAMP_CYCLES=2
STEADY_CYCLES=4
TOTAL_CYCLES=2*RAMP_CYCLES+STEADY_CYCLES
DURATION=TOTAL_CYCLES*PERIOD
DT=.04
MAX_RATE=2.65  # separate dynamic-only ceiling, below URDF's 3 rad/s
DESIGN_RATE=2.2
HEIGHT=.3594
FOOT_RADIUS=.028
MAX_TILT=.16
MAX_YAW=.12
MAX_GYRO=2.
MAX_DRIFT=.10
MIN_CLEARANCE=.008
MIN_PAIR_SAMPLES=3
MIN_PAIR_SPAN=.06
NOMINAL_TARGET=(0.,0.,0.,0.)

def clip(x,limit):return max(-limit,min(limit,x))
def smooth(x):
    x=max(0.,min(1.,x))
    return x*x*(3.-2.*x)

def envelope(t):
    return smooth(t/(RAMP_CYCLES*PERIOD))*smooth((DURATION-t)/(RAMP_CYCLES*PERIOD))

def phase(leg,t):
    i=0 if leg in PAIRS[0] else 1
    return (t/PERIOD+.5*i)%1.

def swing_pair(t):
    if t<=0 or t>=DURATION:return ()
    return tuple(l for l in LEGS if phase(l,t)>=DUTY)

@dataclass(frozen=True)
class Feedback:
    roll:float=0.
    pitch:float=0.
    yaw:float=0.
    height:float=0.
    observed_roll:float=0.
    observed_pitch:float=0.
    observed_yaw:float=0.

def feedback(prior,rpy,gyro,height,dt):
    """PD attitude trim, proportional height trim, finite and slew limited."""
    if not all(map(math.isfinite,(*rpy,*gyro,height,dt))) or not 0<dt<=.20:
        raise ValueError("Invalid feedback input")
    if max(map(abs,rpy[:2]))>MAX_TILT or abs(rpy[2])>MAX_YAW or math.hypot(*gyro)>MAX_GYRO:
        raise ValueError("Feedback outside dynamic attitude guard")
    goal=(clip(-.65*rpy[0]-.035*gyro[0],.055),
          clip(-.65*rpy[1]-.035*gyro[1],.055),
          clip(-.55*rpy[2]-.035*gyro[2],.045),
          clip(.55*(height-HEIGHT),.010))
    prev=(prior.roll,prior.pitch,prior.yaw,prior.height)
    alpha=1-math.exp(-dt/.12)
    command=tuple(a+clip(alpha*(b-a),limit*dt) for a,b,limit in zip(prev,goal,(.30,.30,.25,.06)))
    # Swing placement lives in the gravity-aligned frame, not the
    # corrective stance attitude. Predict the short servo horizon.
    observed_prev=(prior.observed_roll,prior.observed_pitch,prior.observed_yaw)
    observed=tuple(old+clip(alpha*(clip(v+.035*w,.08)-old),.30*dt) for old,v,w in zip(observed_prev,rpy,gyro))
    return Feedback(*command,*observed)

class Gait:
    def __init__(self,g,m,nominal,speed=TARGET):
        if not .025<=speed<=.065:raise ValueError("Dynamic qualification speed outside bounded range")
        self.g=g;self.nominal=tuple(nominal[n] for n in JOINTS)
        self.feet={l:g[l].forward([nominal[n] for n in g[l].names]) for l in LEGS}
        self.com=com_body(g,m,nominal);self.speed=speed

    def targets(self,t,trim=Feedback()):
        if not math.isfinite(t):raise ValueError("Invalid gait time")
        if max(abs(trim.roll),abs(trim.pitch))>.055001 or abs(trim.yaw)>.045001 or abs(trim.height)>.010001 or max(abs(trim.observed_roll),abs(trim.observed_pitch),abs(trim.observed_yaw))>.100001:
            raise ValueError("Unbounded trim")
        a=envelope(t)
        if a==0:return dict(self.feet)
        stroke=self.speed*PERIOD*DUTY
        feet={};swing=tuple(swing_pair(t))
        for l in LEGS:
            p=phase(l,t)
            if p<DUTY:
                x=stroke*(.5-p/DUTY);z=0.
            else:
                u=(p-DUTY)/(1-DUTY)
                # Hermite interpolation with matched backward stance velocity
                # at both ends; smooth reversal, zero touchdown vertical rate.
                tangent=-self.speed*PERIOD*(1-DUTY)
                x=-stroke/2+stroke*smooth(u)+tangent*(2*u**3-3*u*u+u)
                z=(REAR_LIFT if l.startswith("r") else LIFT)*math.sin(math.pi*u)**2
            x0,y0,z0=self.feet[l]
            feet[l]=(x0+a*(x+self.com[0]-COM_X_BIAS_M),y0,z0+a*z)
        # Feedforward lateral COM alignment during the two-foot interval.
        # A smooth weight vanishes at toe-off and touchdown; bounded to 16 mm.
        shift=0.
        if swing:
            support=[l for l in LEGS if l not in swing]
            p,q=(feet[l] for l in support)
            slope=(q[1]-p[1])/(q[0]-p[0])
            crossing=p[1]+slope*(self.com[0]-p[0])
            u=(phase(swing[0],t)-DUTY)/(1-DUTY)
            shift=clip(-.75*crossing*math.sin(math.pi*u)**2,.016)*a
        result={}
        for l,(x,y,z) in feet.items():
            y+=shift;z+=a*trim.height
            # Keep the proven body-restoring stance trim. Correct only
            # the swing height in the gravity frame, avoiding fast lateral
            # or sagittal target changes from instantaneous body attitude.
            yaw=a*trim.yaw
            c,s=math.cos(yaw),math.sin(yaw)
            local=(c*x+s*y,-s*x+c*y,z)
            base=rx(ry(local,-a*trim.pitch),-a*trim.roll)
            p=phase(l,t)
            u=(p-DUTY)/(1-DUTY)
            w=math.sin(math.pi*u)**2 if l in swing else 0.
            level=rx(ry(local,-a*trim.observed_pitch),-a*trim.observed_roll)
            result[l]=(base[0],base[1],base[2]+w*clip(level[2]-base[2],.016))
        return result

    def joints(self,t,trim=Feedback()):
        feet=self.targets(t,trim)
        return tuple(q for l in LEGS for q in self.g[l].inverse(feet[l]))

    def preflight(self):
        last=self.nominal;peak=0.
        for k in range(1,round(DURATION/.01)+1):
            t=k*.01
            q=self.joints(t)
            peak=max(peak,max(abs(x-y)/.01 for x,y in zip(q,last)));last=q
            # Check all corner trims for IK reachability (actual rate checked online).
            if k%10==0:
                for sign in (-1,1):
                    self.joints(t,Feedback(sign*.055,-sign*.055,sign*.045,sign*.010,sign*.10,-sign*.10,sign*.10))
        if peak>DESIGN_RATE or math.dist(last,self.nominal)>1e-8:
            raise ValueError(f"Dynamic plan exceeds design limit or fails closure: {peak:.3f}")
        return {"target_mps":self.speed,"period_s":PERIOD,"duty":DUTY,"lift_m":LIFT,"rear_lift_m":REAR_LIFT,"com_forward_bias_m":COM_X_BIAS_M,
                "duration_s":DURATION,"steady_cycles":STEADY_CYCLES,"peak_feedforward_joint_rad_s":peak,
                "joint_rate_limit_rad_s":MAX_RATE}

def limit_target(previous,desired,dt):
    if not 0<dt<=.20 or len(previous)!=12 or len(desired)!=12 or not all(map(math.isfinite,(*previous,*desired))):
        raise ValueError("Invalid streamed joint targets")
    return tuple(a+clip(b-a,MAX_RATE*dt) for a,b in zip(previous,desired))

def measured_feet(g,q,xyz,rpy):
    return {l:world_point(g[l].forward([q[n] for n in g[l].names]),xyz,rpy) for l in LEGS}

class Evidence:
    def __init__(self):
        self.windows={(i,p):[] for i in range(RAMP_CYCLES,RAMP_CYCLES+STEADY_CYCLES) for p in range(2)}
        # phase of pair B straddles cycle boundary; each steady cycle has one
        # contiguous swing of each pair with this offset and duty.
        self.rows=[];self.last=-1.;self.last_support=None
    def add(self,t,xyz,rpy,gyro,feet,contacts,tracking,trim):
        if not all(map(math.isfinite,(t,*xyz,*rpy,*gyro,tracking))) or t<=self.last:
            raise RuntimeError("Invalid/nonadvancing gait measurements")
        if self.last>=0 and t-self.last>.20:raise RuntimeError("Dynamic feedback sample gap")
        self.last=t
        if not .32<=xyz[2]<=.40 or max(map(abs,rpy[:2]))>MAX_TILT or abs(rpy[2])>MAX_YAW or math.hypot(*gyro)>MAX_GYRO or abs(xyz[1])>MAX_DRIFT or tracking>.20:
            raise RuntimeError(f"Dynamic stability/tracking bound: xyz={xyz}, rpy={rpy}, gyro={gyro}, tracking={tracking:.3f}")
        # Missing contact is not treated as lift. Two positively observed
        # support feet plus two reconstructed clear feet establish a paired lift.
        clearance={l:feet[l][2]-FOOT_RADIUS for l in LEGS}
        if len(contacts)>=2:self.last_support=t
        if self.last_support is None or t-self.last_support>.16:
            raise RuntimeError("Sustained loss of positive contact support")
        k=int(t/PERIOD)
        for p,pair in enumerate(PAIRS):
            key=(k,p);support=set(LEGS)-set(pair)
            if (key in self.windows and set(swing_pair(t))==set(pair)
                and support<=contacts and min(clearance[l] for l in pair)>=MIN_CLEARANCE):
                self.windows[key].append(t)
        row={"sim_s":t,"xyz":xyz,"rpy":rpy,"gyro":gyro,"estimated_clearance_m":clearance,"positive_contacts":sorted(contacts),"tracking_error_rad":tracking,
             "trim":{"roll":trim.roll,"pitch":trim.pitch,"yaw":trim.yaw,"height":trim.height,"observed_roll":trim.observed_roll,"observed_pitch":trim.observed_pitch,"observed_yaw":trim.observed_yaw}}
        self.rows.append(row);return row
    def summary(self):
        checks=[]
        for (i,p),times in self.windows.items():
            best=[];current=[]
            for t in times:
                if current and t-current[-1]>.10:current=[]
                current.append(t)
                if len(current)>len(best):best=current[:]
            span=best[-1]-best[0] if best else 0.
            checks.append({"cycle":i-RAMP_CYCLES+1,"pair":list(PAIRS[p]),"samples":len(best),"span_s":span})
        if any(c["samples"]<MIN_PAIR_SAMPLES or c["span_s"]<MIN_PAIR_SPAN for c in checks):
            raise RuntimeError(f"Insufficient simultaneous diagonal lift/support evidence: {checks}")
        return {"paired_lifts":checks,"samples":len(self.rows),
            "max_roll_pitch_rad":max(max(map(abs,r["rpy"][:2])) for r in self.rows),
            "max_gyro_rad_s":max(math.hypot(*r["gyro"]) for r in self.rows),
            "max_tracking_error_rad":max(r["tracking_error_rad"] for r in self.rows),
            "height_range_m":[min(r["xyz"][2] for r in self.rows),max(r["xyz"][2] for r in self.rows)]}
