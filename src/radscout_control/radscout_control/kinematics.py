"""Original 12-DOF geometric reference model. Metres, radians, seconds.

Leg coordinates: x forward, y left, z up. Hip roll axis +x, pitch and
knee axes +y. Link origins extend down -z. No actual hardware interface.
"""
import math

LEGS = ('fl', 'fr', 'rl', 'rr')
JOINTS = tuple(f'{leg}_{joint}_joint' for leg in LEGS for joint in ('hip', 'thigh', 'knee'))
HIP = {'fl': (.205, .145), 'fr': (.205, -.145), 'rl': (-.205, .145), 'rr': (-.205, -.145)}
LIMITS = ((-.60, .60), (-1.40, .90), (.10, 2.30))
L1 = L2 = .20
BODY_HEIGHT = .34
FOOT_Y = .05

def clamp(value, lo, hi):
    return max(lo, min(hi, value))

def finite(*values):
    return all(math.isfinite(v) for v in values)

def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

def forward(q, l1=L1, l2=L2):
    a,b,c = q
    x = -l1*math.sin(b) - l2*math.sin(b+c)
    d = l1*math.cos(b) + l2*math.cos(b+c)
    return x, d*math.sin(a), -d*math.cos(a)

def inverse(x, y, z, l1=L1, l2=L2):
    """Return the knee-positive branch or raise on workspace/limit violation."""
    if not finite(x,y,z) or z >= -.05:
        raise ValueError('invalid foot target')
    radial = math.hypot(y,z)
    hip = math.atan2(y,-z)
    d = math.hypot(x,radial)
    if d >= l1+l2-.002 or d <= abs(l1-l2)+.002:
        raise ValueError('foot outside reachable workspace')
    cos_knee = (d*d-l1*l1-l2*l2)/(2*l1*l2)
    knee = math.acos(clamp(cos_knee,-1.,1.))
    thigh = math.atan2(-x,radial)-math.atan2(l2*math.sin(knee),l1+l2*math.cos(knee))
    q = (hip,thigh,knee)
    if not all(lo <= v <= hi for v,(lo,hi) in zip(q,LIMITS)):
        raise ValueError('joint limit violation')
    return q

def nominal_foot(leg):
    return 0., FOOT_Y if HIP[leg][1] > 0 else -FOOT_Y, -BODY_HEIGHT

def stance():
    return tuple(q for leg in LEGS for q in inverse(*nominal_foot(leg)))

def rpy_from_quaternion(x,y,z,w):
    if not finite(x,y,z,w):
        raise ValueError('nonfinite orientation')
    n=math.sqrt(x*x+y*y+z*z+w*w)
    if n < 1e-8:
        raise ValueError('zero quaternion')
    x,y,z,w = x/n,y/n,z/n,w/n
    return (math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
            math.asin(clamp(2*(w*y-z*x),-1.,1.)),
            math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

class CrawlGait:
    """Slow open-loop crawl, phase order FL→RR→FR→RL; three stance legs nominally.

    This is a heuristic kinematic controller with tilt compensation, not a
    validated dynamic-stability, torque, ground-contact, or balance controller.
    """
    OFFSETS={'fl':0.0,'rr':0.25,'fr':0.50,'rl':0.75}
    def __init__(self, period=1.8, duty=.80, lift=.048, slew=1.65):
        if not (.8<=period<=5.0 and .75<=duty<=.90 and 0<lift<=.07 and .1<=slew<=3.0):
            raise ValueError('gait parameter out of validated design bounds')
        self.period,self.duty,self.lift,self.slew=period,duty,lift,slew
        self.phase=0.
        self.blend=0.
        self.previous=stance()
        self.velocity=(0.,0.,0.)
    def set_initial(self, angles):
        if len(angles)!=12 or not finite(*angles):
            raise ValueError('invalid joint state')
        self.previous=tuple(clamp(q,*LIMITS[i%3]) for i,q in enumerate(angles))
    def step(self, dt, vx, vy, wz, roll=0.,pitch=0.):
        if not finite(dt,vx,vy,wz,roll,pitch) or dt<=0:
            return self.previous
        dt=min(dt,.05)
        vx,vy,wz=clamp(vx,-.10,.10),clamp(vy,-.06,.06),clamp(wz,-.18,.18)
        moving=math.hypot(vx,vy)+abs(wz)*.25>.005
        target=1. if moving else 0.
        self.blend+=clamp(target-self.blend,-dt*1.3,dt*1.1)
        # Ramp both velocity and gait blend; stop flows back into stance.
        self.velocity=tuple(v+clamp(goal-v,-dt*.30,dt*.30)
                            for v,goal in zip(self.velocity,(vx,vy,wz)))
        if self.blend>.001:
            self.phase=(self.phase+dt/self.period)%1.
        else:
            self.phase=0.
        swing_leg=None
        for leg in LEGS:
            if (self.phase+self.OFFSETS[leg])%1.>=self.duty:
                swing_leg=leg;break
        # Move desired body centre away from swing corner by translating feet
        # in the body frame. This is a small quasi-static heuristic, not proof
        # that the centre of mass stays within the support polygon.
        shift_x=shift_y=0.
        if swing_leg:
            ph=((self.phase+self.OFFSETS[swing_leg])%1.-self.duty)/(1.-self.duty)
            shift=math.sin(math.pi*ph)**2*self.blend
            shift_x=math.copysign(.018,HIP[swing_leg][0])*shift
            shift_y=math.copysign(.020,HIP[swing_leg][1])*shift
        desired=[]
        for leg in LEGS:
            hx,hy=HIP[leg];x0,y0,z0=nominal_foot(leg)
            ph=(self.phase+self.OFFSETS[leg])%1.
            local_vx=self.velocity[0]-self.velocity[2]*(hy+y0)
            local_vy=self.velocity[1]+self.velocity[2]*hx
            stride_x=clamp(local_vx*self.period*self.duty,-.13,.13)
            stride_y=clamp(local_vy*self.period*self.duty,-.08,.08)
            if ph<self.duty:
                travel=.5-ph/self.duty;lift=0.
            else:
                t=(ph-self.duty)/(1.-self.duty)
                travel=-.5+(3*t*t-2*t*t*t)
                lift=self.lift*math.sin(math.pi*t)**2
            # compensate body tilt in the world-vertical direction
            dz=clamp(-.65*roll*(hy+y0)+.65*pitch*hx,-.025,.025)
            t=(x0+self.blend*travel*stride_x+shift_x,
               y0+self.blend*travel*stride_y+shift_y,
               z0+self.blend*lift+dz)
            try:q=inverse(*t)
            except ValueError:q=inverse(*nominal_foot(leg))
            desired.extend(q)
        self.previous=tuple(clamp(old+clamp(new-old,-self.slew*dt,self.slew*dt),*LIMITS[i%3])
                            for i,(old,new) in enumerate(zip(self.previous,desired)))
        return self.previous
