"""Transport-independent supervisor for a *simulated* research robot."""
from dataclasses import dataclass
import math

def clamp(x,l,h):return max(l,min(h,x))
def angle_wrap(x):return math.atan2(math.sin(x),math.cos(x))

@dataclass(frozen=True)
class Clearance:
    front:float
    rear:float
    left:float
    right:float
    closest:float

def scan_clearance(ranges, angle_min, angle_increment, min_range, max_range):
    """Conservative sector minima. +inf means no return up to sensor range."""
    if not ranges or not all(math.isfinite(v) for v in (angle_min,angle_increment,min_range,max_range)) or angle_increment==0 or min_range<0 or max_range<=min_range:
        return None
    sectors={k:[] for k in ('front','rear','left','right')}
    for i,r in enumerate(ranges):
        if r==math.inf:r=max_range
        # A too-close return can appear as -inf; conservatively treat it as min range.
        if r==-math.inf or (math.isfinite(r) and r<min_range):r=min_range
        if not math.isfinite(r) or r>max_range+.001:continue
        a=angle_wrap(angle_min+i*angle_increment)
        for key,center in [('front',0.),('rear',math.pi),('left',math.pi/2),('right',-math.pi/2)]:
            if abs(angle_wrap(a-center))<=math.pi/3:sectors[key].append(r)
    if not all(len(v)>=3 for v in sectors.values()):return None
    d={k:min(v) for k,v in sectors.items()}
    return Clearance(**d,closest=min(d.values()))

class Supervisor:
    def __init__(self,max_linear=.10,max_yaw=.18,timeout=.5,sensor_timeout=1.,tilt_limit=.42,stop_distance=.55,turn_clearance=.38):
        self.max_linear=min(.10,max(0.,max_linear))
        self.max_yaw=min(.18,max(0.,max_yaw))
        self.timeout=max(.1,min(.7,timeout));self.sensor_timeout=max(.2,min(2.,sensor_timeout))
        self.tilt_limit=max(.15,min(.50,tilt_limit))
        self.stop_distance=max(.45,stop_distance);self.turn_clearance=max(.30,turn_clearance)
        self.mode='MANUAL';self.enabled=False;self.latched=False;self.reason='operator approval required'
        self.sensors={};self.commands={};self.tilt=None;self.clearance=None;self.joint_valid=False
        self.last_tick=None
    @property
    def state(self):
        return 'LATCHED' if self.latched else ('ENABLED_'+self.mode if self.enabled else 'DISABLED')
    def sensor(self,key,now,valid=True):
        self.sensors[key]=(now,bool(valid))
    def valid(self,now):
        for k in ('imu','scan','odom','joints'):
            sample=self.sensors.get(k)
            if sample is None or not sample[1] or not 0<=now-sample[0]<=self.sensor_timeout:
                return False,'missing, invalid or stale '+k
        if self.tilt is None or max(abs(t) for t in self.tilt)>self.tilt_limit:
            return False,'simulated body tilt exceeds limit'
        if self.clearance is None:return False,'no valid laser sectors'
        return True,'telemetry valid'
    def command(self,source,now,values):
        if len(values)!=3 or not all(math.isfinite(x) for x in values):
            self.commands.pop(source,None)
            return False
        self.commands[source]=(now,tuple(values));return True
    def switch_mode(self,mission):
        self.enabled=False;self.commands.clear();self.mode='MISSION' if mission else 'MANUAL'
        self.reason='mode selected; explicit enable required'
    def enable(self,value,now):
        self.commands.clear()
        if not value:
            self.enabled=False;self.reason='operator disabled motion';return True,self.reason
        if self.latched:return False,'protective stop latched; reset required'
        ok,why=self.valid(now)
        if not ok:return False,why
        self.enabled=True;self.reason='enabled '+self.mode.lower();return True,self.reason
    def stop(self,reason):
        self.enabled=False;self.latched=True;self.commands.clear();self.reason=reason
    def reset(self,now):
        if self.enabled:return False,'disable before reset'
        ok,why=self.valid(now)
        if not ok:return False,why
        self.latched=False;self.commands.clear();self.reason='stop reset; explicit enable required'
        return True,self.reason
    def output(self,now):
        zero=(0.,0.,0.)
        if self.last_tick is not None and now<self.last_tick:
            self.stop('simulation clock moved backwards; relaunch recommended')
        self.last_tick=now
        if not self.enabled or self.latched:return zero
        ok,why=self.valid(now)
        if not ok:self.stop(why);return zero
        c=self.commands.get(self.mode)
        if c is None or not 0<=now-c[0]<=self.timeout:
            self.reason='awaiting fresh operator or mission command';return zero
        x,y,w=c[1];x=clamp(x,-self.max_linear,self.max_linear);y=clamp(y,-.06,.06);w=clamp(w,-self.max_yaw,self.max_yaw)
        proximity=self.clearance
        blocked=False
        if (x>0 and proximity.front<self.stop_distance) or (x<0 and proximity.rear<self.stop_distance):x=0.;blocked=True
        if (y>0 and proximity.left<self.stop_distance) or (y<0 and proximity.right<self.stop_distance):y=0.;blocked=True
        if abs(w)>0 and proximity.closest<self.turn_clearance:w=0.;blocked=True
        self.reason='laser clearance prevented motion component' if blocked else 'bounded command'
        return x,y,w
