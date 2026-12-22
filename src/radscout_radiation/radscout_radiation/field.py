"""Dimensionless fictional survey field. NOT radiation physics or dose."""
import math
from dataclasses import dataclass

@dataclass(frozen=True)
class Zone:
    x:float;y:float;amplitude:float;width:float

# Locations correspond to harmless mock equipment in the training hall.
ZONES=(Zone(2.7,1.7,76.,.82),Zone(2.8,-1.9,65.,.91),Zone(-2.7,1.5,38.,1.05))
BACKGROUND=3.
def value_at(x,y):
    if not math.isfinite(x) or not math.isfinite(y):raise ValueError('invalid synthetic survey position')
    return BACKGROUND+sum(z.amplitude*math.exp(-((x-z.x)**2+(y-z.y)**2)/(2*z.width**2)) for z in ZONES)

class SurveyGrid:
    def __init__(self,resolution=.20,limit=800):
        if not .05<=resolution<=1.0:raise ValueError('invalid grid resolution')
        self.resolution=resolution;self.cells={};self.limit=limit
    def add(self,x,y,value):
        if not all(math.isfinite(v) for v in (x,y,value)):return
        k=(math.floor(x/self.resolution),math.floor(y/self.resolution))
        if k not in self.cells:
            if len(self.cells)>=self.limit:return
            self.cells[k]=[value,1,len(self.cells)]
        else:
            m,n,i=self.cells[k];self.cells[k]=[m+(value-m)/(n+1),n+1,i]
    def samples(self):
        for (ix,iy),(mean,count,idx) in self.cells.items():
            yield((ix+.5)*self.resolution,(iy+.5)*self.resolution,mean,count,idx)
