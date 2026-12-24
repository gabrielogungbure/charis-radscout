"""Plan a short, flat-ground, quasi-static step using the accepted URDF."""
from dataclasses import dataclass
import math
from leg_kinematics import JOINTS, LEGS
from crawl_gait import smoothstep

ORDER = ("rl", "fl", "rr", "fr")
STEP_M = .030
LIFT_M = .040
BODY_HEIGHT_M = .359375
MIN_MARGIN_M = .025


def add(a, b):
    return tuple(x+y for x,y in zip(a,b))


def sub(a, b):
    return tuple(x-y for x,y in zip(a,b))


def rx(p, a):
    x,y,z = p
    return x, y*math.cos(a)-z*math.sin(a), y*math.sin(a)+z*math.cos(a)


def ry(p, a):
    x,y,z = p
    return x*math.cos(a)+z*math.sin(a), y, -x*math.sin(a)+z*math.cos(a)


def world_point(point, xyz, rpy):
    a,b,c = rpy
    x,y,z = ry(rx(point,a),b)
    return add(xyz, (x*math.cos(c)-y*math.sin(c), x*math.sin(c)+y*math.cos(c), z))


def margin(point, triangle):
    """Signed minimum perpendicular distance from a point to a triangle edge."""
    cx = sum(p[0] for p in triangle)/3
    cy = sum(p[1] for p in triangle)/3
    ordered = sorted(triangle, key=lambda p:math.atan2(p[1]-cy,p[0]-cx))
    distances = []
    for a,b in zip(ordered, ordered[1:]+ordered[:1]):
        dx,dy = b[0]-a[0],b[1]-a[1]
        length = math.hypot(dx,dy)
        if length < 1e-8:
            raise ValueError("Degenerate support triangle")
        distances.append((dx*(point[1]-a[1])-dy*(point[0]-a[0]))/length)
    return min(distances)


def mass_properties(root):
    props = {}
    for link in root.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:
            continue
        m = float(inertial.find("mass").get("value"))
        origin = inertial.find("origin")
        xyz = tuple(float(v) for v in origin.get("xyz", "0 0 0").split()) if origin is not None else (0.,0.,0.)
        if m <= 0 or not math.isfinite(m) or len(xyz)!=3 or not all(map(math.isfinite,xyz)):
            raise ValueError("Invalid inertial properties")
        props[link.get("name")] = (m,xyz)
    if set(props) != {"body_link"} | {f"{l}_{k}_link" for l in LEGS for k in ("hip","thigh","shank","foot")}:
        raise ValueError("Unexpected inertial link set")
    return props


def com_body(geometries, masses, q):
    """Mass-weighted COM in body frame, using all 17 inertial link origins."""
    total = 0.
    weighted = [0.,0.,0.]
    def include(name, point):
        nonlocal total
        m,_=masses[name]
        total+=m
        for i,p in enumerate(point):
            weighted[i]+=m*p
    include("body_link",masses["body_link"][1])
    for l,g in geometries.items():
        a,b,c=(q[n] for n in g.names)
        hip=(0.,g.offset,0.)
        knee=add(hip,ry((0.,0.,-g.upper),b))
        foot=add(knee,ry((0.,0.,-g.lower),b+c))
        for kind, origin, angle in (("hip",(0.,0.,0.),0.),("thigh",hip,b),
                                     ("shank",knee,b+c),("foot",foot,b+c)):
            name=f"{l}_{kind}_link"
            include(name,add(g.mount,rx(add(origin,ry(masses[name][1],angle)),a)))
    return tuple(v/total for v in weighted)


@dataclass(frozen=True)
class Stage:
    label: str
    swing: str
    kind: str
    body: tuple
    feet: dict
    points: tuple
    min_support_margin: float | None


def plan_step(geometries,masses,nominal,step_m=STEP_M):
    """World coordinates relative to the nominal standing start, no external support."""
    if not math.isfinite(step_m) or not .030<=step_m<=.060:
        raise ValueError("Stride must be within the verified planning envelope of 30–60 mm")
    body=(0.,0.,BODY_HEIGHT_M)
    feet={l:add(body,g.forward([nominal[n] for n in g.names])) for l,g in geometries.items()}
    q0=tuple(nominal[n] for n in JOINTS)
    stages=[]
    def stage(label,swing,kind,body_next,feet_next,duration):
        nonlocal body,feet,q0
        points=[]
        margins=[]
        old=q0
        n=round(duration/.05)
        for i in range(1,n+1):
            u=smoothstep(i/n)
            b=add(body,tuple(u*x for x in sub(body_next,body)))
            f={l:add(feet[l],tuple(u*x for x in sub(feet_next[l],feet[l]))) for l in LEGS}
            q=tuple(a for l in LEGS for a in geometries[l].inverse(sub(f[l],b)))
            if max(abs(x-y)/.05 for x,y in zip(q,old))>1.2:
                raise ValueError("Quasi-static joint velocity limit exceeded")
            old=q
            if kind in ("lift","place"):
                com=add(b,com_body(geometries,masses,dict(zip(JOINTS,q))))
                margins.append(margin(com,[f[l] for l in LEGS if l!=swing]))
                if margins[-1]<MIN_MARGIN_M:
                    raise ValueError(f"{label}: inadequate planned COM margin {margins[-1]:.4f}")
            points.append((round(i*.05,6),q))
        stages.append(Stage(label,swing,kind,body_next,dict(feet_next),tuple(points),min(margins) if margins else None))
        body,feet,q0=body_next,dict(feet_next),tuple(points[-1][1])
    for l in ORDER:
        supporters=[feet[k] for k in LEGS if k!=l]
        centre=(sum(p[0] for p in supporters)/3,sum(p[1] for p in supporters)/3,BODY_HEIGHT_M)
        stage(f"{l}: transfer weight",l,"shift",centre,feet,3.0)
        target=dict(feet)
        x,y,z=target[l]
        target[l]=(x+step_m/2,y,z+LIFT_M)
        stage(f"{l}: lift",l,"lift",centre,target,1.5)
        target=dict(feet)
        target[l]=(x+step_m,y,z)
        stage(f"{l}: place",l,"place",centre,target,1.5)
    stage("advance body to centre","", "finish",(step_m,0.,BODY_HEIGHT_M),feet,3.)
    return stages

def read_pose_retry(query, parse):
    """Retry one empty transport response; never retry a nonempty invalid pose."""
    raw=query()
    if not raw.strip():
        print("WARNING: empty Gazebo pose response; retrying once.",flush=True)
        raw=query()
    return parse(raw)
