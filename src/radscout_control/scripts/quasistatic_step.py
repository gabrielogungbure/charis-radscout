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
    yaw_rad: float = 0.


def arc_endpoint(step_m, turn_rad):
    """Body displacement for a signed arc length and signed yaw in start frame."""
    if turn_rad == 0.:
        return step_m, 0.
    return (step_m * math.sin(turn_rad) / turn_rad,
            step_m * (1. - math.cos(turn_rad)) / turn_rad)


COMPACT_GEOMETRIC_MARGIN_M = .065


def compact_support_target(supporters, desired, interior_margin=COMPACT_GEOMETRIC_MARGIN_M):
    """Move toward the support centroid only as far as the inward margin needs."""
    centre=(sum(p[0] for p in supporters)/3,
            sum(p[1] for p in supporters)/3,BODY_HEIGHT_M)
    if margin(centre,supporters)<interior_margin:
        raise ValueError("Compact support centroid cannot satisfy geometric margin")
    if margin(desired,supporters)>=interior_margin:
        return desired
    lo,hi=0.,1.
    for _ in range(40):
        u=(lo+hi)/2
        candidate=add(desired,tuple(u*x for x in sub(centre,desired)))
        if margin(candidate,supporters)>=interior_margin:
            hi=u
        else:
            lo=u
    return add(desired,tuple(hi*x for x in sub(centre,desired)))


def plan_step(geometries,masses,nominal,step_m=STEP_M,turn_rad=0.,compact=False):
    """World coordinates relative to the nominal standing start, no external support."""
    if not all(map(math.isfinite,(step_m,turn_rad))) or not (
            (turn_rad==0. and .030<=abs(step_m)<=.080)
            or (step_m==0. and math.radians(5)<=abs(turn_rad)<=math.radians(10))
            or (.035<=abs(step_m)<=.050 and math.radians(5)<=abs(turn_rad)<=math.radians(8))):
        raise ValueError("Bounded gait requires 30–80 mm straight, 5–10 degree in-place turn, or 35–50 mm and 5–8 degree arc")
    yaw=0.
    body=(0.,0.,BODY_HEIGHT_M)
    feet={l:add(body,g.forward([nominal[n] for n in g.names])) for l,g in geometries.items()}
    curving = step_m != 0. and turn_rad != 0.
    dx,dy=arc_endpoint(step_m,turn_rad)
    final_feet={l:world_point(p,(dx,dy,0.),(0.,0.,turn_rad)) for l,p in feet.items()}
    q0=tuple(nominal[n] for n in JOINTS)
    stages=[]
    def stage(label,swing,kind,body_next,feet_next,duration,yaw_next=0.):
        nonlocal body,feet,q0,yaw
        points=[]
        margins=[]
        old=q0
        n=round(duration/.05)
        for i in range(1,n+1):
            u=smoothstep(i/n)
            b=add(body,tuple(u*x for x in sub(body_next,body)))
            f={l:add(feet[l],tuple(u*x for x in sub(feet_next[l],feet[l]))) for l in LEGS}
            angle=yaw+u*(yaw_next-yaw)
            if turn_rad:
                q=tuple(a for l in LEGS for a in geometries[l].inverse(world_point(sub(f[l],b),(0.,0.,0.),(0.,0.,-angle))))
            else:
                q=tuple(a for l in LEGS for a in geometries[l].inverse(sub(f[l],b)))
            if max(abs(x-y)/.05 for x,y in zip(q,old))>1.2:
                raise ValueError("Quasi-static joint velocity limit exceeded")
            old=q
            if kind in ("lift","place"):
                com_local=com_body(geometries,masses,dict(zip(JOINTS,q)))
                com=world_point(com_local,b,(0.,0.,angle)) if turn_rad else add(b,com_local)
                margins.append(margin(com,[f[l] for l in LEGS if l!=swing]))
                if margins[-1]<MIN_MARGIN_M:
                    raise ValueError(f"{label}: inadequate planned COM margin {margins[-1]:.4f}")
            points.append((round(i*.05,6),q))
        stages.append(Stage(label,swing,kind,body_next,dict(feet_next),tuple(points),min(margins) if margins else None,yaw_next))
        body,feet,q0,yaw=body_next,dict(feet_next),tuple(points[-1][1]),yaw_next
    for index,l in enumerate(ORDER):
        supporters=[feet[k] for k in LEGS if k!=l]
        centre=(sum(p[0] for p in supporters)/3,sum(p[1] for p in supporters)/3,BODY_HEIGHT_M)
        if compact:
            # Advance the desired body reference a little each weight transfer.
            desired=(dx*(index+1)/5.,dy*(index+1)/5.,BODY_HEIGHT_M)
            centre=compact_support_target(supporters,desired)
        # For an arc, distribute yaw across weight transfers while all four
        # feet are on the ground, and finish the remaining rotation at centre.
        # Straight and in-place plans retain their original motion exactly.
        stage_yaw=turn_rad*(index+1)/5. if curving else 0.
        stage(f"{l}: transfer weight",l,"shift",centre,feet,3.0,yaw_next=stage_yaw)
        target=dict(feet)
        x,y,z=target[l]
        fx,fy,fz=final_feet[l]
        target[l]=((x+fx)/2,(y+fy)/2,z+LIFT_M) if turn_rad else (x+step_m/2,y,z+LIFT_M)
        stage(f"{l}: lift",l,"lift",centre,target,1.5,yaw_next=stage_yaw)
        target=dict(feet)
        target[l]=(fx,fy,fz) if turn_rad else (x+step_m,y,z)
        stage(f"{l}: place",l,"place",centre,target,1.5,yaw_next=stage_yaw)
    stage("complete curved body motion" if curving else ("advance body to centre" if not turn_rad else "rotate body to new heading"),"", "finish",(dx,dy,BODY_HEIGHT_M),feet,3.,yaw_next=turn_rad)
    return stages

def read_pose_retry(query, parse):
    """Retry one empty transport response; never retry a nonempty invalid pose."""
    raw=query()
    if not raw.strip():
        print("WARNING: empty Gazebo pose response; retrying once.",flush=True)
        raw=query()
    return parse(raw)
