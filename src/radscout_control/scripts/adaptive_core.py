"""Bounded attitude trim of an already-validated quasi-static gait.

Trim is changed only during all-foot weight transfers, held during swing,
and smoothly removed on the final all-foot stage. No dynamic trot claim.
"""
from dataclasses import replace
import math

from crawl_gait import smoothstep
from leg_kinematics import JOINTS, LEGS
from quasistatic_step import BODY_HEIGHT_M, MIN_MARGIN_M, com_body, margin, rx, ry, world_point

TRIM_LIMIT=.04
INCREMENT=.020
GAIN=.75
DEADBAND=.002
QUALIFICATION_BIAS=(.035,0.)
MAX_JOINT_SPEED=1.2
DESIGN_SPEED=1.08


def checked_trim(value):
    if len(value)!=2 or not all(map(math.isfinite,value)) or max(map(abs,value))>TRIM_LIMIT+1e-10:
        raise ValueError("Attitude trim outside bounded adaptive envelope")
    return tuple(value)


def feedback_trim(previous,measured):
    """One bounded correction using the latest measured body-frame attitude."""
    previous=checked_trim(previous)
    if len(measured)!=2 or not all(map(math.isfinite,measured)) or max(map(abs,measured))>.16:
        raise ValueError("Measured tilt outside feedback envelope")
    clip=lambda x,b:max(-b,min(b,x))
    return tuple(clip(a-clip(GAIN*b,INCREMENT),TRIM_LIMIT) if abs(b)>DEADBAND else a
                 for a,b in zip(previous,measured))


def trim_joints(g,q,trim):
    """Rotate each planned foot into the trimmed body's coordinate frame."""
    a,b=checked_trim(trim)
    if len(q)!=len(JOINTS) or not all(map(math.isfinite,q)):
        raise ValueError("Invalid base joint sample")
    return tuple(v for i,l in enumerate(LEGS)
                 for v in g[l].inverse(rx(ry(g[l].forward(q[3*i:3*i+3]),-b),-a)))


def adapt_stage(g,m,stage,prior_stage,nominal,previous,target):
    """Revalidate all IK, fixed Cartesian foot paths, COM and joint velocity.

    The source stage's body/foot path is unchanged. Time may stretch to remain
    below the original velocity cap. Swing and placement prohibit trim changes.
    """
    previous=checked_trim(previous);target=checked_trim(target)
    if stage.kind not in ("shift","lift","place","finish") or not stage.points:
        raise ValueError("Invalid adaptive stage")
    if stage.kind in ("lift","place") and previous!=target:
        raise ValueError("Trim changes are prohibited during swing/placement")
    if stage.kind=="finish" and target!=(0.,0.):
        raise ValueError("Finish must restore nominal trim")
    initial_body=prior_stage.body if prior_stage else (0.,0.,BODY_HEIGHT_M)
    initial_yaw=prior_stage.yaw_rad if prior_stage else 0.
    start_q=prior_stage.points[-1][1] if prior_stage else tuple(nominal[n] for n in JOINTS)
    old=trim_joints(g,start_q,previous);old_time=0.
    points=[];margins=[];peak=0.
    supporters=[l for l in LEGS if l!=stage.swing] if stage.kind in ("lift","place") else list(LEGS)
    max_limits=[min(MAX_JOINT_SPEED,v) for l in LEGS for v in g[l].velocities]
    stretch=1.
    for i,(t,raw) in enumerate(stage.points,1):
        u=smoothstep(i/len(stage.points))
        trim=tuple(a+u*(b-a) for a,b in zip(previous,target))
        q=trim_joints(g,raw,trim)
        body=tuple(a+u*(b-a) for a,b in zip(initial_body,stage.body))
        yaw=initial_yaw+u*(stage.yaw_rad-initial_yaw)
        original={l:world_point(g[l].forward(raw[3*j:3*j+3]),body,(0.,0.,yaw)) for j,l in enumerate(LEGS)}
        feet={l:world_point(g[l].forward(q[3*j:3*j+3]),body,(*trim,yaw)) for j,l in enumerate(LEGS)}
        if max(math.dist(original[l],feet[l]) for l in LEGS)>1e-8:
            raise ValueError("Adaptive transform altered Cartesian foot path")
        com=world_point(com_body(g,m,dict(zip(JOINTS,q))),body,(*trim,yaw))
        signed=margin(com,[feet[l] for l in supporters])
        if signed<MIN_MARGIN_M:
            raise ValueError(f"{stage.label}: adaptive COM margin {signed:.4f} m below bound")
        margins.append(signed)
        dt=t-old_time
        if dt<=0:raise ValueError("Nonadvancing base stage")
        rates=[abs(a-b)/dt for a,b in zip(q,old)]
        peak=max(peak,max(rates))
        stretch=max(stretch,max(v/min(DESIGN_SPEED,lim) for v,lim in zip(rates,max_limits)))
        points.append((t,q));old=q;old_time=t
    # Small rounding headroom; do not accelerate existing gait.
    if stretch>1.:stretch*=1.001
    points=tuple((round(t*stretch,6),q) for t,q in points)
    old=trim_joints(g,start_q,previous);old_time=0.;actual_peak=0.
    for t,q in points:
        rates=[abs(a-b)/(t-old_time) for a,b in zip(q,old)]
        if any(v>lim for v,lim in zip(rates,max_limits)):
            raise ValueError("Adaptive stage exceeds joint velocity limit")
        actual_peak=max(actual_peak,max(rates));old=q;old_time=t
    return replace(stage,points=points,min_support_margin=min(margins)),{
        "trim_start_rad":previous,"trim_target_rad":target,"planned_min_support_margin_m":min(margins),
        "planned_peak_joint_rad_s":actual_peak,"time_stretch":stretch,"planned_stage_s":points[-1][0]}


def qualification_metrics(stages):
    """Require an actual measured bias and measured attenuation during walking."""
    shifts=[r for r in stages if r.get("kind")=="shift"]
    if len(shifts)!=4 or shifts[0].get("feedback_mode")!="qualification_bias":
        raise RuntimeError("Missing qualification bias evidence")
    if any(s.get("feedback_mode")!="feedback" for s in shifts[1:]):
        raise RuntimeError("Missing feedback recovery stages")
    initial=shifts[0]["imu_after_rad"]
    final=shifts[2]["imu_after_rad"]
    before=math.hypot(*initial);after=math.hypot(*final)
    if initial[0]<.022 or before>.08 or after>.018 or after>.55*before:
        raise RuntimeError(f"Measured adaptive recovery failed: initial {before:.4f}, recovered {after:.4f} rad")
    return {"initial_roll_pitch_rad":initial,"recovered_roll_pitch_rad":final,
            "initial_tilt_rad":before,"recovered_tilt_rad":after,"reduction_percent":100*(1-after/before),
            "bias_type":"commanded posture offset, not external-force disturbance"}
