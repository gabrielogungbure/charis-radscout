"""Allowlisted first multi-waypoint route; all distances in simulation metres.

The supervisor proposes an immutable destination for the next segment. The
driver acknowledges only fresh, exclusive requests for its next endpoint ID.
There is no general velocity/goal command or automatic retry on a fault.
"""
import json

ROUTE_POINTS=((.125,0.),(.250,0.))
TARGET_TOPIC="/radscout/dynamic/route_target"
TARGET_LEASE=.8
HOME="home"

def target_name(goal,home,returning):
    if returning and tuple(goal)==tuple(home):return HOME
    for i,p in enumerate(ROUTE_POINTS):
        if tuple(goal)==p:return f"wp{i+1}"
    return None

def target_goal(token,home):
    if token==HOME:return tuple(home)
    if token in ("wp1","wp2"):return ROUTE_POINTS[int(token[-1])-1]
    raise ValueError("Unknown survey waypoint")

def decode_target(payload):
    try:d=json.loads(payload)
    except (TypeError,ValueError):return None
    if (not isinstance(d,dict) or set(d)!={"target","segment"} or
        type(d["segment"]) is not int or d["segment"]<1 or
        d["target"] not in (HOME,"wp1","wp2")):return None
    return (d["target"],d["segment"])

def wire_target(target):
    return json.dumps({"target":target[0],"segment":target[1]}) if target else "{}"

def acknowledged(packet,now,next_segment,publishers):
    if packet is None or publishers!=1:return None
    target,stamp=packet
    return target if (target and target[1]==next_segment and 0<=now-stamp<=TARGET_LEASE) else None
