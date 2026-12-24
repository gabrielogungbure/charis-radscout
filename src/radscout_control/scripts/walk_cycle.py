"""Acceptance rules for bounded repeated quasi-static walking experiments."""
import math
from leg_kinematics import JOINTS, LEGS

WALK_CYCLES=3
MIN_WALK_ADVANCE_M=.060
MAX_WALK_ADVANCE_M=.160
MAX_LATERAL_M=.035


def cycle_metrics(start_xyz,start_feet,final_xyz,final_rpy,final_feet,final_joints,nominal, min_advance=.015, max_advance=.065, min_foot_advance=.010,direction=1):
    advance=direction*(final_xyz[0]-start_xyz[0])
    lateral=abs(final_xyz[1]-start_xyz[1])
    foot_advances={l:direction*(final_feet[l][0]-start_feet[l][0]) for l in LEGS}
    endpoint=max(abs(final_joints[n]-nominal[n]) for n in JOINTS)
    values=[advance,lateral,endpoint,*foot_advances.values(),*final_rpy,*final_xyz]
    if (not all(map(math.isfinite,values)) or not min_advance<=advance<=max_advance or lateral>MAX_LATERAL_M
            or min(foot_advances.values())<min_foot_advance or endpoint>.08 or max(map(abs,final_rpy))>.12):
        raise RuntimeError(f"Final cycle pose/displacement outside bounds: advance={advance:.4f}, "
                           f"lateral={lateral:.4f}, feet={foot_advances}, error={endpoint:.4f}, rpy={final_rpy}")
    return {"body_advance_m":advance,"lateral_drift_m":lateral,
            "estimated_foot_advances_m":foot_advances,"nominal_return_error_rad":endpoint}


def validate_walk(cycles,records,start_xyz,final_xyz):
    """Require complete ordered cycles and cumulative body translation, not only action success."""
    if cycles not in (1,WALK_CYCLES) or len(records)!=cycles:
        raise RuntimeError("Missing complete gait cycles")
    if any(r.get("cycle")!=i or r.get("stages_completed")!=13 or r.get("lifts_completed")!=4
           or r.get("placements_completed")!=4 for i,r in enumerate(records,1)):
        raise RuntimeError("Incomplete or out-of-order cycle evidence")
    advance=final_xyz[0]-start_xyz[0]
    lateral=abs(final_xyz[1]-start_xyz[1])
    if cycles==WALK_CYCLES and (not MIN_WALK_ADVANCE_M<=advance<=MAX_WALK_ADVANCE_M or lateral>MAX_LATERAL_M):
        raise RuntimeError(f"Cumulative walk outside bounds: {advance:.4f} m forward, {lateral:.4f} m lateral")
    if not all(map(math.isfinite,(advance,lateral))):
        raise RuntimeError("Nonfinite cumulative motion")
    return advance,lateral


def angle_delta(current,previous):
    return math.atan2(math.sin(current-previous),math.cos(current-previous))


def rotation_advance(previous_xyz,current_xyz,previous_yaw,current_yaw,direction):
    advance=direction*angle_delta(current_yaw,previous_yaw)
    drift=math.dist(previous_xyz[:2],current_xyz[:2])
    if (not all(map(math.isfinite,(*previous_xyz,*current_xyz,previous_yaw,current_yaw)))
            or not math.radians(5)<=advance<=math.radians(15) or drift>.045):
        raise RuntimeError(f"Turn outside cycle bounds: heading={math.degrees(advance):.2f} deg, centre shift={drift:.4f} m")
    return advance


def placement_projection(start,actual,target):
    # Estimated foot placement along the intended horizontal displacement.
    dx,dy=target[0]-start[0],target[1]-start[1]
    length=math.hypot(dx,dy)
    if length<=1e-9:
        raise ValueError("Degenerate planned foot placement")
    return ((actual[0]-start[0])*dx+(actual[1]-start[1])*dy)/length


def turn_cycle_metrics(start_xyz,start_yaw,start_feet,final_xyz,final_rpy,final_feet,final_joints,nominal,turn_rad,min_foot):
    direction=1 if turn_rad>0 else -1
    advance=rotation_advance(start_xyz,final_xyz,start_yaw,final_rpy[2],direction)
    endpoint=max(abs(final_joints[n]-nominal[n]) for n in JOINTS)
    c,s=math.cos(turn_rad),math.sin(turn_rad)
    targets={}
    for l,p in start_feet.items():
        x,y=p[0]-start_xyz[0],p[1]-start_xyz[1]
        targets[l]=(start_xyz[0]+c*x-s*y,start_xyz[1]+s*x+c*y,p[2])
    feet={l:placement_projection(start_feet[l],final_feet[l],targets[l]) for l in LEGS}
    if (not all(map(math.isfinite,(endpoint,*feet.values(),*final_rpy))) or min(feet.values())<min_foot
            or endpoint>.08 or max(map(abs,final_rpy[:2]))>.12):
        raise RuntimeError(f"Turn cycle failed foot/stance check: {feet}, error={endpoint}, rpy={final_rpy}")
    return {"body_turn_rad":advance,"centre_drift_m":math.dist(start_xyz[:2],final_xyz[:2]),
            "estimated_foot_advances_m":feet,"nominal_return_error_rad":endpoint}


def validate_turn_course(start_xyz,final_xyz,start_yaw,final_yaw,direction,complete):
    advance=direction*angle_delta(final_yaw,start_yaw)
    drift=math.dist(start_xyz[:2],final_xyz[:2])
    if (not all(map(math.isfinite,(advance,drift))) or drift>.065 or advance<0
            or (complete and not math.radians(24)<=advance<=math.radians(40))):
        raise RuntimeError(f"Turn course outside bounds: heading={math.degrees(advance):.2f} deg, offset={drift:.4f} m")
    return advance,drift


def check_world_heading(native_yaw,before_yaw,after_yaw,tolerance=.025):
    if not all(map(math.isfinite,(native_yaw,before_yaw,after_yaw))):
        raise RuntimeError("Invalid native/streamed heading")
    if (abs(angle_delta(after_yaw,before_yaw))>tolerance
            or max(abs(angle_delta(native_yaw,before_yaw)),abs(angle_delta(native_yaw,after_yaw)))>tolerance):
        raise RuntimeError(f"Native Gazebo heading disagrees with stationary stream: {native_yaw}, {before_yaw}, {after_yaw}")
