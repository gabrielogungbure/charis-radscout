"""Acceptance rules for bounded repeated quasi-static walking experiments."""
import math
from leg_kinematics import JOINTS, LEGS

WALK_CYCLES=3
MIN_WALK_ADVANCE_M=.060
MAX_WALK_ADVANCE_M=.160
MAX_LATERAL_M=.035


def cycle_metrics(start_xyz,start_feet,final_xyz,final_rpy,final_feet,final_joints,nominal, min_advance=.015, max_advance=.065, min_foot_advance=.010):
    advance=final_xyz[0]-start_xyz[0]
    lateral=abs(final_xyz[1]-start_xyz[1])
    foot_advances={l:final_feet[l][0]-start_feet[l][0] for l in LEGS}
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
