"""Deterministic, bounded crawl rehearsal. Pure Python, no simulator actuation."""
from dataclasses import dataclass
import math

from leg_kinematics import LEGS, JOINTS

ORDER = ("rl", "fl", "rr", "fr")
PERIOD_S = 6.0
DUTY = .80
STROKE_M = .080
LIFT_M = .040
DT_S = .05
CYCLES = 2
TRANSITION_S = 2.0


def smoothstep(u):
    return u**3 * (10 + u * (-15 + 6*u))


def foot_target(leg, elapsed, nominal):
    """One planned swing at a time. Stance is a body-relative rehearsal sweep."""
    offset = ORDER.index(leg) / 4
    phase = (elapsed / PERIOD_S - offset + DUTY) % 1.0
    # Guard the mathematically exact boundary from floating-point round-off.
    if math.isclose(phase, 1.0, abs_tol=1e-12):
        phase = 0.0
    if math.isclose(phase, DUTY, abs_tol=1e-12):
        phase = DUTY
    if phase < DUTY:
        u = phase / DUTY
        x = STROKE_M * (.5 - smoothstep(u))
        lift = 0.
        swing = False
    else:
        u = (phase - DUTY) / (1 - DUTY)
        x = STROKE_M * (-.5 + smoothstep(u))
        # Zero vertical velocity at takeoff/landing; smooth height profile.
        lift = LIFT_M * math.sin(math.pi*u)**2
        swing = True
    return (nominal[0] + x, nominal[1], nominal[2] + lift), swing


@dataclass(frozen=True)
class PlannedPoint:
    time_s: float
    positions: tuple
    feet: dict
    swing: tuple


def plan_crawl(geometries, nominal):
    """Two cycles with ramp-in and nominal return; validate before issuing goals."""
    if set(geometries) != set(LEGS) or set(nominal) != set(JOINTS):
        raise ValueError("Incomplete leg geometry/nominal pose")
    nominal_feet = {leg: g.forward(g.check_angles([nominal[name] for name in g.names]))
                    for leg, g in geometries.items()}
    q_start = tuple(nominal[n] for n in JOINTS)
    plan = [PlannedPoint(0., q_start, nominal_feet, ())]
    count = round(PERIOD_S * CYCLES / DT_S)
    max_residual = 0.
    for i in range(count + 1):
        t = i * DT_S
        feet, swing, q = {}, [], []
        for leg in LEGS:
            target, moving = foot_target(leg, t, nominal_feet[leg])
            g = geometries[leg]
            angles = g.inverse(target)
            max_residual = max(max_residual, math.dist(g.forward(angles), target))
            feet[leg] = target
            q.extend(angles)
            if moving:
                swing.append(leg)
        if len(swing) > 1:
            raise ValueError("Crawl schedule has overlapping planned swings")
        plan.append(PlannedPoint(TRANSITION_S + t, tuple(q), feet, tuple(swing)))
    plan.append(PlannedPoint(2 * TRANSITION_S + PERIOD_S * CYCLES, q_start, nominal_feet, ()))
    velocities = [v for leg in LEGS for v in geometries[leg].velocities]
    max_speed = 0.
    for before, after in zip(plan, plan[1:]):
        dt = after.time_s - before.time_s
        if dt <= 0:
            raise ValueError("Non-increasing trajectory time")
        for q1, q2, vmax in zip(before.positions, after.positions, velocities):
            speed = abs(q2-q1) / dt
            max_speed = max(max_speed, speed)
            if speed > min(1.5, .5*vmax):
                raise ValueError(f"Planned joint speed {speed:.4f} rad/s exceeds rehearsal limit")
    return plan, {"planned_cycles": CYCLES, "planned_points": len(plan),
                  "planned_duration_s": plan[-1].time_s, "max_ik_residual_m": max_residual,
                  "max_planned_joint_speed_rad_s": max_speed}
