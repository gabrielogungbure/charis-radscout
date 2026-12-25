"""Immutable, bounded simulation walking profiles (metres)."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WalkProfile:
    name: str
    stride_m: float
    target_m: float
    cycles: int
    radius_m: float
    min_cycle_m: float
    max_cycle_m: float
    min_full_m: float
    max_full_m: float
    min_foot_m: float
    min_stage_foot_m: float
    motion: str = "forward"
    turn_rad: float = 0.

    @property
    def turning(self):
        return self.motion in ("left","right")

    @property
    def direction(self):
        return -1 if self.motion in ("reverse","right","reverse_left","reverse_right") else 1

    @property
    def curving(self):
        return self.stride_m > 0. and self.turn_rad != 0.

    @property
    def yaw_limit(self):
        return .85 if self.turning else .22

    @property
    def heading_target_deg(self):
        return math.degrees(self.turn_rad*self.cycles)


PROFILES = {
    "short": WalkProfile("short", .030, .25, 8, .42, .015, .065, .225, .32, .010, .010),
    "wide": WalkProfile("wide", .060, .50, 8, .70, .045, .085, .45, .56, .035, .025),
    "long": WalkProfile("long", .080, 1.00, 12, 1.34, .060, .105, 1.00, 1.13, .050, .040),
    "reverse": WalkProfile("reverse", .060, .25, 4, .43, .040, .085, .215, .30, .030, .020, "reverse"),
    "left": WalkProfile("left", 0., 0., 3, .30, 0., 0., 0., 0., .014, .012, "left", math.radians(10)),
    "right": WalkProfile("right", 0., 0., 3, .30, 0., 0., 0., 0., .014, .012, "right", -math.radians(10)),

}


def get_profile(name):
    try:
        return PROFILES[name]
    except KeyError as exc:
        raise ValueError(f"Unknown walking profile: {name}") from exc


# Only the open-arena teleoperator accepts arcs. Distance-course tools keep
# their established straight/reverse/in-place profiles and acceptance rules.
ARC_PROFILES = {
    motion: WalkProfile(motion, .045, 0., 1, .30, .025, .075, 0., 0., .014, .012,
                        motion, math.radians(7 if motion.endswith("_left") else -7))
    for motion in ("forward_left", "forward_right", "reverse_left", "reverse_right")
}


def get_teleop_profile(name):
    return ARC_PROFILES[name] if name in ARC_PROFILES else get_profile(name)
