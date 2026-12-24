"""Immutable, bounded simulation walking profiles (metres)."""
from dataclasses import dataclass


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


PROFILES = {
    "short": WalkProfile("short", .030, .25, 8, .42, .015, .065, .225, .32, .010, .010),
    "wide": WalkProfile("wide", .060, .50, 8, .70, .045, .085, .45, .56, .035, .025),
    "long": WalkProfile("long", .080, 1.00, 12, 1.34, .060, .105, 1.00, 1.13, .050, .040),
}


def get_profile(name):
    try:
        return PROFILES[name]
    except KeyError as exc:
        raise ValueError(f"Unknown walking profile: {name}") from exc
