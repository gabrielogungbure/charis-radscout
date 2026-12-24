"""Analytical FK/IK for the RadScout roll-pitch-knee leg.

Coordinates are body_link axes in metres: +X forwards, +Y left, +Z up.
No ROS dependency. Geometry and limits are read from the expanded URDF.
"""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

LEGS = ("fl", "fr", "rl", "rr")
AXES = ("hip_roll", "hip_pitch", "knee")
JOINTS = tuple(f"{leg}_{axis}_joint" for leg in LEGS for axis in AXES)


def vector(text, count=3):
    values = tuple(float(v) for v in text.split())
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError(f"Invalid vector: {text}")
    return values


@dataclass(frozen=True)
class LegGeometry:
    name: str
    mount: tuple
    offset: float
    upper: float
    lower: float
    limits: tuple
    velocities: tuple

    @property
    def names(self):
        return tuple(f"{self.name}_{axis}_joint" for axis in AXES)

    @property
    def knee_sign(self):
        lo, hi = self.limits[2]
        if 0 < lo < hi < math.pi:
            return 1
        if -math.pi < lo < hi < 0:
            return -1
        raise ValueError(f"{self.name}: knee limits must select one nonsingular branch")

    def knee_centre(self, q):
        """Knee joint centre in the body frame."""
        roll, pitch, _ = q
        x = -self.upper * math.sin(pitch)
        b = self.upper * math.cos(pitch)
        y = self.offset * math.cos(roll) + b * math.sin(roll)
        z = self.offset * math.sin(roll) - b * math.cos(roll)
        return tuple(m + v for m, v in zip(self.mount, (x, y, z)))

    def check_angles(self, q, tolerance=0.0):
        if len(q) != 3 or not all(map(math.isfinite, q)):
            raise ValueError(f"{self.name}: invalid joint angles")
        for name, angle, (lo, hi) in zip(self.names, q, self.limits):
            if not lo - tolerance <= angle <= hi + tolerance:
                raise ValueError(f"{name}: {angle:.5f} outside [{lo},{hi}]")
        return tuple(q)

    def forward(self, q):
        """Foot sphere centre in the body frame (not ground contact point)."""
        roll, pitch, knee = q
        x = -self.upper * math.sin(pitch) - self.lower * math.sin(pitch + knee)
        b = self.upper * math.cos(pitch) + self.lower * math.cos(pitch + knee)
        y = self.offset * math.cos(roll) + b * math.sin(roll)
        z = self.offset * math.sin(roll) - b * math.cos(roll)
        return tuple(m + v for m, v in zip(self.mount, (x, y, z)))

    def inverse(self, target):
        """Solve the below-hip branch selected by URDF knee limits. Never clip limits."""
        if len(target) != 3 or not all(map(math.isfinite, target)):
            raise ValueError(f"{self.name}: invalid target")
        x, y, z = (value - mount for value, mount in zip(target, self.mount))
        if z >= 0:
            raise ValueError(f"{self.name}: target must be below hip")
        b2 = y*y + z*z - self.offset*self.offset
        if b2 <= 1e-10:
            raise ValueError(f"{self.name}: lateral singularity/unreachable target")
        b = math.sqrt(b2)
        c = (x*x + b*b - self.upper*self.upper - self.lower*self.lower) / (2*self.upper*self.lower)
        if c < -1.0 - 1e-12 or c > 1.0 + 1e-12:
            raise ValueError(f"{self.name}: unreachable sagittal target")
        knee = self.knee_sign * math.acos(min(1., max(-1., c)))  # round-off only; no workspace clipping
        pitch = math.atan2(-x, b) - math.atan2(self.lower*math.sin(knee),
                                                self.upper + self.lower*math.cos(knee))
        roll = math.atan2(y, -z) - math.atan2(self.offset, b)
        q = self.check_angles((roll, pitch, knee))
        residual = math.dist(self.forward(q), target)
        if residual > 1e-8:
            raise ValueError(f"{self.name}: IK residual {residual:.8g} m")
        return q


def load_geometries(root):
    if root.tag != "robot" or root.get("name") != "radscout":
        raise ValueError("Not the accepted RadScout robot")
    joints = {j.get("name"): j for j in root.findall("joint")}

    def checked_joint(name, kind, parent, child, axis=None):
        j = joints.get(name)
        if j is None or j.get("type") != kind:
            raise ValueError(f"Unexpected joint {name}")
        if j.find("parent").get("link") != parent or j.find("child").get("link") != child:
            raise ValueError(f"Unexpected joint linkage {name}")
        origin = j.find("origin")
        xyz = vector(origin.get("xyz", "0 0 0"))
        if vector(origin.get("rpy", "0 0 0")) != (0., 0., 0.):
            raise ValueError(f"Unsupported origin orientation {name}")
        if axis is not None and vector(j.find("axis").get("xyz")) != axis:
            raise ValueError(f"Unsupported axis {name}")
        return j, xyz

    # This solver explicitly assumes the coincident body/base frame.
    _, body_origin = checked_joint("body_fixed_joint", "fixed", "base_link", "body_link")
    if body_origin != (0., 0., 0.):
        raise ValueError("Unsupported noncoincident base/body frames")
    if {j.get("name") for j in joints.values() if j.get("type") == "revolute"} != set(JOINTS):
        raise ValueError("Unexpected revolute joint set")
    geometries = {}
    for leg in LEGS:
        roll, mount = checked_joint(f"{leg}_hip_roll_joint", "revolute", "body_link",
                                    f"{leg}_hip_link", (1., 0., 0.))
        pitch, offset = checked_joint(f"{leg}_hip_pitch_joint", "revolute", f"{leg}_hip_link",
                                       f"{leg}_thigh_link", (0., 1., 0.))
        knee, upper = checked_joint(f"{leg}_knee_joint", "revolute", f"{leg}_thigh_link",
                                      f"{leg}_shank_link", (0., 1., 0.))
        _, lower = checked_joint(f"{leg}_foot_fixed_joint", "fixed", f"{leg}_shank_link", f"{leg}_foot_link")
        side = 1 if leg in ("fl", "rl") else -1
        if (offset[0] != 0 or offset[2] != 0 or side * offset[1] <= 0 or
                upper[:2] != (0., 0.) or lower[:2] != (0., 0.) or upper[2] >= 0 or lower[2] >= 0):
            raise ValueError(f"{leg}: unsupported leg geometry")
        bounds, velocities = [], []
        for j in (roll, pitch, knee):
            limit = j.find("limit")
            lo, hi, vel = (float(limit.get(k)) for k in ("lower", "upper", "velocity"))
            if not all(map(math.isfinite, (lo, hi, vel))) or lo >= hi or vel <= 0:
                raise ValueError("Invalid URDF limits")
            bounds.append((lo, hi))
            velocities.append(vel)
        geometry = LegGeometry(leg, mount, offset[1], -upper[2], -lower[2],
                               tuple(bounds), tuple(velocities))
        # Fail closed on a model permitting both branches or a singular knee.
        _ = geometry.knee_sign
        geometries[leg] = geometry
    return geometries


def parse_urdf(urdf_text):
    return load_geometries(ET.fromstring(urdf_text))
