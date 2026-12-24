"""Validate expanded URDF, joint limits and mirrored nominal quadruped geometry."""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

CORNERS = {"fl": (1, 1), "fr": (1, -1), "rl": (-1, 1), "rr": (-1, -1)}
JOINT_SPECS = {
    "hip_roll": ("body_link", "hip_link", [1., 0., 0.], -0.55, 0.55),
    "hip_pitch": ("hip_link", "thigh_link", [0., 1., 0.], -1.00, 1.20),
    "knee": ("thigh_link", "shank_link", [0., 1., 0.], -2.20, -0.05),
}
ROOT = Path(__file__).resolve().parents[1]


def vector(text):
    values = [float(value) for value in text.split()]
    assert all(math.isfinite(value) for value in values), text
    return values


def close_vector(left, right):
    return len(left) == len(right) and all(
        math.isclose(x, y, rel_tol=1e-9, abs_tol=1e-9) for x, y in zip(left, right)
    )


def check_inertial(link):
    inertial = link.find("inertial")
    assert inertial is not None, f"Missing inertial on {link.get('name')}"
    mass = float(inertial.find("mass").get("value"))
    assert math.isfinite(mass) and mass > 0
    inertia = inertial.find("inertia")
    visual = link.find("visual/geometry")
    collision = link.find("collision/geometry")
    assert len(visual) == len(collision) == 1
    assert visual[0].tag == collision[0].tag
    # Validate origins as well as matching dimensions (all primitives use their COM).
    def origin_xyz(element):
        origin = element.find("origin")
        return vector(origin.get("xyz", "0 0 0")) if origin is not None else [0., 0., 0.]
    assert close_vector(origin_xyz(link.find("visual")), origin_xyz(link.find("collision")))
    assert close_vector(origin_xyz(link.find("visual")), origin_xyz(inertial))
    if visual[0].tag == "box":
        x, y, z = vector(visual[0].get("size"))
        assert close_vector([x, y, z], vector(collision[0].get("size")))
        assert all(v > 0 for v in (x, y, z))
        expected = (mass * (y*y + z*z) / 12, mass * (x*x + z*z) / 12,
                    mass * (x*x + y*y) / 12)
    elif visual[0].tag == "sphere":
        radius = float(visual[0].get("radius"))
        assert radius == float(collision[0].get("radius"))
        assert math.isfinite(radius) and radius > 0
        expected = (2 * mass * radius**2 / 5,) * 3
    else:
        raise AssertionError("Unexpected geometry")
    for axis, reference in zip(("ixx", "iyy", "izz"), expected):
        actual = float(inertia.get(axis))
        assert math.isfinite(actual) and actual > 0
        assert math.isclose(actual, reference, rel_tol=1e-9)
    assert all(float(inertia.get(axis)) == 0 for axis in ("ixy", "ixz", "iyz"))
    return mass


def nominal_foot(prefix, joints, positions):
    """Analytic FK for this exact joint tree; no dynamic or contact calculation."""
    def xyz(suffix):
        return vector(joints[f"{prefix}_{suffix}"].find("origin").get("xyz"))

    mount = xyz("hip_roll_joint")
    lateral_offset = xyz("hip_pitch_joint")[1]
    upper = -xyz("knee_joint")[2]
    lower = -xyz("foot_fixed_joint")[2]
    r = positions[f"{prefix}_hip_roll_joint"]
    p = positions[f"{prefix}_hip_pitch_joint"]
    k = positions[f"{prefix}_knee_joint"]
    local_x = -upper * math.sin(p) - lower * math.sin(p + k)
    local_z = -upper * math.cos(p) - lower * math.cos(p + k)
    return (
        mount[0] + local_x,
        mount[1] + lateral_offset * math.cos(r) - local_z * math.sin(r),
        mount[2] + lateral_offset * math.sin(r) + local_z * math.cos(r),
    )


def validate(path: Path, pose_path: Path) -> None:
    robot = ET.parse(path).getroot()
    assert robot.tag == "robot" and robot.get("name") == "radscout"
    links = {link.get("name"): link for link in robot.findall("link")}
    expected_links = {"base_link", "body_link"} | {
        f"{prefix}_{suffix}" for prefix in CORNERS
        for suffix in ("hip_link", "thigh_link", "shank_link", "foot_link")
    }
    assert len(links) == len(robot.findall("link")) == 18
    assert set(links) == expected_links

    joints = {joint.get("name"): joint for joint in robot.findall("joint")}
    expected_moving = {f"{prefix}_{name}_joint" for prefix in CORNERS for name in JOINT_SPECS}
    expected_fixed = {"body_fixed_joint"} | {f"{prefix}_foot_fixed_joint" for prefix in CORNERS}
    assert len(joints) == len(robot.findall("joint")) == 17
    assert set(joints) == expected_moving | expected_fixed

    pose = json.loads(pose_path.read_text(encoding="utf-8"))
    assert pose["units"] == "rad"
    positions = pose["joint_positions"]
    assert set(positions) == expected_moving
    for prefix, (front, side) in CORNERS.items():
        for key, (parent_suffix, child_suffix, axis, low, high) in JOINT_SPECS.items():
            name = f"{prefix}_{key}_joint"
            joint = joints[name]
            parent = "body_link" if parent_suffix == "body_link" else f"{prefix}_{parent_suffix}"
            assert joint.get("type") == "revolute"
            assert joint.find("parent").get("link") == parent
            assert joint.find("child").get("link") == f"{prefix}_{child_suffix}"
            assert close_vector(vector(joint.find("axis").get("xyz")), axis)
            limit = joint.find("limit")
            assert math.isfinite(positions[name]) and low < positions[name] < high
            assert float(limit.get("lower")) == low and float(limit.get("upper")) == high
            assert all(math.isfinite(float(limit.get(key))) and float(limit.get(key)) > 0
                       for key in ("effort", "velocity"))
        foot_joint = joints[f"{prefix}_foot_fixed_joint"]
        assert foot_joint.get("type") == "fixed"
        assert foot_joint.find("parent").get("link") == f"{prefix}_shank_link"
        assert foot_joint.find("child").get("link") == f"{prefix}_foot_link"

        def origin(suffix):
            return vector(joints[f"{prefix}_{suffix}"].find("origin").get("xyz"))

        assert close_vector(origin("hip_roll_joint"), [front * 0.17, side * 0.125, 0.])
        assert close_vector(origin("hip_pitch_joint"), [0., side * 0.06, 0.])
        assert close_vector(origin("knee_joint"), [0., 0., -0.20])
        assert close_vector(origin("foot_fixed_joint"), [0., 0., -0.20])
        pitch = positions[f"{prefix}_hip_pitch_joint"]
        knee = positions[f"{prefix}_knee_joint"]
        assert pitch > 0 and knee < 0
        assert -0.20 * math.sin(pitch) < -0.10  # knee behind the hip in +X convention

    body_joint = joints["body_fixed_joint"]
    assert body_joint.get("type") == "fixed"
    assert body_joint.find("parent").get("link") == "base_link"
    assert body_joint.find("child").get("link") == "body_link"
    assert links["base_link"].find("inertial") is None
    total_mass = sum(check_inertial(link) for name, link in links.items() if name != "base_link")
    assert math.isclose(total_mass, 10.44, rel_tol=1e-9)
    assert robot.find("ros2_control") is None and not robot.findall("gazebo")

    feet = {prefix: nominal_foot(prefix, joints, positions) for prefix in CORNERS}
    x, y, z = feet["fl"]
    assert close_vector(feet["fr"], [x, -y, z])
    assert close_vector(feet["rl"], [-x, y, z])
    assert close_vector(feet["rr"], [-x, -y, z])
    assert x > 0 and y > 0 and z < 0
    # The nominal feet form a rectangle in this artificial pose.
    radius = float(links["fl_foot_link"].find("collision/geometry/sphere").get("radius"))
    print("PASS: 18 links, 12 revolute and 5 fixed joints; axes, limits and analytic inertias.")
    print(f"PASS: mirrored nominal foot geometry; mass {total_mass:.2f} kg; nominal base-to-foot-bottom {abs(z-radius):.3f} m.")
    print("PASS: all four knees project rearward; +X front mounts unchanged.")
    print("Kinematics only: no contact, balance, collision-free motion or actuator feasibility claim.")


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3):
        raise SystemExit("Usage: python3 tests/validate_expanded_description.py <expanded.urdf> [nominal_pose.json]")
    pose_path = Path(sys.argv[2]) if len(sys.argv) == 3 else ROOT / "src/radscout_description/config/nominal_pose.json"
    validate(Path(sys.argv[1]), pose_path)
