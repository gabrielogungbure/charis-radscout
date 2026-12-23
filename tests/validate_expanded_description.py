"""Validate expanded URDF at the one-articulated-leg checkpoint."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

EXPECTED_MOVING = {
    "fl_hip_roll_joint": ("body_link", "fl_hip_link", [1., 0., 0.], -0.55, 0.55, 0.12),
    "fl_hip_pitch_joint": ("fl_hip_link", "fl_thigh_link", [0., 1., 0.], -1.20, 1.00, -0.55),
    "fl_knee_joint": ("fl_thigh_link", "fl_shank_link", [0., 1., 0.], 0.05, 2.20, 1.10),
}
EXPECTED_FIXED = {
    "body_fixed_joint": ("base_link", "body_link"),
    "fl_foot_fixed_joint": ("fl_shank_link", "fl_foot_link"),
}


def vector(text):
    return [float(value) for value in text.split()]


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
    if visual[0].tag == "box":
        x, y, z = vector(visual[0].get("size"))
        assert [x, y, z] == vector(collision[0].get("size"))
        assert all(math.isfinite(v) and v > 0 for v in (x, y, z))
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


def validate(path: Path) -> None:
    robot = ET.parse(path).getroot()
    assert robot.tag == "robot" and robot.get("name") == "radscout"
    links = {link.get("name"): link for link in robot.findall("link")}
    assert len(links) == len(robot.findall("link")) == 6
    assert set(links) == {"base_link", "body_link", "fl_hip_link",
                          "fl_thigh_link", "fl_shank_link", "fl_foot_link"}
    joints = {joint.get("name"): joint for joint in robot.findall("joint")}
    assert len(joints) == len(robot.findall("joint")) == 5
    assert set(joints) == set(EXPECTED_MOVING) | set(EXPECTED_FIXED)

    for name, (parent, child, axis, low, high, default) in EXPECTED_MOVING.items():
        joint = joints[name]
        assert joint.get("type") == "revolute"
        assert joint.find("parent").get("link") == parent
        assert joint.find("child").get("link") == child
        assert vector(joint.find("axis").get("xyz")) == axis
        limit = joint.find("limit")
        assert float(limit.get("lower")) == low < default < high == float(limit.get("upper"))
        assert all(math.isfinite(float(limit.get(key))) and float(limit.get(key)) > 0
                   for key in ("effort", "velocity"))

    for name, (parent, child) in EXPECTED_FIXED.items():
        joint = joints[name]
        assert joint.get("type") == "fixed"
        assert joint.find("parent").get("link") == parent
        assert joint.find("child").get("link") == child

    # Verify the design layout and the front-left sign convention.
    def origin(joint):
        return vector(joints[joint].find("origin").get("xyz"))

    assert origin("fl_hip_roll_joint") == [0.17, 0.125, 0.0]
    assert origin("fl_hip_pitch_joint") == [0., 0.06, 0.]
    assert origin("fl_knee_joint") == [0., 0., -0.20]
    assert origin("fl_foot_fixed_joint") == [0., 0., -0.20]
    assert links["base_link"].find("inertial") is None
    for name, link in links.items():
        if name != "base_link":
            check_inertial(link)

    assert robot.find("ros2_control") is None
    assert not robot.findall("gazebo")
    print("PASS: six links, three revolute and two fixed joints; valid axes, limits, geometry and analytic inertia.")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python3 tests/validate_expanded_description.py <expanded.urdf>")
    validate(Path(sys.argv[1]))
