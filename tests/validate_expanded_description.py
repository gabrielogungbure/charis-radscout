"""Validate the expanded, chassis-only URDF; update when legs are introduced."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def validate(path: Path) -> None:
    robot = ET.parse(path).getroot()
    assert robot.tag == "robot" and robot.get("name") == "radscout"
    links = {link.get("name"): link for link in robot.findall("link")}
    assert set(links) == {"base_link", "body_link"}, "Unexpected chassis link set"
    joints = robot.findall("joint")
    assert len(joints) == 1, "This checkpoint has only the fixed body joint"
    joint = joints[0]
    assert joint.get("type") == "fixed"
    assert joint.find("parent").get("link") == "base_link"
    assert joint.find("child").get("link") == "body_link"

    body = links["body_link"]
    visual = body.find("visual/geometry/box").get("size")
    collision = body.find("collision/geometry/box").get("size")
    size = [float(value) for value in visual.split()]
    assert size == [float(value) for value in collision.split()]
    assert len(size) == 3 and all(math.isfinite(v) and v > 0 for v in size)
    x, y, z = size
    mass = float(body.find("inertial/mass").get("value"))
    assert math.isfinite(mass) and mass > 0
    inertia = body.find("inertial/inertia")
    for name, expected in (
        ("ixx", mass * (y*y + z*z) / 12),
        ("iyy", mass * (x*x + z*z) / 12),
        ("izz", mass * (x*x + y*y) / 12),
    ):
        value = float(inertia.get(name))
        assert math.isfinite(value) and value > 0
        assert math.isclose(value, expected, rel_tol=1e-9)
    assert all(float(inertia.get(name)) == 0 for name in ("ixy", "ixz", "iyz"))
    print("PASS: valid chassis links and fixed joint; matching geometry and analytic inertia.")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python3 tests/validate_expanded_description.py <expanded.urdf>")
    validate(Path(sys.argv[1]))
