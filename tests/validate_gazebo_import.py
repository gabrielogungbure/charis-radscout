"""Validate actual SDFormat output after URDF conversion, not dynamics."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

LEGS = ("fl", "fr", "rl", "rr")
JOINTS = {f"{leg}_{joint}_joint" for leg in LEGS
          for joint in ("hip_roll", "hip_pitch", "knee")}


def validate(path: Path):
    root = ET.parse(path).getroot()
    model = root.find("model")
    assert root.tag == "sdf" and model is not None and model.get("name") == "radscout"
    assert model.findtext("static", default="false").strip().lower() not in ("true", "1")
    revolute = {joint.get("name") for joint in model.findall("joint")
                if joint.get("type") == "revolute"}
    assert revolute == JOINTS, (revolute, JOINTS)
    mass = 0.
    for link in model.findall("link"):
        value = float(link.findtext("inertial/mass", default="0"))
        assert math.isfinite(value) and value > 0, link.get("name")
        mass += value
    # Fixed body/foot joints may be merged by SDFormat, but mass and collision
    # geometry must survive conversion.
    assert math.isclose(mass, 10.44, abs_tol=1e-4), mass
    feet = model.findall(".//collision/geometry/sphere")
    assert len(feet) == 4, len(feet)
    assert all(math.isclose(float(foot.findtext("radius")), .028) for foot in feet)
    assert not model.findall("plugin"), "Unactuated import must not add controller plugins"
    print(f"PASS: SDFormat conversion retains 12 revolute joints, four foot collisions and {mass:.2f} kg mass.")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python3 tests/validate_gazebo_import.py <converted.sdf>")
    validate(Path(sys.argv[1]))
