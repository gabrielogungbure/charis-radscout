#!/usr/bin/env python3
"""Generate a control URDF and fixed-base SDF world from the accepted description."""
import argparse
import json
import math
import re
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

JOINTS = tuple(f"{leg}_{axis}_joint" for leg in ("fl", "fr", "rl", "rr")
               for axis in ("hip_roll", "hip_pitch", "knee"))
WORLD = "radscout_fixture"
HEIGHT = 0.60


def build_control_urdf(robot, nominal, controller_file):
    revolute = {j.get("name"): j for j in robot.findall("joint") if j.get("type") == "revolute"}
    if set(revolute) != set(JOINTS) or set(nominal) != set(JOINTS):
        raise ValueError("The fixture must have exactly the accepted twelve joints")
    if robot.find("ros2_control") is not None or robot.find("gazebo/plugin") is not None:
        raise ValueError("Expected unactuated original description")
    system = ET.SubElement(robot, "ros2_control", name="RadScoutFixtureSystem", type="system")
    ET.SubElement(ET.SubElement(system, "hardware"), "plugin").text = "gz_ros2_control/GazeboSimSystem"
    for name in JOINTS:
        limit = revolute[name].find("limit")
        lo, hi = float(limit.get("lower")), float(limit.get("upper"))
        initial = float(nominal[name])
        if not math.isfinite(initial) or not lo < initial < hi:
            raise ValueError(f"Unsafe initial position for {name}")
        joint = ET.SubElement(system, "joint", name=name)
        command = ET.SubElement(joint, "command_interface", name="position")
        for key, value in (("min", lo), ("max", hi)):
            ET.SubElement(command, "param", name=key).text = str(value)
        state = ET.SubElement(joint, "state_interface", name="position")
        ET.SubElement(state, "param", name="initial_value").text = str(initial)
        ET.SubElement(joint, "state_interface", name="velocity")
    plugin = ET.SubElement(ET.SubElement(robot, "gazebo"), "plugin",
                            filename="libgz_ros2_control-system.so",
                            name="gz_ros2_control::GazeboSimROS2ControlPlugin")
    ET.SubElement(plugin, "parameters").text = str(Path(controller_file).resolve())
    ET.SubElement(plugin, "hold_joints").text = "true"
    ET.SubElement(plugin, "position_proportional_gain").text = "0.10"
    return robot


def build_fixture_world(source_world, converted):
    world = source_world.find("world")
    model = converted.find("model")
    if world is None or model is None or model.get("name") != "radscout":
        raise ValueError("Unexpected world or converted model")
    if world.find("model[@name='radscout']") is not None:
        raise ValueError("Duplicate robot in fixture")
    if {j.get("name") for j in model.findall("joint") if j.get("type") == "revolute"} != set(JOINTS):
        raise ValueError("Conversion lost a revolute joint")
    plugin = model.find("plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']")
    if plugin is None:
        raise ValueError("Conversion lost gz_ros2_control plugin")
    # The original massless base frame is lumped into the physical body by SDFormat.
    # Find its actual converted link by the accepted 5 kg chassis mass.
    roots = [link.get("name") for link in model.findall("link")
             if math.isclose(float(link.findtext("inertial/mass", "0")), 5.0, abs_tol=1e-6)]
    if len(roots) != 1:
        raise ValueError("Unable to uniquely identify the physical chassis")
    if model.findtext("static", "false").strip().lower() in ("true", "1"):
        raise ValueError("Articulated model must be dynamic, not static")
    pose = model.find("pose")
    if pose is None:
        pose = ET.Element("pose")
        model.insert(0, pose)
    pose.text = f"0 0 {HEIGHT} 0 0 0"
    anchor = ET.SubElement(model, "joint", name="fixture_world_anchor", type="fixed")
    ET.SubElement(anchor, "parent").text = "world"
    ET.SubElement(anchor, "child").text = roots[0]
    world.set("name", WORLD)
    # Keep a closer viewport for joint inspection.
    camera = world.find("gui/plugin[@filename='MinimalScene']/camera_pose")
    if camera is not None:
        camera.text = "1.35 -1.35 1.25 0 0.35 2.356"
    world.append(model)
    # World and model schema versions must be compatible. The converter's version
    # is the installed SDFormat's preferred version.
    source_world.set("version", converted.get("version", source_world.get("version")))
    return source_world



def parse_model_pose(output, world_name):
    """Read a finite named Gazebo world/model pose in either CLI format."""
    clean = re.sub(r"\x1b\[[0-?]*[ -/]*[@-~]", "", output)
    if f"world [{world_name}]" not in clean or "- Name: radscout" not in clean or "Pose" not in clean:
        raise ValueError(f"Fixture world or model pose missing: {clean}")
    tail = clean.split("Pose", 1)[1]
    rows = re.findall(r"(?m)^\s*\[([^\[\]\n]+)\]\s*$", tail)
    if len(rows) != 2:
        raise ValueError(f"Unrecognised Gazebo model pose: {clean}")
    position, attitude = ([float(v) for v in row.replace("|", " ").split()] for row in rows)
    if len(position) != 3 or len(attitude) != 3 or not all(map(math.isfinite, position + attitude)):
        raise ValueError(f"Invalid Gazebo pose values: {clean}")
    return position, attitude


def parse_fixture_pose(output):
    """Validate the original fixed-base acceptance pose."""
    position, attitude = parse_model_pose(output, WORLD)
    if max(abs(a-b) for a,b in zip(position, (0., 0., HEIGHT))) > .02 or max(map(abs, attitude)) > .03:
        raise ValueError(f"Fixture body not anchored: position={position}, attitude={attitude}")
    return position, attitude


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("description", "nominal", "controllers", "baseline", "output"):
        parser.add_argument("--" + key, type=Path, required=True)
    args = parser.parse_args()
    import xacro
    robot = ET.fromstring(xacro.process_file(str(args.description)).toxml())
    nominal = json.loads(args.nominal.read_text())["joint_positions"]
    build_control_urdf(robot, nominal, args.controllers)
    args.output.mkdir(parents=True, exist_ok=True)
    urdf = args.output / "fixture.urdf"
    ET.ElementTree(robot).write(urdf, encoding="utf-8", xml_declaration=True)
    result = subprocess.run(["gz", "sdf", "-p", str(urdf)], check=True,
                            capture_output=True, text=True, timeout=30)
    world = build_fixture_world(ET.parse(args.baseline).getroot(), ET.fromstring(result.stdout))
    out = args.output / "fixture.sdf"
    ET.ElementTree(world).write(out, encoding="utf-8", xml_declaration=True)
    subprocess.run(["gz", "sdf", "-k", str(out)], check=True, timeout=30)
    print(f"Validated anchored fixture at {HEIGHT} m; generated {urdf} and {out}.")


if __name__ == "__main__":
    main()
