#!/usr/bin/env python3
"""Generate an isolated standing world with releasable support and foot contacts."""
import argparse
import json
import math
import re
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from build_fixture import build_control_urdf, build_fixture_world

WORLD = "radscout_standing"
HEIGHT = .435                 # 7 mm above the unflexed leg/foot swept extent
LEGS = ("fl", "fr", "rl", "rr")
RELEASE = "/radscout/standing/release"
SUPPORT_STATE = "/radscout/standing/support_state"
POSE_TOPIC = "/radscout/standing/body_odometry"
POSE_FRAME = "radscout_sim_world"
BODY_FRAME = "radscout_sim_body"
IMU_TOPIC = "/radscout/balance/imu"
IMU_NAME = "body_imu"


from walk_profile import get_profile, PROFILES
from navigation_core import BOXES
from industrial_shell import decorate


def build_standing_world(baseline, converted, pose_stream=False, walk_course=False, gui_engine="ogre2", walk_profile="short", teleop=False, balance=False, adaptive=False, navigation=False, shell="baseline"):
    tree = build_fixture_world(baseline, converted)
    world = tree.find("world")
    world.set("name", WORLD)
    model = world.find("model[@name='radscout']")
    anchor = model.find("joint[@name='fixture_world_anchor']")
    chassis = anchor.findtext("child")
    model.remove(anchor)
    if gui_engine not in ("ogre2","ogre"):
        raise ValueError("Unsupported GUI rendering engine")
    engine=world.find("gui/plugin[@filename='MinimalScene']/engine")
    if engine is not None:
        engine.text=gui_engine
    model.find("pose").text = f"0 0 {HEIGHT} 0 0 0"

    # Separate collision-free static support: only the detachable joint carries
    # weight before release. No permanent world anchor remains on the robot.
    support = ET.SubElement(world, "model", name="standing_support")
    ET.SubElement(support, "static").text = "true"
    ET.SubElement(support, "pose").text = f"0 0 {HEIGHT} 0 0 0"
    ET.SubElement(support, "link", name="support_link")
    plugin = ET.SubElement(support, "plugin", filename="gz-sim-detachable-joint-system",
                           name="gz::sim::systems::DetachableJoint")
    for tag, value in (("parent_link", "support_link"), ("child_model", "radscout"),
                       ("child_link", chassis), ("detach_topic", RELEASE),
                       ("output_topic", SUPPORT_STATE)):
        ET.SubElement(plugin, tag).text = value

    ET.SubElement(world, "plugin", filename="gz-sim-contact-system",
                  name="gz::sim::systems::Contact")
    for leg in LEGS:
        # Fixed feet are lumped into their shank links by SDFormat. Identify
        # each actual spherical collision rather than guessing a generated name.
        spheres = [(link, collision) for link in model.findall("link")
                   if link.get("name", "").startswith(leg + "_")
                   for collision in link.findall("collision")
                   if collision.find("geometry/sphere") is not None]
        if len(spheres) != 1:
            raise ValueError(f"Expected exactly one foot collision for {leg}")
        link, collision = spheres[0]
        sensor = ET.SubElement(link, "sensor", name=f"{leg}_foot_contact", type="contact")
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = "50"
        ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = collision.get("name")
    if balance and (not pose_stream or walk_course or teleop or adaptive):
        raise ValueError("Balance requires isolated pose-stream world")
    if adaptive and (not teleop or not pose_stream or walk_course or balance):
        raise ValueError("Adaptive IMU requires isolated teleoperation")
    if balance or adaptive:
        ET.SubElement(world,"plugin",filename="gz-sim-imu-system",name="gz::sim::systems::Imu")
        imu=ET.SubElement(model.find(f"link[@name='{chassis}']"),"sensor",name=IMU_NAME,type="imu")
        for tag,value in (("pose","0 0 0 0 0 0"),("always_on","true"),("update_rate","50"),("topic",IMU_TOPIC)):
            ET.SubElement(imu,tag).text=value
        ET.SubElement(imu,"imu")  # ideal, no added noise; reference is initial level pose
    if pose_stream:
        odom = ET.SubElement(model, "plugin", filename="gz-sim-odometry-publisher-system",
                             name="gz::sim::systems::OdometryPublisher")
        for key, value in (("odom_frame", POSE_FRAME), ("robot_base_frame", BODY_FRAME),
                           ("odom_topic", POSE_TOPIC), ("dimensions", "3"),
                           ("odom_publish_frequency", "50"), ("gaussian_noise", "0")):
            ET.SubElement(odom, key).text = value
    if teleop and (walk_course or not pose_stream):
        raise ValueError("Teleop requires pose stream and no fixed course")
    if walk_course or teleop or navigation:
        profile=get_profile(walk_profile)
        target=0. if teleop or navigation else profile.direction*profile.target_m
        n_ticks=round(profile.target_m/.05)
        # Visual-only survey markings: no collision or change to floor physics.
        course = ET.SubElement(world, "model", name="teleop_home" if teleop or navigation else "walking_distance_scale")
        ET.SubElement(course, "static").text = "true"
        link = ET.SubElement(course, "link", name="scale")
        def visual(name, x, y, sx, sy, color, height=.003, z=.002, parent=link, yaw=0.):
            v=ET.SubElement(parent,"visual",name=name)
            ET.SubElement(v,"pose").text=f"{x} {y} {z} 0 0 {yaw}"
            ET.SubElement(ET.SubElement(ET.SubElement(v,"geometry"),"box"),"size").text=f"{sx} {sy} {height}"
            m=ET.SubElement(v,"material")
            ET.SubElement(m,"ambient").text=color
            ET.SubElement(m,"diffuse").text=color
        if teleop or navigation:
            visual("home_x",0,0,.90,.012,"0.96 0.64 0.19 1")
            visual("home_y",0,0,.012,.90,"0.96 0.64 0.19 1")
        elif profile.turning:
            # Fixed world heading rays originate at the same body-centre reference.
            # Start = +X; the goal ray rotates in the requested direction.
            angle=profile.turn_rad*profile.cycles
            visual("start_heading",.55,0,.70,.015,"0.96 0.64 0.19 1")
            visual("goal_heading",.55*math.cos(angle),.55*math.sin(angle),.70,.015,
                   "0.10 0.76 0.68 1",yaw=angle)
            visual("turn_centre",0,0,.04,.04,"0.95 0.95 0.95 1")
        else:
            visual("distance_axis",target/2,-.36,abs(target)+.01,.012,"0.1 0.2 0.26 1")
            for i in range(n_ticks+1):
                visual(f"tick_{i}",profile.direction*i*.05,-.36,.008,.13 if i in (0,n_ticks) else .065,
                       "0.96 0.64 0.19 1" if i==0 else "0.10 0.76 0.68 1" if i==n_ticks else "0.95 0.95 0.95 1")
            # Outside feet: long reference ticks at both sides of the robot.
            visual("start_left",0,.36,.012,.14,"0.96 0.64 0.19 1")
            visual("goal_left",target,.36,.012,.14,"0.10 0.76 0.68 1")
            # Upright visual-only survey posts make fixed world positions easier
            # to compare at body height; they never contact or propel the robot.
            visual("start_post",0,-.48,.025,.025,"0.96 0.64 0.19 1",height=.36,z=.18)
            visual("goal_post",target,-.48,.025,.025,"0.10 0.76 0.68 1",height=.36,z=.18)
            # Fixed transverse lines mark BODY CENTRE start and goal, not the front feet.
            visual("start_line",0,0,.014,.86,"0.96 0.64 0.19 1")
            visual("goal_line",target,0,.014,.86,"0.10 0.76 0.68 1")
        # Chassis-only visual markers: the physical geometry and inertia are unchanged.
        body=model.find(f"link[@name='{chassis}']")
        visual("front_blue_face",.242,0,.006,.22,"0.08 0.35 0.95 1",
               height=.105,z=0.,parent=body)
        visual("centre_roof_line",0,0,.014,.22,"0.96 0.96 0.96 1",
               height=.005,z=.063,parent=body)
        # For linear courses, the arrow indicates commanded travel direction.
        if walk_course and not profile.turning:
            d=profile.direction
            visual("forward_arrow_shaft",d*.11,-.64,.20,.018,"0.08 0.35 0.95 1")
            visual("forward_arrow_upper",d*.205,-.61,.10,.018,"0.08 0.35 0.95 1",yaw=-d*.70)
            visual("forward_arrow_lower",d*.205,-.67,.10,.018,"0.08 0.35 0.95 1",yaw=d*.70)
        camera=world.find("gui/plugin[@filename='MinimalScene']/camera_pose")
        if camera is not None:
            # View from -Y towards +Y, so world +X is screen-right.
            camera.text=(f"{target/2} -2.25 1.50 0 0.52 1.57079632679" if target>=1.
                         else f"{target/2} -1.85 1.25 0 0.52 1.57079632679")
    if navigation:
        if (not teleop and not balance) or adaptive:raise ValueError("Navigation requires compact teleoperation or dynamic balance world")
        for box in BOXES:
            obstacle=ET.SubElement(world,"model",name=box.name)
            ET.SubElement(obstacle,"static").text="true"
            ET.SubElement(obstacle,"pose").text=f"{box.x} {box.y} {box.height/2} 0 0 0"
            solid=ET.SubElement(obstacle,"link",name="solid")
            for kind in ("collision","visual"):
                item=ET.SubElement(solid,kind,name=kind)
                ET.SubElement(ET.SubElement(ET.SubElement(item,"geometry"),"box"),"size").text=f"{box.sx} {box.sy} {box.height}"
                if kind=="visual":
                    mat=ET.SubElement(item,"material")
                    ET.SubElement(mat,"ambient").text="0.72 0.36 0.13 1"
                    ET.SubElement(mat,"diffuse").text="0.72 0.36 0.13 1"
    if shell=="industrial":decorate(model,chassis)
    elif shell!="baseline":raise ValueError("Unknown visual shell")
    return tree



def resolve_contact_topics(topic_list):
    """Harmonic's Contact system advertises its own scoped sensor topics."""
    topics = topic_list.split()
    result = {}
    for leg in LEGS:
        pattern = re.compile(
            rf"/?world/{WORLD}/model/radscout/link/{leg}_[^/]+/sensor/{leg}_foot_contact/contact")
        matches = [name for name in topics if pattern.fullmatch(name)]
        if len(matches) != 1:
            raise ValueError(f"Expected exactly one live contact topic for {leg}; found {matches}")
        result[leg] = "/" + matches[0].lstrip("/")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("description", "nominal", "controllers", "baseline", "output"):
        parser.add_argument("--" + key, type=Path, required=True)
    parser.add_argument('--pose-stream', action='store_true')
    parser.add_argument('--walk-course', action='store_true')
    parser.add_argument('--teleop', action='store_true')
    parser.add_argument('--balance', action='store_true')
    parser.add_argument('--dynamic', action='store_true')
    parser.add_argument('--adaptive', action='store_true')
    parser.add_argument('--navigation', action='store_true')
    parser.add_argument('--shell', choices=('baseline','industrial'),default='baseline')
    parser.add_argument('--walk-profile', choices=tuple(PROFILES), default='short')
    parser.add_argument('--gui-engine', choices=('ogre2','ogre'), default='ogre2')
    args = parser.parse_args()
    import xacro
    robot = ET.fromstring(xacro.process_file(str(args.description)).toxml())
    nominal = json.loads(args.nominal.read_text())["joint_positions"]
    build_control_urdf(robot, nominal, args.controllers)
    if args.dynamic:
        if not args.balance or args.teleop or args.walk_course or not args.pose_stream:
            raise ValueError("Dynamic servo requires isolated balance world")
        gain=robot.find("gazebo/plugin/position_proportional_gain")
        if gain is None or gain.text!="0.10":
            raise ValueError("Unexpected baseline position servo gain")
        gain.text="0.24"
        print("Dynamic-only position servo gain: 0.24 (crawl remains 0.10)")
    args.output.mkdir(parents=True, exist_ok=True)
    urdf = args.output / "standing.urdf"
    ET.ElementTree(robot).write(urdf, encoding="utf-8", xml_declaration=True)
    result = subprocess.run(["gz", "sdf", "-p", str(urdf)], check=True, capture_output=True,
                            text=True, timeout=30)
    root = build_standing_world(ET.parse(args.baseline).getroot(), ET.fromstring(result.stdout), pose_stream=args.pose_stream, walk_course=args.walk_course, gui_engine=args.gui_engine, walk_profile=args.walk_profile, teleop=args.teleop,balance=args.balance,adaptive=args.adaptive,navigation=args.navigation,shell=args.shell)
    sdf = args.output / "standing.sdf"
    ET.ElementTree(root).write(sdf, encoding="utf-8", xml_declaration=True)
    subprocess.run(["gz", "sdf", "-k", str(sdf)], check=True, timeout=30)
    print("Validated standing world with detachable support and four contact sensors.")


if __name__ == "__main__":
    main()
