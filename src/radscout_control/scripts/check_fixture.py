#!/usr/bin/env python3
"""Execute only the bounded, fixed-base RadScout simulation acceptance sequence."""
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from build_fixture import JOINTS, HEIGHT, WORLD


class FixtureCheck(Node):
    def __init__(self):
        super().__init__("radscout_fixture_acceptance")
        self.sample = None
        self.sub = self.create_subscription(
            JointState, "/joint_state_broadcaster/joint_states",
            self.on_joint_state, qos_profile_sensor_data)
        self.action = ActionClient(self, FollowJointTrajectory, "/fixture_trajectory/follow_joint_trajectory")

    def on_joint_state(self, msg):
        self.sample = (msg, time.monotonic())

    def wait_future(self, future, timeout, label):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.cancelled() or future.exception() is not None:
            raise RuntimeError(f"{label} timed out or failed")
        return future.result()

    def service(self, srv_type, name):
        client = self.create_client(srv_type, "/controller_manager/" + name)
        if not client.wait_for_service(timeout_sec=90):
            raise RuntimeError(f"Controller manager service missing: {name}")
        return self.wait_future(client.call_async(srv_type.Request()), 10, name)

    def verify_controllers(self):
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            states = {c.name: c.state for c in self.service(ListControllers, "list_controllers").controller}
            if all(states.get(n) == "active" for n in ("joint_state_broadcaster", "fixture_trajectory")):
                break
            time.sleep(.5)
        else:
            raise RuntimeError(f"Controllers not active: {states}")
        interfaces = self.service(ListHardwareInterfaces, "list_hardware_interfaces")
        commands = {i.name for i in interfaces.command_interfaces if i.is_available and i.is_claimed}
        expected = {name + "/position" for name in JOINTS}
        if commands != expected:
            raise RuntimeError(f"Unexpected claimed position interfaces: {commands}")
        print("PASS: both controllers active; twelve claimed simulated position interfaces.", flush=True)

    def fresh_state(self, previous_stamp=-1):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.2)
            if self.sample is None:
                continue
            msg, received = self.sample
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= previous_stamp or time.monotonic() - received > 1.0:
                continue
            if len(msg.name) != 12 or len(set(msg.name)) != 12 or set(msg.name) != set(JOINTS):
                raise RuntimeError(f"Wrong joint names: {msg.name}")
            if len(msg.position) != 12 or len(msg.velocity) != 12:
                raise RuntimeError("Incomplete position/velocity feedback")
            if not all(math.isfinite(v) for v in (*msg.position, *msg.velocity)):
                raise RuntimeError("Non-finite joint feedback")
            return dict(zip(msg.name, msg.position)), stamp
        raise RuntimeError("No fresh advancing joint state feedback")

    def move(self, target, label):
        if not self.action.wait_for_server(timeout_sec=20):
            raise RuntimeError("Trajectory action unavailable")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint(positions=[target[n] for n in JOINTS],
                                     time_from_start=Duration(sec=3))
        goal.trajectory.points = [point]
        goal.goal_tolerance = [JointTolerance(name=n, position=.08, velocity=.20) for n in JOINTS]
        goal.goal_time_tolerance = Duration(sec=3)
        handle = self.wait_future(self.action.send_goal_async(goal), 10, label + " acceptance")
        if not handle.accepted:
            raise RuntimeError(f"{label}: goal rejected")
        try:
            result = self.wait_future(handle.get_result_async(), 35, label + " result")
        except RuntimeError:
            self.wait_future(handle.cancel_goal_async(), 5, label + " cancellation")
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f"{label}: status={result.status}, error={result.result.error_code}, "
                               f"{result.result.error_string}")
        _, stamp = self.fresh_state()
        values, _ = self.fresh_state(stamp)
        error = max(abs(values[n] - target[n]) for n in JOINTS)
        if error > .08:
            raise RuntimeError(f"{label}: measured error {error:.4f} rad exceeds 0.08 rad")
        verify_anchor()
        print(f"PASS: {label}; maximum measured error {error:.4f} rad.", flush=True)
        return values


def verify_anchor():
    # CLI pose read is independent of ROS joint-state reports.
    result = subprocess.run(["gz", "model", "-m", "radscout", "--pose"], capture_output=True,
                            text=True, timeout=12, check=True)
    if f"world [{WORLD}]" not in result.stdout or "Pose" not in result.stdout:
        raise RuntimeError(f"Fixture world or pose missing: {result.stdout}")
    tail = result.stdout.split("Pose", 1)[1]
    rows = re.findall(r"\[\s*([-+\deE.]+)\s*\|\s*([-+\deE.]+)\s*\|\s*([-+\deE.]+)\s*\]", tail)
    if len(rows) < 2:
        raise RuntimeError(f"Unrecognised Gazebo model pose: {result.stdout}")
    position, attitude = (list(map(float, row)) for row in rows[:2])
    if max(abs(a-b) for a,b in zip(position, (0., 0., HEIGHT))) > .02 or max(map(abs, attitude)) > .03:
        raise RuntimeError(f"Fixture body not anchored: position={position}, attitude={attitude}")


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "77" or os.environ.get("GZ_PARTITION") != WORLD:
        raise SystemExit("Refusing commands: source the dedicated fixture environment per the checkpoint.")
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        try:
            services = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, timeout=5)
            if f"/world/{WORLD}/control" in services.stdout.split():
                break
        except subprocess.TimeoutExpired:
            pass
        time.sleep(.5)
    else:
        raise SystemExit("Fixture world unavailable; no commands sent.")
    nominal_file = Path(get_package_share_directory("radscout_description")) / "config/nominal_pose.json"
    nominal = json.loads(nominal_file.read_text())["joint_positions"]
    if set(nominal) != set(JOINTS):
        raise SystemExit("Unexpected nominal pose; no commands sent.")
    # All changes are deliberately small and inside the accepted URDF limits.
    flexed = {n: nominal[n] + (
        (.14 if n.startswith(("fl_", "rl_")) else -.14) if "hip_roll" in n
        else -.14 if "hip_pitch" in n else .18) for n in JOINTS}
    rclpy.init()
    node = FixtureCheck()
    try:
        node.verify_controllers()
        _, stamp = node.fresh_state()
        node.fresh_state(stamp)
        verify_anchor()
        at_nominal = node.move(nominal, "nominal pose")
        at_flexed = node.move(flexed, "bounded flexion of all twelve joints")
        moved = min(abs(at_flexed[n] - at_nominal[n]) for n in JOINTS)
        if moved < .06:
            raise RuntimeError(f"At least one joint moved less than 0.06 rad: {moved:.4f}")
        node.move(nominal, "return to nominal")
        print(f"PASS: all 12 joints moved; minimum measured movement {moved:.4f} rad.", flush=True)
        print("PASS: RadScout fixed-base joint-control acceptance.", flush=True)
        return 0
    except (RuntimeError, subprocess.SubprocessError, ValueError) as exc:
        print(f"FAIL: {exc}", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
