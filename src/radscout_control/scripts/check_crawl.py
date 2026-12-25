#!/usr/bin/env python3
"""Rehearse two bounded crawl cycles only on the permanent fixed-base fixture."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
import rclpy
from trajectory_msgs.msg import JointTrajectoryPoint
import xacro

from build_fixture import WORLD
from check_fixture import FixtureCheck, verify_anchor
from leg_kinematics import JOINTS, LEGS, parse_urdf
from crawl_gait import CYCLES, plan_crawl
from crawl_metrics import CrawlTracker
from trot_gait import plan_trot, TrotTracker


def duration(seconds):
    ns = round(seconds * 1e9)
    return Duration(sec=ns // 10**9, nanosec=ns % 10**9)


def write_plan(plan, directory):
    fields = ("time_s", "planned_swing") + JOINTS + tuple(
        f"{leg}_foot_{axis}_m" for leg in LEGS for axis in ("x", "y", "z"))
    with (directory / "planned_trajectory.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(fields)
        for point in plan:
            writer.writerow([point.time_s, ",".join(point.swing), *point.positions,
                             *(value for leg in LEGS for value in point.feet[leg])])


def run_goal(node, plan, tracker):
    if not node.action.wait_for_server(timeout_sec=20):
        raise RuntimeError("Trajectory action unavailable")
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(JOINTS)
    # Skip t=0 (the confirmed nominal starting pose). The controller interpolates
    # from that measurement to the first target, then to the subsequent samples.
    goal.trajectory.points = [
        JointTrajectoryPoint(positions=list(p.positions), time_from_start=duration(p.time_s))
        for p in plan[1:]
    ]
    goal.path_tolerance = [JointTolerance(name=n, position=.15) for n in JOINTS]
    goal.goal_tolerance = [JointTolerance(name=n, position=.08, velocity=.20) for n in JOINTS]
    goal.goal_time_tolerance = Duration(sec=3)
    feedback_errors = []

    def feedback_cb(wrapped):
        if feedback_errors:
            return
        msg = wrapped.feedback
        try:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            tracker.record(stamp, msg.joint_names, msg.desired.positions, msg.actual.positions)
        except ValueError as exc:
            feedback_errors.append(str(exc))

    handle = node.wait_future(node.action.send_goal_async(goal, feedback_callback=feedback_cb), 10,
                              "Crawl trajectory acceptance")
    if not handle.accepted:
        raise RuntimeError("Crawl trajectory rejected")
    future = handle.get_result_async()
    wall_deadline = time.monotonic() + 100
    while not future.done():
        rclpy.spin_once(node, timeout_sec=.2)
        if feedback_errors or time.monotonic() > wall_deadline:
            try:
                node.wait_future(handle.cancel_goal_async(), 5, "Crawl cancellation")
            except RuntimeError:
                pass
            raise RuntimeError(feedback_errors[0] if feedback_errors else "Crawl result timeout")
    if feedback_errors:
        raise RuntimeError(feedback_errors[0])
    result = future.result()
    if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
        raise RuntimeError(f"Crawl action failed status={result.status}, code={result.result.error_code}, "
                           f"{result.result.error_string}")
    return tracker.summary(CYCLES)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report-dir", type=Path)
    parser.add_argument("--gait",choices=("crawl","trot"),default="crawl")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "77" or os.environ.get("GZ_PARTITION") != WORLD:
        raise SystemExit("Refusing motion: use the dedicated permanent fixture domain and partition.")
    if args.report_dir is None:
        parent = Path(f"log/radscout-{args.gait}")
        parent.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="run-", dir=parent))
    else:
        directory = args.report_dir
        directory.mkdir(parents=True, exist_ok=True)
    for name in ("planned_trajectory.csv", "feedback.csv", "summary.json", "failure.json"):
        if (directory / name).exists():
            raise SystemExit(f"Refusing to overwrite existing evidence: {directory / name}")
    print(f"Crawl evidence directory: {directory.resolve()}", flush=True)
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
        raise SystemExit("Permanent fixed-base fixture unavailable; no commands sent.")
    share = Path(get_package_share_directory("radscout_description"))
    nominal = json.loads((share / "config/nominal_pose.json").read_text())["joint_positions"]
    rclpy.init()
    node = FixtureCheck()
    try:
        # Use exactly the expanded source description behind the accepted fixture.
        geometries = parse_urdf(xacro.process_file(str(share / "urdf/radscout.urdf.xacro")).toxml())
        plan, planned = (plan_trot if args.gait=="trot" else plan_crawl)(geometries, nominal)
        write_plan(plan, directory)
        print(f"PASS: validated two-cycle IK plan; {planned['planned_points']} points; "
              f"maximum IK residual={planned['max_ik_residual_m']:.3g} m; "
              f"max planned joint speed={planned['max_planned_joint_speed_rad_s']:.4f} rad/s.",
              flush=True)
        node.verify_controllers()
        verify_anchor()
        node.move(nominal, "supported nominal starting pose")
        tracker = (TrotTracker if args.gait=="trot" else CrawlTracker)(geometries, nominal, directory / "feedback.csv")
        print(f"Executing two supported {args.gait} cycles; chassis stays fixed.", flush=True)
        measured = run_goal(node, plan, tracker)
        _, stamp = node.fresh_state()
        final, _ = node.fresh_state(stamp)
        endpoint = max(abs(final[n] - nominal[n]) for n in JOINTS)
        if endpoint > .08:
            raise RuntimeError(f"Nominal return error {endpoint:.4f} rad")
        verify_anchor()
        for leg, values in measured["feet"].items():
            print(f"{leg.upper()}: {values['observed_lifts']} lifts; "
                  f"FK-estimated sweep={values['fk_sweep_m']*1000:.1f} mm; "
                  f"peak lift={values['fk_peak_lift_m']*1000:.1f} mm.", flush=True)
        print(f"METRICS: {measured['feedback_records']} feedback records; "
              f"max joint error={measured['max_measured_joint_tracking_error_rad']:.4f} rad; "
              f"max FK foot error={measured['max_fk_foot_tracking_error_m']*1000:.2f} mm; "
              f"nominal return error={endpoint:.4f} rad.", flush=True)
        summary = {"status": "pass", "gait":args.gait, **planned, **measured, "nominal_return_error_rad": endpoint,
                   "fixture": WORLD, "scope": "fixed-base gait rehearsal; no ground locomotion"}
        (directory / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(f"PASS: RadScout supported {args.gait} rehearsal.", flush=True)
        return 0
    except (RuntimeError, subprocess.SubprocessError, ValueError) as exc:
        (directory / "failure.json").write_text(json.dumps({"status": "fail", "reason": str(exc)}) + "\n")
        print(f"FAIL: {exc}", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
