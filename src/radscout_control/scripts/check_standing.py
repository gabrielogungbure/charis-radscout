#!/usr/bin/env python3
"""Release the simulated support once; evaluate a short, stationary standing trial."""
from concurrent.futures import ThreadPoolExecutor
import argparse
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import rclpy

from build_fixture import JOINTS, parse_model_pose
from build_standing import WORLD, HEIGHT, LEGS, RELEASE, resolve_contact_topics
from check_fixture import FixtureCheck
from standing_metrics import StandingRecorder

SETTLE_SECONDS = 2.0


def pose():
    result = subprocess.run(["gz", "model", "-m", "radscout", "--pose"], check=True,
                            capture_output=True, text=True, timeout=10)
    return parse_model_pose(result.stdout, WORLD)


def supported_pose():
    xyz, rpy = pose()
    if max(abs(a-b) for a,b in zip(xyz, (0., 0., HEIGHT))) > .015 or max(map(abs, rpy)) > .03:
        raise RuntimeError(f"Support precondition failed: {xyz}, {rpy}")


def contact_now(item):
    leg, topic = item
    # Sensor is bound to one physical foot collision in the generated SDF.
    # Require the named foot and floor in its actual contact report, not just
    # the existence of a topic or an empty Contacts message.
    end = time.monotonic() + 8
    out = ""
    while time.monotonic() < end:
        try:
            out = subprocess.run(["gz", "topic", "--echo", "--topic", topic, "-n", "1"],
                                 text=True, capture_output=True, timeout=3, check=True).stdout
            if "floor_collision" in out and "ground" in out and leg + "_" in out:
                return True
        except (subprocess.TimeoutExpired, subprocess.CalledProcessError):
            pass
    print(f"Contact diagnostic for {leg}: {out[:1000]}", flush=True)
    return False


def verify_feet():
    result = subprocess.run(["gz", "topic", "-l"], check=True, capture_output=True,
                            text=True, timeout=8)
    topics = resolve_contact_topics(result.stdout)
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = dict(zip(topics, pool.map(contact_now, topics.items())))
    if not all(results.values()):
        raise RuntimeError(f"Not all foot-floor contacts observed: {results}")
    print("PASS: observed floor contact for each of the four feet.", flush=True)


def sample(node, nominal, last_stamp):
    joints, stamp = node.fresh_state(last_stamp)
    xyz, rpy = pose()
    error = max(abs(joints[n] - nominal[n]) for n in JOINTS)
    if xyz[2] < .23 or xyz[2] > .48 or max(abs(rpy[0]), abs(rpy[1])) > .40 or error > .25:
        raise RuntimeError(f"Standing transient outside guard: z={xyz[2]:.3f}, rpy={rpy}, error={error:.3f}")
    return stamp, xyz, rpy, error


def monitor(node, nominal, seconds, accepted=False, report_dir=None):
    _, start = node.fresh_state()
    start_wall = time.monotonic()
    stamp = start
    wall_deadline = start_wall + max(100, 5 * seconds + 30)
    recorder = StandingRecorder(seconds, report_dir) if accepted else None
    mid_future = None
    # Check halfway contact evidence concurrently, so pose observations
    # continue during the contact sampling window.
    with ThreadPoolExecutor(max_workers=1) as pool:
        while (stamp - start) / 1e9 < seconds:
            if time.monotonic() > wall_deadline:
                raise RuntimeError("Simulation-time observation deadline exceeded")
            stamp, xyz, rpy, error = sample(node, nominal, stamp)
            elapsed = (stamp - start) / 1e9
            if accepted:
                recorder.record(elapsed, time.monotonic() - start_wall, xyz, rpy, error)
                if not .30 <= xyz[2] <= .40:
                    raise RuntimeError(f"Standing height outside [0.30,0.40] m: {xyz[2]:.3f}")
                if max(map(abs, rpy)) > .12 or math.hypot(xyz[0], xyz[1]) > .08 or error > .12:
                    raise RuntimeError(f"Standing acceptance limit exceeded: {xyz}, {rpy}, error={error:.3f}")
                if seconds == 60 and elapsed >= seconds / 2 and mid_future is None:
                    print("Midpoint contact window.", flush=True)
                    mid_future = pool.submit(verify_feet)
                if mid_future is not None and mid_future.done():
                    mid_future.result()   # fail if any foot-contact check failed
        if not accepted:
            return None
        if seconds == 60:
            if mid_future is None:
                raise RuntimeError("Midpoint contact observation missing")
            if not mid_future.done():
                # Contact evidence must complete inside the observation window.
                raise RuntimeError("Midpoint contact observation exceeded standing window")
            mid_future.result()
        summary = recorder.summary()
    print(f"PASS: {seconds:.0f} simulated seconds; {summary['pose_observations']} pose observations.", flush=True)
    print(f"METRICS: body height={summary['min_height_m']:.4f}..{summary['max_height_m']:.4f} m; "
          f"max roll/pitch={summary['max_roll_pitch_rad']:.4f} rad; "
          f"max XY drift={summary['max_xy_drift_m']:.4f} m; "
          f"max joint error={summary['max_joint_error_rad']:.4f} rad.", flush=True)
    print(f"PERFORMANCE: observed RTF={summary['observed_realtime_factor']:.3f}; "
          f"wall={summary['wall_seconds']:.2f} s; max sampling gap={summary['max_sample_gap_sim_s']:.3f} sim s.",
          flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=int, choices=(10, 60), default=10)
    parser.add_argument("--report-dir", type=Path)
    args = parser.parse_args()
    if args.duration == 60 and args.report_dir is None:
        parser.error("60-second trial requires --report-dir for reproducible evidence")
    if args.report_dir is not None:
        args.report_dir.mkdir(parents=True, exist_ok=True)
        for name in ("samples.csv", "summary.json", "failure.json"):
            if (args.report_dir / name).exists():
                parser.error(f"Report already exists: {args.report_dir / name}")
    if os.environ.get("ROS_DOMAIN_ID") != "78" or os.environ.get("GZ_PARTITION") != WORLD:
        raise SystemExit("Refusing release: use the dedicated standing environment.")
    end = time.monotonic() + 90
    while time.monotonic() < end:
        try:
            services = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, timeout=5)
            if f"/world/{WORLD}/control" in services.stdout.split():
                break
        except subprocess.TimeoutExpired:
            pass
        time.sleep(.5)
    else:
        raise SystemExit("Standing world unavailable; no commands sent.")
    nominal = json.loads((Path(get_package_share_directory("radscout_description")) /
                          "config/nominal_pose.json").read_text())["joint_positions"]
    if set(nominal) != set(JOINTS):
        raise SystemExit("Unexpected nominal pose; no commands sent.")
    rclpy.init()
    node = FixtureCheck(pose_guard=supported_pose)
    released = False
    try:
        node.verify_controllers()
        supported_pose()
        node.move(nominal, "supported nominal pose")
        supported_pose()
        # Require a subscription to the intended release topic.
        info = subprocess.run(["gz", "topic", "--info", "--topic", RELEASE], check=True,
                              capture_output=True, text=True, timeout=5).stdout
        if "gz.msgs.Empty" not in info:
            raise RuntimeError("Standing support release interface unavailable")
        print("Releasing simulation support once; no gait commands.", flush=True)
        subprocess.run(["gz", "topic", "-t", RELEASE, "-m", "gz.msgs.Empty", "-p", " "], check=True, timeout=10)
        released = True
        monitor(node, nominal, SETTLE_SECONDS)
        xyz, rpy = pose()
        print(f"Settled pose: xyz={xyz}; rpy={rpy}", flush=True)
        if not .30 <= xyz[2] <= .40:
            raise RuntimeError(f"Robot has not reached unsupported standing height: {xyz[2]:.4f}")
        verify_feet()
        summary = monitor(node, nominal, args.duration, accepted=True, report_dir=args.report_dir)
        verify_feet()
        summary.update({
            "status": "pass",
            "contact_windows": ["start", "midpoint", "end"] if args.duration == 60 else ["start", "end"],
            "feet_contact_observed": list(LEGS),
            "platform": platform.platform(),
            "visible_logical_cpus": os.cpu_count(),
        })
        if args.report_dir is not None:
            (args.report_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        marker = "short standing trial" if args.duration == 10 else "60-second standing trial"
        print(f"PASS: RadScout unassisted {marker}.", flush=True)
        return 0
    except (RuntimeError, subprocess.SubprocessError, ValueError) as exc:
        print(f"FAIL: {exc}", flush=True)
        if args.report_dir is not None:
            (args.report_dir / "failure.json").write_text(json.dumps({"status": "fail", "reason": str(exc)}) + "\n")
        if released:
            # This is a simulation pause on failure, not a hardware stop.
            try:
                subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/control",
                                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                                "--timeout", "3000", "--req", "pause: true"], timeout=5, check=False)
            except subprocess.SubprocessError:
                pass
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
