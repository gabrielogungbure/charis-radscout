#!/usr/bin/env python3
"""Wait for isolated Gazebo world, verify pause, spawn, and verify entity."""
import argparse
from pathlib import Path
import re
import subprocess
import time

WORLD = "radscout_baseline"
MODEL = "radscout"
WORLD_STATS = f"/world/{WORLD}/stats"


def run(command, timeout=7):
    try:
        return subprocess.run(command, text=True, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None


def wait_for_services(deadline):
    while time.monotonic() < deadline:
        result = run(["gz", "service", "-l"], timeout=4)
        if result is not None and result.returncode == 0:
            services = set(result.stdout.split())
            if {f"/world/{WORLD}/create", f"/world/{WORLD}/control"} <= services:
                return
        time.sleep(.5)
    raise RuntimeError(f"Timed out waiting for {WORLD} create/control services")


def paused_stats(deadline):
    while time.monotonic() < deadline:
        topics = run(["gz", "topic", "-l"], timeout=4)
        if topics is None or topics.returncode != 0:
            time.sleep(.5)
            continue
        names = set(topics.stdout.split())
        topic = WORLD_STATS if WORLD_STATS in names else "/stats" if "/stats" in names else None
        if topic is None:
            time.sleep(.5)
            continue
        result = run(["gz", "topic", "--echo", "--topic", topic, "-n", "1"], timeout=6)
        if result is not None and result.returncode == 0:
            if re.search(r"(?m)^\s*paused:\s*true\s*$", result.stdout):
                return result.stdout
            if "sim_time" in result.stdout or "iterations" in result.stdout:
                raise RuntimeError("World stats did not report paused=true. Import refused.")
        time.sleep(.5)
    raise RuntimeError("Could not confirm paused world stats")


def model_names():
    result = run(["gz", "model", "--list"], timeout=7)
    if result is None or result.returncode != 0:
        return None
    return {line.strip()[2:].strip() for line in result.stdout.splitlines()
            if line.strip().startswith("- ")}


def wait_for_models(deadline, required):
    while time.monotonic() < deadline:
        names = model_names()
        if names is not None and required <= names:
            return names
        time.sleep(.5)
    raise RuntimeError(f"Could not confirm models {sorted(required)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--file", type=Path, required=True)
    args = parser.parse_args()
    try:
        if not args.file.is_file():
            raise RuntimeError(f"URDF does not exist: {args.file}")
        wait_for_services(time.monotonic() + 60)
        paused_stats(time.monotonic() + 25)
        names = wait_for_models(time.monotonic() + 20, {"ground"})
        if MODEL in names:
            raise RuntimeError("A RadScout entity already exists; stop old simulator first.")
        print(f"World {WORLD} is paused; inserting unactuated model at z=0.48 m.", flush=True)
        result = run([
            "ros2", "run", "ros_gz_sim", "create",
            "-world", WORLD, "-file", str(args.file.resolve()),
            "-name", MODEL, "-x", "0", "-y", "0", "-z", "0.48",
        ], timeout=30)
        if result is None:
            raise RuntimeError("ros_gz_sim create timed out")
        print(result.stdout, end="", flush=True)
        print(result.stderr, end="", flush=True)
        if result.returncode != 0:
            raise RuntimeError(f"ros_gz_sim create exited {result.returncode}")
        wait_for_models(time.monotonic() + 30, {"ground", MODEL})
        stats = paused_stats(time.monotonic() + 20)
        print(stats, flush=True)
        print("PASS: RadScout entity present in paused baseline world.", flush=True)
        return 0
    except (RuntimeError, OSError) as exc:
        print(f"FAIL: {exc}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
