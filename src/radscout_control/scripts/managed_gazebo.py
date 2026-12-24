#!/usr/bin/env python3
"""Own one Gazebo subprocess session; bounded shutdown of only its process group."""
import os
import signal
import subprocess
import sys
import time


def group_exists(group):
    try:
        os.killpg(group, 0)
        return True
    except ProcessLookupError:
        return False


def shutdown(child):
    """Gazebo's Ruby launcher can exit before the server/GUI. Drain the group."""
    group = child.pid
    for sig, wait in ((signal.SIGINT, 2.), (signal.SIGTERM, 1.), (signal.SIGKILL, .5)):
        child.poll()  # reap the direct child promptly
        if not group_exists(group):
            break
        try:
            os.killpg(group, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            child.poll()
            if not group_exists(group):
                break
            time.sleep(.05)
        if not group_exists(group):
            break
    try:
        child.wait(timeout=.5)
    except subprocess.TimeoutExpired:
        print("WARNING: Gazebo launcher did not exit after group termination.", flush=True)


def main(command):
    if not command:
        raise ValueError("Expected Gazebo command")
    requested = None

    def stop(signum, _frame):
        nonlocal requested
        requested = signum

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    if requested:
        return 128 + requested
    child = subprocess.Popen(command, start_new_session=True)
    try:
        while requested is None and child.poll() is None:
            time.sleep(.05)
        return 0 if requested is not None else child.returncode
    finally:
        shutdown(child)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
