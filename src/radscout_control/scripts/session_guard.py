"""Linux-only launch isolation for the reserved RadScout simulation domains."""
import fcntl
import os
from pathlib import Path
import stat

_LOCKS = []


def conflicts(proc, domain, partition, uid):
    """Identify live local simulator/controller processes in this reserved namespace.

    Never signal a process discovered here. Ignore other Gazebo partitions, ROS
    domains, other users and exited/zombie processes.
    """
    result = []
    for entry in Path(proc).iterdir():
        if not entry.name.isdecimal() or int(entry.name) == os.getpid():
            continue
        try:
            if entry.stat().st_uid != uid:
                continue
            argv = [x.decode(errors="replace") for x in (entry / "cmdline").read_bytes().split(b"\0") if x]
            if not argv:  # kernel thread or zombie
                continue
            env = dict(x.split(b"=", 1) for x in (entry / "environ").read_bytes().split(b"\0") if b"=" in x)
        except (OSError, ValueError):
            continue  # process exited or is not inspectable
        names = {Path(x).name for x in argv[:3]}
        gz = ("gz sim" in " ".join(argv[:3]) or
              bool(names & {"gz-sim", "gz-sim-server", "managed_gazebo.py"}))
        ros = bool(names & {"robot_state_publisher", "parameter_bridge", "ros2_control_node"})
        if ((gz and (env.get(b"GZ_PARTITION") == partition.encode() or
                     env.get(b"ROS_DOMAIN_ID") == domain.encode())) or
            (ros and env.get(b"ROS_DOMAIN_ID") == domain.encode())):
            result.append((int(entry.name), argv[0]))
    return sorted(result)


def acquire(domain, partition, *, proc="/proc", lock_root="/tmp"):
    """Hold a per-user, per-domain flock for the lifetime of this launch process."""
    if (domain, partition) not in {("77", "radscout_fixture"), ("78", "radscout_standing")}:
        raise ValueError("Invalid RadScout simulation namespace")
    uid = os.getuid()
    directory = Path(lock_root) / f"radscout-launch-{uid}"
    directory.mkdir(mode=0o700, exist_ok=True)
    info = directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != uid or info.st_mode & 0o077:
        raise RuntimeError(f"Unsafe RadScout lock directory: {directory}")
    fd = os.open(directory / f"domain-{domain}.lock",
                 os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_CLOEXEC, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f"RADSCOUT STARTUP BLOCKED: another launch owns ROS domain {domain}. "
                               "Close it normally before retrying.") from exc
        found = conflicts(proc, domain, partition, uid)
        if found:
            details = ", ".join(f"PID {pid} ({name})" for pid, name in found)
            raise RuntimeError(f"RADSCOUT STARTUP BLOCKED: existing processes in domain {domain} "
                               f"or partition {partition}: {details}. "
                               "Close the old RadScout session or inspect and terminate only its listed PIDs.")
        print(f"PASS: exclusive RadScout launch; ROS domain {domain}, Gazebo partition {partition}.", flush=True)
    except BaseException:
        os.close(fd)
        raise
    _LOCKS.append(fd)  # release only at process exit, after launch shutdown
    return fd
