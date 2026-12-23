"""Pure, testable sampled stability and performance metrics for standing trials."""

import csv
import math
from pathlib import Path
import statistics

FIELDS = (
    "sim_elapsed_s", "wall_elapsed_s", "x_m", "y_m", "z_m",
    "roll_rad", "pitch_rad", "yaw_rad", "max_joint_error_rad",
    "host_used_memory_gib",
)


def host_snapshot():
    """Whole visible Linux host counters; not Gazebo-process telemetry."""
    try:
        values = [int(v) for v in Path("/proc/stat").read_text().splitlines()[0].split()[1:9]]
        if len(values) != 8:
            raise ValueError("short CPU counters")
        total = sum(values)
        idle = values[3] + values[4]
        memory = {}
        for line in Path("/proc/meminfo").read_text().splitlines():
            key, _, value = line.partition(":")
            if key in ("MemTotal", "MemAvailable"):
                memory[key] = int(value.split()[0])
        used_gib = (memory["MemTotal"] - memory["MemAvailable"]) / (1024 ** 2)
        return total, idle, used_gib
    except (OSError, ValueError, IndexError, KeyError):
        return None, None, None


class StandingRecorder:
    """Use the sampled ROS simulation clock and monotonic wall timestamps."""

    def __init__(self, requested_seconds, output_dir=None):
        self.seconds = requested_seconds
        self.rows = []
        self.host_start = host_snapshot()
        self.host_last = self.host_start
        self.path = Path(output_dir) / "samples.csv" if output_dir is not None else None
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("w", newline="") as f:
                csv.DictWriter(f, fieldnames=FIELDS).writeheader()

    def record(self, sim_elapsed, wall_elapsed, xyz, rpy, error):
        if not all(math.isfinite(v) for v in (sim_elapsed, wall_elapsed, *xyz, *rpy, error)):
            raise ValueError("Non-finite standing measurement")
        if sim_elapsed <= (self.rows[-1]["sim_elapsed_s"] if self.rows else 0.0):
            raise ValueError("Standing samples must advance in simulation time")
        if wall_elapsed <= (self.rows[-1]["wall_elapsed_s"] if self.rows else 0.0):
            raise ValueError("Standing samples must advance in wall time")
        self.host_last = host_snapshot()
        row = dict(zip(FIELDS, (sim_elapsed, wall_elapsed, *xyz, *rpy, error, self.host_last[2])))
        self.rows.append(row)
        if self.path:
            with self.path.open("a", newline="") as f:
                csv.DictWriter(f, fieldnames=FIELDS).writerow(row)

    def summary(self):
        if not self.rows:
            raise ValueError("No standing measurements")
        elapsed = self.rows[-1]["sim_elapsed_s"]
        wall = self.rows[-1]["wall_elapsed_s"]
        minimum = max(8, math.ceil(.7 * self.seconds))
        stamps = [0.0] + [r["sim_elapsed_s"] for r in self.rows]
        max_gap = max(b - a for a, b in zip(stamps, stamps[1:]))
        if elapsed < self.seconds or len(self.rows) < minimum or max_gap > 3.0:
            raise ValueError(f"Insufficient standing coverage: elapsed={elapsed:.3f}, "
                             f"samples={len(self.rows)}, max_gap={max_gap:.3f}s")
        heights = [r["z_m"] for r in self.rows]
        roll_pitch = max(max(abs(r["roll_rad"]), abs(r["pitch_rad"])) for r in self.rows)
        yaw = max(abs(r["yaw_rad"]) for r in self.rows)
        drift = max(math.hypot(r["x_m"], r["y_m"]) for r in self.rows)
        joint_error = max(r["max_joint_error_rad"] for r in self.rows)
        if (min(heights) < .30 or max(heights) > .40 or roll_pitch > .12 or
                yaw > .12 or drift > .08 or joint_error > .12):
            raise ValueError("Standing samples exceed acceptance limits")
        start_total, start_idle, _ = self.host_start
        end_total, end_idle, _ = self.host_last
        cpu_pct = None
        if start_total is not None and end_total is not None and end_total > start_total:
            total_delta = end_total - start_total
            idle_delta = end_idle - start_idle
            if 0 <= idle_delta <= total_delta:
                cpu_pct = 100 * (1 - idle_delta / total_delta)
        memory = [r["host_used_memory_gib"] for r in self.rows if r["host_used_memory_gib"] is not None]
        return {
            "requested_sim_seconds": self.seconds,
            "observed_sim_seconds": elapsed,
            "wall_seconds": wall,
            "pose_observations": len(self.rows),
            "max_sample_gap_sim_s": max_gap,
            "mean_height_m": statistics.fmean(heights),
            "min_height_m": min(heights),
            "max_height_m": max(heights),
            "max_roll_pitch_rad": roll_pitch,
            "max_abs_yaw_rad": yaw,
            "max_xy_drift_m": drift,
            "max_joint_error_rad": joint_error,
            "observed_realtime_factor": elapsed / wall,
            "host_mean_cpu_pct": cpu_pct,
            "host_peak_used_memory_gib": max(memory) if memory else None,
        }
