#!/usr/bin/env python3
"""Combine three independent successful 60-second standing trial summaries."""
import argparse
import csv
import json
import math
from pathlib import Path

TRIALS = ("01", "02", "03")
FIELDS = ("trial", "observed_sim_seconds", "wall_seconds", "pose_observations",
          "max_sample_gap_sim_s", "min_height_m", "max_height_m",
          "max_roll_pitch_rad", "max_abs_yaw_rad", "max_xy_drift_m", "max_joint_error_rad",
          "observed_realtime_factor", "host_mean_cpu_pct", "host_peak_used_memory_gib")


def validate_samples(folder, data):
    with (folder / "samples.csv").open(newline="") as stream:
        samples = list(csv.DictReader(stream))
    if len(samples) != data["pose_observations"]:
        raise ValueError(f"{folder.name}: sample count differs from summary")
    fields = ("sim_elapsed_s", "wall_elapsed_s", "x_m", "y_m", "z_m",
              "roll_rad", "pitch_rad", "yaw_rad", "max_joint_error_rad")
    rows = [{key: float(sample[key]) for key in fields} for sample in samples]
    if not rows or not all(math.isfinite(v) for row in rows for v in row.values()):
        raise ValueError(f"{folder.name}: invalid raw samples")
    sim = [0.0] + [row["sim_elapsed_s"] for row in rows]
    wall = [0.0] + [row["wall_elapsed_s"] for row in rows]
    gaps = [b - a for a, b in zip(sim, sim[1:])]
    if min(gaps) <= 0 or any(b <= a for a, b in zip(wall, wall[1:])):
        raise ValueError(f"{folder.name}: timestamps not advancing")
    recomputed = {
        "observed_sim_seconds": sim[-1],
        "wall_seconds": wall[-1],
        "max_sample_gap_sim_s": max(gaps),
        "min_height_m": min(row["z_m"] for row in rows),
        "max_height_m": max(row["z_m"] for row in rows),
        "max_roll_pitch_rad": max(max(abs(row["roll_rad"]), abs(row["pitch_rad"])) for row in rows),
        "max_abs_yaw_rad": max(abs(row["yaw_rad"]) for row in rows),
        "max_xy_drift_m": max(math.hypot(row["x_m"], row["y_m"]) for row in rows),
        "max_joint_error_rad": max(row["max_joint_error_rad"] for row in rows),
        "observed_realtime_factor": sim[-1] / wall[-1],
    }
    if any(not math.isclose(value, data[key], rel_tol=1e-9, abs_tol=1e-9)
           for key, value in recomputed.items()):
        raise ValueError(f"{folder.name}: raw samples disagree with summary")


def read_trials(root):
    rows = []
    for trial in TRIALS:
        folder = root / f"trial_{trial}"
        data = json.loads((folder / "summary.json").read_text())
        if (folder / "failure.json").exists() or not (folder / "samples.csv").is_file():
            raise ValueError(f"Trial {trial}: incomplete or failed evidence")
        if (data["status"] != "pass" or data["requested_sim_seconds"] != 60
                or data["observed_sim_seconds"] < 60 or data["pose_observations"] < 42
                or data["max_sample_gap_sim_s"] > 3
                or data["contact_windows"] != ["start", "midpoint", "end"]
                or set(data["feet_contact_observed"]) != {"fl", "fr", "rl", "rr"}):
            raise ValueError(f"Trial {trial}: acceptance evidence invalid")
        for field in FIELDS[1:-2]:
            if not math.isfinite(data[field]):
                raise ValueError(f"Trial {trial}: non-finite {field}")
        if (not .30 <= data["min_height_m"] <= data["max_height_m"] <= .40
            or not 0 <= data["max_roll_pitch_rad"] <= .12
            or not 0 <= data["max_abs_yaw_rad"] <= .12
            or not 0 <= data["max_xy_drift_m"] <= .08
            or not 0 <= data["max_joint_error_rad"] <= .12
            or data["wall_seconds"] <= 0 or data["observed_realtime_factor"] <= 0):
            raise ValueError(f"Trial {trial}: standing metric out of range")
        validate_samples(folder, data)
        rows.append({"trial": trial, **{k: data.get(k) for k in FIELDS[1:]}})
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        rows = read_trials(args.directory)
    except (OSError, ValueError, KeyError) as exc:
        print(f"FAIL: repeatability evidence: {exc}")
        return 1
    target = args.directory / "repeatability.csv"
    with target.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    for row in rows:
        print(f"Trial {row['trial']}: PASS; {row['observed_sim_seconds']:.2f} sim s; "
              f"{row['pose_observations']} samples; "
              f"height={row['min_height_m']:.4f}..{row['max_height_m']:.4f} m; "
              f"max joint error={row['max_joint_error_rad']:.4f} rad; "
              f"RTF={row['observed_realtime_factor']:.3f}")
    print("PASS: RadScout three independent 60-second standing trials.")
    print(f"Summary: {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
