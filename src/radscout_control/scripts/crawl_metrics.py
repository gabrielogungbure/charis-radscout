"""Track action feedback in joint space and FK-estimated foot space."""
import csv
import math
from pathlib import Path

from leg_kinematics import LEGS, JOINTS

FIELDS = ("sim_stamp_s", "max_joint_error_rad", "max_foot_error_m") + tuple(
    f"{leg}_{frame}_{axis}_m" for leg in LEGS for frame in ("desired", "measured_fk") for axis in ("x", "y", "z")
) + tuple(f"measured_{name}_rad" for name in JOINTS)


class CrawlTracker:
    def __init__(self, geometries, nominal, path=None):
        self.geometries = geometries
        self.nominal_feet = {leg: g.forward([nominal[n] for n in g.names])
                             for leg, g in geometries.items()}
        self.path = Path(path) if path else None
        if self.path:
            with self.path.open("w", newline="") as f:
                csv.DictWriter(f, fieldnames=FIELDS).writeheader()
        self.stamps = []
        self.joint_error = 0.
        self.foot_error = 0.
        self.x_min = {leg: math.inf for leg in LEGS}
        self.x_max = {leg: -math.inf for leg in LEGS}
        self.lift_max = {leg: -math.inf for leg in LEGS}
        self.raised = {leg: False for leg in LEGS}
        self.lifts = {leg: 0 for leg in LEGS}

    def record(self, stamp, names, desired, measured):
        if len(names) != 12 or set(names) != set(JOINTS) or len(desired) != 12 or len(measured) != 12:
            raise ValueError("Missing twelve-joint trajectory feedback")
        if not all(math.isfinite(v) for v in (stamp, *desired, *measured)):
            raise ValueError("Nonfinite trajectory feedback")
        if self.stamps and stamp < self.stamps[-1]:
            raise ValueError("Simulation time went backwards")
        if self.stamps and stamp == self.stamps[-1]:
            return
        desired = dict(zip(names, desired))
        measured = dict(zip(names, measured))
        joint_error = max(abs(desired[n]-measured[n]) for n in JOINTS)
        foot_error = 0.
        row = {"sim_stamp_s": stamp, "max_joint_error_rad": joint_error}
        for leg, g in self.geometries.items():
            q_des = g.check_angles([desired[n] for n in g.names], tolerance=1e-6)
            q_act = g.check_angles([measured[n] for n in g.names], tolerance=.02)
            wanted, actual = g.forward(q_des), g.forward(q_act)
            foot_error = max(foot_error, math.dist(wanted, actual))
            self.x_min[leg] = min(self.x_min[leg], actual[0])
            self.x_max[leg] = max(self.x_max[leg], actual[0])
            rise = actual[2] - self.nominal_feet[leg][2]
            self.lift_max[leg] = max(self.lift_max[leg], rise)
            if not self.raised[leg] and rise >= .020:
                self.raised[leg] = True
                self.lifts[leg] += 1
            elif self.raised[leg] and rise <= .010:
                self.raised[leg] = False
            for frame, point in (("desired", wanted), ("measured_fk", actual)):
                for axis, value in zip(("x", "y", "z"), point):
                    row[f"{leg}_{frame}_{axis}_m"] = value
        row["max_foot_error_m"] = foot_error
        row.update({f"measured_{name}_rad": measured[name] for name in JOINTS})
        self.stamps.append(stamp)
        self.joint_error = max(self.joint_error, joint_error)
        self.foot_error = max(self.foot_error, foot_error)
        if self.path:
            with self.path.open("a", newline="") as f:
                csv.DictWriter(f, fieldnames=FIELDS).writerow(row)
        # Bound tracking during the rehearsal. These are provisional sim limits.
        if joint_error > .15 or foot_error > .045:
            raise ValueError(f"Tracking limit exceeded: {joint_error:.4f} rad, {foot_error:.4f} m")

    def summary(self, cycles):
        if len(self.stamps) < 80:
            raise ValueError(f"Insufficient feedback records: {len(self.stamps)}")
        span = self.stamps[-1] - self.stamps[0]
        gap = max(b-a for a,b in zip(self.stamps, self.stamps[1:]))
        if span < 12 or gap > .8:
            raise ValueError(f"Inadequate time coverage: span={span:.3f}, gap={gap:.3f}")
        legs = {}
        for leg in LEGS:
            sweep = self.x_max[leg] - self.x_min[leg]
            lift = self.lift_max[leg]
            if (sweep < .055 or lift < .025 or self.lifts[leg] != cycles or self.raised[leg]):
                raise ValueError(f"{leg}: incomplete measured cycles: stroke {sweep:.4f}, "
                                 f"lift {lift:.4f}, count {self.lifts[leg]}, raised {self.raised[leg]}")
            legs[leg] = {"fk_sweep_m": sweep, "fk_peak_lift_m": lift, "observed_lifts": self.lifts[leg]}
        return {"feedback_records": len(self.stamps), "feedback_span_sim_s": span,
                "max_feedback_gap_sim_s": gap, "max_measured_joint_tracking_error_rad": self.joint_error,
                "max_fk_foot_tracking_error_m": self.foot_error, "feet": legs}
