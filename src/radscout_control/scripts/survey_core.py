"""Deterministic, dimensionless synthetic survey of verified simulated endpoints."""
import csv
import math
from pathlib import Path

FRAME="radscout_sim_world"
SOURCE_XY_M=(.35,0.)
FIELD_SIGMA_M=.18
BACKGROUND=.05
HIGH_INDEX=.60


def field_index(x,y):
    """Illustrative scalar field only; not a radiation transport or dose model."""
    if not all(map(math.isfinite,(x,y))):
        raise ValueError("Nonfinite survey position")
    return BACKGROUND+math.exp(-((x-SOURCE_XY_M[0])**2+(y-SOURCE_XY_M[1])**2)/(2*FIELD_SIGMA_M**2))


class SurveyRecorder:
    fields=("sample_index","cycle","sim_stamp_ns","frame","x_m","y_m","z_m","pose_x_m","pose_y_m","pose_z_m","synthetic_index","band")
    def __init__(self,path):
        self.path=Path(path)
        self.rows=[]
        self.last_stamp=-1
        try:
            with self.path.open("x",newline="") as f:
                csv.DictWriter(f,fieldnames=self.fields).writeheader()
        except OSError as exc:
            raise RuntimeError(f"Cannot create fresh survey log: {exc}") from exc

    def record(self,cycle,stamp_ns,native_xyz,pose_xyz):
        if type(cycle)!=int or cycle!=len(self.rows) or type(stamp_ns)!=int or stamp_ns<=self.last_stamp or stamp_ns<0:
            raise RuntimeError("Survey requires ordered completed-cycle IDs and advancing simulator stamps")
        if len(native_xyz)!=3 or len(pose_xyz)!=3 or not all(map(math.isfinite,(*native_xyz,*pose_xyz))):
            raise RuntimeError("Invalid survey endpoint pose")
        if not .33<=native_xyz[2]<=.39 or math.dist(native_xyz,pose_xyz)>.015:
            raise RuntimeError("Survey endpoint is not corroborated by fresh body pose")
        x,y,z=native_xyz
        value=field_index(x,y)
        row=dict(sample_index=cycle+1,cycle=cycle,sim_stamp_ns=stamp_ns,frame=FRAME,
                 x_m=x,y_m=y,z_m=z,pose_x_m=pose_xyz[0],pose_y_m=pose_xyz[1],pose_z_m=pose_xyz[2],
                 synthetic_index=value,band="HIGH" if value>=HIGH_INDEX else "BACKGROUND")
        try:
            with self.path.open("a",newline="") as f:
                csv.DictWriter(f,fieldnames=self.fields).writerow(row)
        except OSError as exc:
            raise RuntimeError(f"Survey evidence write failed: {exc}") from exc
        self.rows.append(row);self.last_stamp=stamp_ns
        return row

    def snapshot(self):
        rows=tuple(self.rows)  # consistent snapshot for telemetry thread
        return {"mode":"synthetic_relative_index","samples":len(rows),
                "latest":rows[-1] if rows else None,
                "peak_index":max((r["synthetic_index"] for r in rows),default=None),
                "points":[[r["x_m"],r["y_m"],r["synthetic_index"]] for r in rows[-500:]],
                "csv_path":str(self.path.resolve())}
