"""Survey output must come from ordered, corroborated actual simulation endpoints."""
import csv
import math
from pathlib import Path
import tempfile
import unittest
import test_quasistatic_step as _fixtures
from survey_core import SurveyRecorder, field_index, FRAME, SOURCE_XY_M

class SurveyTests(unittest.TestCase):
    def test_known_field_and_monotonic_approach(self):
        self.assertLess(field_index(0,0),field_index(.1,0))
        self.assertLess(field_index(.1,0),field_index(.25,0))
        self.assertAlmostEqual(field_index(*SOURCE_XY_M),1.05)
        with self.assertRaises(ValueError):field_index(float("nan"),0.)

    def test_csv_snapshot_and_native_pose_evidence(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"survey.csv";r=SurveyRecorder(p)
            for i in range(4):
                xyz=(.085*i,0.,.359)
                row=r.record(i,1000+i,xyz,(xyz[0]+.001,*xyz[1:]))
                self.assertEqual(row["sample_index"],i+1)
                self.assertEqual(row["frame"],FRAME)
            s=r.snapshot()
            self.assertEqual(s["samples"],4)
            self.assertEqual(s["peak_index"],s["latest"]["synthetic_index"])
            with p.open() as f:rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),4)
            self.assertAlmostEqual(float(rows[-1]["x_m"]),.255)
            self.assertAlmostEqual(float(rows[-1]["synthetic_index"]),field_index(.255,0))
            with self.assertRaises(RuntimeError):SurveyRecorder(p)

    def test_reject_stale_pose_out_of_order_and_drift(self):
        with tempfile.TemporaryDirectory() as tmp:
            r=SurveyRecorder(Path(tmp)/"survey.csv")
            xyz=(0.,0.,.359)
            r.record(0,1000,xyz,xyz)
            for args in ((2,1001,xyz,xyz),(1,1000,xyz,xyz),(1,1001,xyz,(.03,0.,.359)),
                         (1,1001,(0.,0.,.435),(0.,0.,.435)),(1,1001,(math.nan,0.,.359),xyz)):
                with self.assertRaises(RuntimeError):r.record(*args)
            self.assertEqual(r.snapshot()["samples"],1)

if __name__=="__main__":unittest.main()
