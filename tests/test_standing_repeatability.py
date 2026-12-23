"""Exercise trial evidence, timing coverage, stability limits and aggregation."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/radscout_control/scripts"))
sys.path.insert(0, str(ROOT / "scripts"))
from standing_metrics import StandingRecorder
from summarise_standing import read_trials, TRIALS


class RepeatabilityTests(unittest.TestCase):
    def recorder(self, directory=None, height=.3594, gap=1):
        recorder = StandingRecorder(60, directory)
        for i in range(gap, 61, gap):
            recorder.record(i, i / .8, (0, 0, height), (0, 0, 0), .002)
        return recorder

    def test_60_seconds_and_csv(self):
        with tempfile.TemporaryDirectory() as directory:
            result = self.recorder(directory).summary()
            self.assertEqual(result["observed_sim_seconds"], 60)
            self.assertEqual(result["pose_observations"], 60)
            self.assertAlmostEqual(result["observed_realtime_factor"], .8)
            self.assertAlmostEqual(result["max_sample_gap_sim_s"], 1)
            self.assertEqual(len((Path(directory) / "samples.csv").read_text().splitlines()), 61)

    def test_missing_samples_and_duration_rejected(self):
        with self.assertRaisesRegex(ValueError, "Insufficient standing coverage"):
            self.recorder(gap=5).summary()
        recorder = StandingRecorder(60)
        for i in range(1, 60):
            recorder.record(i, i, (0, 0, .36), (0, 0, 0), 0)
        with self.assertRaisesRegex(ValueError, "Insufficient standing coverage"):
            recorder.summary()

    def test_height_and_yaw_limits(self):
        with self.assertRaisesRegex(ValueError, "exceed"):
            self.recorder(height=.435).summary()
        recorder = StandingRecorder(60)
        for i in range(1, 61):
            recorder.record(i, i, (0, 0, .36), (0, 0, .15), 0)
        with self.assertRaisesRegex(ValueError, "exceed"):
            recorder.summary()

    def test_nonfinite_and_nonadvancing(self):
        recorder = StandingRecorder(60)
        recorder.record(1, 1, (0, 0, .36), (0, 0, 0), 0)
        with self.assertRaises(ValueError):
            recorder.record(1, 2, (0, 0, .36), (0, 0, 0), 0)
        with self.assertRaises(ValueError):
            recorder.record(2, 2, (0, 0, float("nan")), (0, 0, 0), 0)

    def test_aggregator_requires_three_complete_passes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for trial in TRIALS:
                folder = root / f"trial_{trial}"
                data = self.recorder(folder).summary()
                data.update(status="pass", contact_windows=["start", "midpoint", "end"],
                            feet_contact_observed=["fl", "fr", "rl", "rr"])
                (folder / "summary.json").write_text(json.dumps(data))
            self.assertEqual(len(read_trials(root)), 3)
            csv_path = root / "trial_02" / "samples.csv"
            original = csv_path.read_text()
            csv_path.write_text(original.replace(",0.3594,", ",0.2,", 1))
            with self.assertRaisesRegex(ValueError, "raw samples disagree"):
                read_trials(root)
            csv_path.write_text(original)
            (root / "trial_03" / "failure.json").write_text('{"status":"fail"}')
            with self.assertRaisesRegex(ValueError, "failed evidence"):
                read_trials(root)
