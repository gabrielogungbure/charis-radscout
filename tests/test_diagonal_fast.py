"""Faster four-foot transfers retain the exact accepted two-foot motions."""
import math
import json
import tempfile
from pathlib import Path
import unittest
import test_quasistatic_step as fixtures
from diagonal_core import (plan_diagonal, FORWARD_STEP_M, FAST_RECOVERY_S,
    BASE_TRANSFER_S, MAX_JOINT_SPEED, fast_timing_result, BASELINE_ACTIVE_SIM_S,
    BASELINE_SPEED_MPS, REPEATED_CYCLES, PAIRS, load_standard_baseline, measured_timing)
from test_diagonal_repeated import endpoint, trials


class FastDiagonalTests(unittest.TestCase):
    def test_swing_trajectory_is_unchanged_and_four_foot_moves_are_faster(self):
        f=fixtures.StepTests();f.setUp()
        old=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,repeated=True)
        new=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,repeated=True,fast=True)
        for a,b in zip(old,new):
            self.assertEqual((a.kind,a.body,a.feet,a.points[-1][1]),(b.kind,b.body,b.feet,b.points[-1][1]))
            if b.kind=="centre":
                self.assertEqual(a.points[-1][0],BASE_TRANSFER_S)
                self.assertEqual(b.points[-1][0],FAST_RECOVERY_S)
                self.assertGreaterEqual(b.min_four_foot_margin_m,.025)
            else:
                self.assertEqual(a,b)
            self.assertLessEqual(b.peak_joint_rad_s,MAX_JOINT_SPEED)
        with self.assertRaises(ValueError):
            plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,fast=True)

    def rows(self,dt=8.8,increment=.0224):
        rows=trials([endpoint(i*increment) for i in range(REPEATED_CYCLES+1)])
        for row in rows:row.update(active_sim_s=dt,active_wall_s=dt+.1)
        return rows

    def test_actual_measured_speed_and_time(self):
        result=fast_timing_result(self.rows())
        self.assertAlmostEqual(result["active_sim_s"],26.4)
        self.assertAlmostEqual(result["verified_avg_forward_mps"],.0672/26.4)
        self.assertGreaterEqual(result["time_reduction_fraction"],.15)
        self.assertGreaterEqual(result["speed_gain_fraction"],.15)

    def test_nominal_or_in_place_motion_does_not_qualify(self):
        for rows in (self.rows(BASELINE_ACTIVE_SIM_S/3),self.rows(8.8,0.),self.rows(8.8,.013),self.rows(0.),self.rows(float("nan")),self.rows(4.)):
            with self.assertRaises(RuntimeError):fast_timing_result(rows)

    def test_missing_or_reordered_cycles_do_not_qualify(self):
        rows=self.rows()
        for invalid in (rows[:2],rows[::-1]):
            with self.assertRaises(RuntimeError):fast_timing_result(invalid)

    def baseline_fixture(self, directory):
        rows=self.rows(37.82/3,.068049/3)
        timing=measured_timing(rows,recovery_s=BASE_TRANSFER_S)
        f=fixtures.StepTests();f.setUp()
        stages=plan_diagonal(f.g,f.m,f.nominal,FORWARD_STEP_M,repeated=True)
        plan=[{**{k:getattr(s,k) for k in ("label","swing","support","body","feet")},"duration_s":s.points[-1][0]} for s in stages]
        summary={"status":"pass","scope":"unsupported three-cycle forward diagonal step; not dynamic trot",
                 "contact_source":"ros_stream","pose_stream":{"error":None},"completed_cycles":3,
                 "initial_hold":{"duration_s":10.},"final_hold":{"duration_s":10.04},
                 "cycles":rows,"native_forward_m":.068049,"native_lateral_m":0.,
                 "native_height_change_m":0.,"native_heading_change_rad":0.,
                 "diagonal_lifts":[{"cycle":i,"lifted":p,"hold_sim_s":.2,"observations":6,
                     "min_clearance_m":.017,"max_com_line_error_m":.002,"max_support_drift_m":.003}
                     for i in range(1,4) for p in PAIRS],
                 "placements":[{"cycle":i,"pair":p,"advance_m":dict.fromkeys(p,.022),
                     "lateral_m":dict.fromkeys(p,.001),"support_drift_m":.002}
                     for i in range(1,4) for p in PAIRS],**timing}
        report=directory/"summary.json"
        report.write_text(json.dumps(summary))
        (directory/"plan.json").write_text(json.dumps({"cycles":3,"planned_travel_m":.06,"relative_cycle":plan}))
        (directory/"cleanup.json").write_text(json.dumps({"status":"pass","monitor_worker_joined":True}))
        (directory/"cycles.jsonl").write_text("".join(json.dumps(row)+"\n" for row in rows))
        return report,summary,plan

    def test_local_baseline_passes_observed_gui_timing_without_relaxing_ci(self):
        with tempfile.TemporaryDirectory() as tmp:
            report,_,plan=self.baseline_fixture(Path(tmp))
            base=load_standard_baseline(report,expected_plan=plan)
            self.assertAlmostEqual(base["active_sim_s"],37.82)
            rows=self.rows(31.08/3,.0681/3)
            with self.assertRaises(RuntimeError):fast_timing_result(rows)
            local=fast_timing_result(rows,baseline=base)
            self.assertEqual(local["performance_status"],"pass")
            self.assertAlmostEqual(local["time_reduction_fraction"],.1782125859)
            self.assertAlmostEqual(local["speed_gain_fraction"],.2177717045)
            self.assertAlmostEqual(local["max_fast_active_sim_s"],32.147)
            self.assertEqual(local["baseline"]["summary_sha256"],base["summary_sha256"])
            failed=fast_timing_result(rows,require_pass=False)
            self.assertEqual(failed["performance_status"],"fail")
            self.assertIsNotNone(failed["performance_failure_reason"])
            with self.assertRaises(RuntimeError):
                fast_timing_result(self.rows(35./3,.0681/3),baseline=base)

    def test_failed_or_inconsistent_baseline_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            report,summary,plan=self.baseline_fixture(Path(tmp))
            for change in ({"status":"fail"},{"scope":"unsupported faster three-cycle forward diagonal step; not dynamic trot"},
                           {"active_sim_s":100.},{"verified_avg_forward_mps":.0001},{"completed_cycles":2},
                           {"final_hold":{"duration_s":9.}},{"diagonal_lifts":[]},{"placements":[]}):
                report.write_text(json.dumps({**summary,**change}))
                with self.assertRaises(RuntimeError):load_standard_baseline(report)
            report.write_text(json.dumps(summary))
            with self.assertRaises(RuntimeError):
                load_standard_baseline(report,expected_plan=[{**plan[0],"body":[999,0,0]},*plan[1:]])
            (report.parent/"failure.json").write_text("{}")
            with self.assertRaises(RuntimeError):load_standard_baseline(report)
            (report.parent/"failure.json").unlink()
            (report.parent/"cleanup.json").write_text('{"status":"fail"}')
            with self.assertRaises(RuntimeError):load_standard_baseline(report)
