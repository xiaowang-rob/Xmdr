"""Offline unit tests for joint_scenarios.py (S1-S12)."""

from pathlib import Path
import json
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import joint_scenarios as js  # noqa: E402


class TestJointScenarios(unittest.TestCase):
    def test_s1_current_trigger(self):
        lim = js.SafetyLimits()
        backend = js.SimJointBackend(limits=lim, hard_stop_min_rad=-0.20, stall_mode=False)
        backend.connect()
        res = js.run_s1_hard_stop_homing(backend, lim)
        self.assertEqual(res.status, "PASS", res.detail)
        self.assertEqual(res.metrics["trigger"], "current")
        self.assertEqual(backend.state, 0)
        self.assertGreaterEqual(backend.release_count, 1)

    def test_s1_stall_trigger(self):
        lim = js.SafetyLimits(homing_stall_s=0.15)
        backend = js.SimJointBackend(limits=lim, hard_stop_min_rad=None, stall_mode=True)
        backend.connect()
        res = js.run_s1_hard_stop_homing(backend, lim)
        self.assertIn(res.status, ("PASS", "WARN"), res.detail)
        self.assertEqual(res.metrics["trigger"], "stall")
        self.assertEqual(backend.state, 0)

    def test_all_12_scenarios_sim_and_report(self):
        lim = js.SafetyLimits(soak_duration_s=0.4)
        backend = js.SimJointBackend(limits=lim)
        with tempfile.TemporaryDirectory() as tmp:
            results, folder = js.run_suite(
                backend, list(js.ALL_SCENARIOS), lim, report_root=Path(tmp), write_csv_traces=True
            )
            self.assertEqual(len(results), 12)
            for r in results:
                self.assertNotEqual(r.status, "FAIL", f"{r.scenario_id}: {r.detail}")
                self.assertTrue((folder / f"{r.scenario_id}.csv").is_file())
            self.assertTrue((folder / "summary.json").is_file())
            self.assertTrue((folder / "report.md").is_file())
            self.assertTrue((folder / "issues.md").is_file())
            summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(len(summary["scenarios"]), 12)
            self.assertIn(summary["overall"], ("PASS", "WARN"))

    def test_s6_steady_hold(self):
        class TransitionBackend(js.SimJointBackend):
            first_hold = True

            def send_target(self, mode, **kwargs):
                sample = super().send_target(mode, **kwargs)
                if mode == js.M.TORQUE and self.first_hold:
                    self.first_hold = False
                    sample.iq_a += 1.0
                return sample

        lim = js.SafetyLimits()
        backend = TransitionBackend(limits=lim)
        backend.connect()
        res = js.run_s6_constant_force_clamp(backend, lim)
        self.assertEqual(res.status, "PASS", res.detail)
        n = res.metrics["hold_samples"]
        self.assertGreater(n, 15)
        steady = [s.iq_a for s in res.samples[-n + 10:]]
        self.assertEqual(res.metrics["iq_avg_a"], round(sum(steady) / len(steady), 4))
        self.assertEqual(res.metrics["iq_ripple_a"], round(max(steady) - min(steady), 4))

    def test_s10_switch_targets(self):
        lim = js.SafetyLimits()
        backend = js.SimJointBackend(limits=lim)
        backend.connect()
        res = js.run_s10_hot_switch_chain(backend, lim)
        for start in (15, 30):
            target = js._clamp(res.samples[start - 1].pos_rad, lim.soft_min_rad, lim.soft_max_rad)
            for sample in res.samples[start:start + 15]:
                self.assertAlmostEqual(sample.cmd_val, target)

    def test_safety_limit_validation(self):
        with self.assertRaises(ValueError):
            js.SafetyLimits(max_current_a=25.0).validate()
        with self.assertRaises(ValueError):
            js.SafetyLimits(soft_min_rad=1.0, soft_max_rad=-1.0).validate()

    def test_live_motor_guard_and_can_double_gate(self):
        with self.assertRaises(SystemExit):
            js.parse_args(["--backend", "can"])
        with self.assertRaises(SystemExit):
            js.parse_args(["--backend", "can", "--allow-tx"])
        with self.assertRaises(SystemExit):
            js.parse_args(["--backend", "can", "--live-motor"])
        with self.assertRaises(SystemExit):
            js.parse_args(["--backend", "usb"])
        can = js.XHubCanJointBackend(allow_tx=True, live_motor=False)
        with self.assertRaises(PermissionError):
            can.enable(js.M.CURRENT)
        usb = js.UsbJointBackend(live_motor=False)
        with self.assertRaises(PermissionError):
            usb.connect()

    def test_release_guaranteed_on_exception(self):
        lim = js.SafetyLimits()
        backend = js.SimJointBackend(limits=lim)
        backend.fail_on_step = 3
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(RuntimeError):
                js.run_suite(backend, ["S7"], lim, report_root=Path(tmp))
        self.assertEqual(backend.state, 0)
        self.assertGreaterEqual(backend.release_count, 2)

    def test_s13_mit_trajectory(self):
        lim = js.SafetyLimits()
        backend = js.SimJointBackend(limits=lim)
        backend.connect()
        res = js.run_s13_mit_trajectory(backend, lim)
        self.assertIn(res.status, ("PASS", "WARN"), res.detail)
        self.assertEqual(res.scenario_id, "S13")
        self.assertEqual(backend.state, 0)
        self.assertGreaterEqual(backend.release_count, 1)

    def test_cli_help_and_dry_run(self):
        py = sys.executable
        script = str(HERE / "joint_scenarios.py")
        help_res = subprocess.run([py, "-B", script, "--help"], capture_output=True, text=True, check=True)
        self.assertIn("--live-motor", help_res.stdout)
        with tempfile.TemporaryDirectory() as tmp:
            run_res = subprocess.run(
                [py, "-B", script, "--dry-run", "--scenarios", "S1,S3,S4,S11", "--duration-s", "0.2", "--report-root", tmp],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertIn("REPORT:", run_res.stdout)
            reports = list(Path(tmp).glob("*_joint_sim/summary.json"))
            self.assertEqual(len(reports), 1)


if __name__ == "__main__":
    unittest.main()
