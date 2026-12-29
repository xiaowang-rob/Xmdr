"""Offline-only GUI acceptance, including failure injection at the send button."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
SOFTWARE = Path(__file__).resolve().parents[1]
if str(SOFTWARE) not in sys.path:
    sys.path.insert(0, str(SOFTWARE))

from bench_suite import BenchReportWriter, load_motor_profile, save_motor_profile_template
from bench_suite.gui_operator_suite import (
    C, M, MODES, GuardedSerial, Operator, SerialService, StatefulMockSerial, parse_args,
)


def summary(folder):
    return json.loads((folder / "summary.json").read_text(encoding="utf-8"))


class GuiBenchTests(unittest.TestCase):
    def test_motor_profiles(self):
        large, small = map(load_motor_profile, ("m3508", "m2006"))
        self.assertEqual((large.pole_pairs, large.rated_current_a, large.max_current_a,
                          large.cal_current_a, large.vbus_nominal_v), (7, 20, 40, 10, 24))
        self.assertEqual((small.pole_pairs, small.rated_current_a, small.max_current_a,
                          small.cal_current_a), (7, 3, 5, 1))
        limits = {k: v for k, v in vars(large).items() if k.startswith("safe_")}
        self.assertEqual(list(limits.values()), [8, 15, .5, .05, 10, .5, .2, .02, 1])
        self.assertTrue(all(0 < getattr(small, k) < v for k, v in limits.items()))
        self.assertEqual(len(large.scenarios), 12)
        self.assertLess(large.scenarios["S1"]["homing_vel_rad_s"], 0)
        with TemporaryDirectory() as root:
            path = Path(root) / "profile.json"
            save_motor_profile_template(path)
            self.assertEqual(large, load_motor_profile(str(path)))
            obj = json.loads(path.read_text(encoding="utf-8"))
            for key, bad in (("safe_current_a", .6), ("safe_mit_kp", -1),
                             ("safe_speed_rad_s", float("nan")), ("pole_pairs", 0),
                             ("safe_openloop_duty_pct", 101), ("max_current_a", 2)):
                with self.subTest(key=key), self.assertRaises(ValueError):
                    path.write_text(json.dumps(dict(obj, **{key: bad})), encoding="utf-8")
                    load_motor_profile(str(path))

    def test_report_writer(self):
        with TemporaryDirectory() as root:
            writer = BenchReportWriter("test", output_root=root)
            writer.record_step("U0-1", "握手", "U0", "WARN", .01, metrics={"count": 1})
            writer.record_issue("WARN", "U0", "版本", "未知版本", "日志", "复核")
            path = writer.write_csv("scope.csv", ["通道"], [[1]])
            folder = writer.finalize({"test": True})
            self.assertTrue(path.read_bytes().startswith(b"\xef\xbb\xbf"))
            self.assertIn("握手", (folder / "report.md").read_text(encoding="utf-8"))
            self.assertIn("未知版本", (folder / "issues.md").read_text(encoding="utf-8"))
            self.assertEqual(summary(folder)["steps"][0]["metrics"]["count"], 1)
            self.assertFalse(list(folder.glob("*.tmp")))
            self.assertNotEqual(folder, BenchReportWriter("test", root).run_dir)

    def test_dry_run_full_u0_to_u3(self):
        with TemporaryDirectory() as root, patch.object(SerialService, "request_scan") as scan, \
                patch.object(SerialService, "connect_to") as connect:
            op = Operator(parse_args(["--report-root", root]))
            self.assertEqual(op.run(), 0)
            scan.assert_not_called()
            connect.assert_not_called()
            self.assertIsInstance(op.serial, StatefulMockSerial)
            folder = op.report.run_dir
            result = summary(folder)
            self.assertFalse(result["issues"])
            steps = result["steps"]
            self.assertEqual(set(s["stage"] for s in steps), {"U0", "U1", "U2", "U3"})
            self.assertEqual(steps[0]["metrics"]["modes"], MODES)
            self.assertGreater(result["metadata"]["controls"], 50)
            for step in steps:
                if step["status"] == "PASS":
                    self.assertTrue((folder / step["screenshot_path"]).read_bytes().startswith(b"\x89PNG"))
            by_name = {s["title"]: s["metrics"] for s in steps}
            for key, expected in zip(("Ru", "Rv", "Rw", "Rs", "Ld", "Lq"),
                                     (.101, .102, .103, .102, .00003, .000032)):
                self.assertAlmostEqual(by_name["RL校准"][key], expected)
            self.assertAlmostEqual(by_name["PSIF校准"]["Kt"], .0315)
            traces = [s["metrics"] for s in steps if "csv" in s["metrics"]]
            self.assertEqual([t["mode"] for t in traces], [2, 2, 3, 3, 4, 5, 6])
            for trace in traces:
                self.assertEqual(trace["released"], "IDLE")
                self.assertGreater(trace["fps"], 0)
                self.assertEqual(trace["lost"], 0)
                with (folder / trace["csv"]).open(encoding="utf-8-sig", newline="") as f:
                    rows = list(csv.reader(f))
                self.assertEqual(len(rows), trace["samples"] + 1)
                self.assertEqual([s[:3] for s in rows[0]], ["CH1", "CH2", "CH3"])
                self.assertTrue(all(len(row) == 3 for row in rows))
            cmds = [cmd for cmd, _ in op.serial.sent]
            self.assertEqual(cmds.count(C.CMD_DISABLE), 10)
            self.assertIn(C.CMD_CORE_NRST, cmds)
            self.assertIn(C.CMD_SET_ZERO_POS, cmds)
            self.assertEqual(op.serial.fault, 0)
            self.assertEqual(steps[-1]["metrics"]["version"], "未连接")
            self.assertFalse(op.serial.is_connected)

    def test_live_motor_safety_guard(self):
        # Exercise the real transport gate without constructing a transport or scanning.
        guard = GuardedSerial.__new__(GuardedSerial)
        guard.live, guard.errors = False, []
        with patch.object(SerialService, "send") as enqueue:
            for cmd in (C.CMD_CTRL_CONFIG, C.CMD_RL_TUNNING, C.CMD_OBS_TUNNING,
                        C.CMD_PSIF_TUNNING, C.CMD_MIT_CTRL, C.CMD_PARAM_WRITE):
                guard.expected = (cmd, b"")
                self.assertFalse(guard.send(cmd))
            enqueue.assert_not_called()
        with TemporaryDirectory() as root:
            op = Operator(parse_args(["--dry-run", "--stage", "U2", "--report-root", root,
                                      "--no-screenshots"]))
            click = op.click

            def fail_at_target(button):
                if button is op.c.openloop_control.send_button:
                    raise RuntimeError("injected target failure")
                click(button)

            with patch.object(op, "click", fail_at_target), patch("sys.stderr"):
                self.assertEqual(op.run(), 1)
            self.assertEqual(op.serial.sent[-1], (C.CMD_DISABLE, b""))
            self.assertEqual(op.serial.state, M.MOTOR_IDLE)
            self.assertIn("injected target failure", (op.report.run_dir / "issues.md").read_text("utf-8"))

    def test_cli_help_and_dry_run(self):
        def cli(*args):
            result = subprocess.run([sys.executable, "-B", str(SOFTWARE / "bench_suite" /
                                    "gui_operator_suite.py"), *args], capture_output=True,
                                    env=dict(os.environ, PYTHONUTF8="1"), timeout=60)
            self.assertEqual(result.returncode, 0, result.stderr.decode("utf-8", "replace"))
            return result.stdout

        self.assertIn(b"--probe-only", cli("--help"))
        with TemporaryDirectory() as root:
            cli("--dry-run", "--motor", "m3508", "--stage", "all", "--report-root", root,
                "--no-screenshots")
            folder, = Path(root).iterdir()
            self.assertEqual(summary(folder)["metadata"]["mode"], "dry-run")
            self.assertFalse(list(folder.glob("*.png")))
            self.assertEqual(len(list(folder.glob("*.csv"))), 7)

    def test_guarded_serial_disconnect_not_shadowed(self):
        guard = GuardedSerial.__new__(GuardedSerial)
        guard.is_connected = False
        guard.serial_port = None
        guard._usb = None
        self.assertIs(guard.disconnect_port.__func__, GuardedSerial.disconnect_port)
        self.assertIsNone(guard.disconnect_port("test"))


if __name__ == "__main__":
    unittest.main()
