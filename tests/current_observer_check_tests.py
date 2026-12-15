"""Offline validation of the 5 kHz step analysis and device cleanup."""
import argparse
import copy
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

try:
    import serial  # noqa: F401
except ModuleNotFoundError:
    sys.modules["serial"] = types.ModuleType("serial")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import current_observer_check as check


def synthetic():
    rows, trace = [], []
    for n in range(512):
        t = (n-50) * 200
        target = .16 if t < 0 or t // 2600 % 2 else .04
        if t >= 80000:
            target = 0
        s, c = [0.]*17, [0.]*20
        s[0], s[9], s[16] = t+870000, 2 if target else 3, target
        # Perfect filtered signal, 50% raw gain. Firmware times roll over.
        s[5], c[14] = target*.5, target
        c[0], c[1] = (200*n-30000) % (1 << 32), (4*n-500) % (1 << 32)
        rows.append(s)
        trace.append(c)
    return rows, trace


class StepTests(unittest.TestCase):
    def test_uses_measured_current_and_accepts_rollover(self):
        rows, trace = synthetic()
        m = check.measure_steps(rows, trace, .16)
        self.assertAlmostEqual(m["step_gain"], .5)
        self.assertAlmostEqual(m["mean_plateau_error_ma"], 50)
        self.assertEqual(m["tracking_count"], 400)
        self.assertAlmostEqual(m["tracking_rmse_ma"]**2, (205 * 20**2 + 195 * 80**2) / 400)
        self.assertAlmostEqual(m["plateau_rmse_ma"]**2, (109 * 20**2 + 105 * 80**2) / 214)
        self.assertEqual(m["falling_ma"], [20.]*12)
        self.assertEqual(m["rising_ma"], [80.]*12)
        self.assertEqual(m["step_count"], [15, 15])
        self.assertEqual(m["early_count"], 120)
        self.assertAlmostEqual(m["early_rmse_ma"]**2, (20**2 + 80**2) / 2)

    def test_pooling_uses_each_unfiltered_sample_once(self):
        rows, trace = synthetic()
        first = check.measure_steps(rows, trace, .16)
        for row in rows:
            row[5] = row[16]
        second = check.measure_steps(rows[:56]+rows[57:], trace[:56]+trace[57:], .16)
        runs = [dict(mode=mode, metrics=m) for m in (first, second) for mode in check.MODES]
        result = check.summarize_runs(runs)
        for summary in result.values():
            self.assertEqual(summary["tracking_samples"], 799)
            self.assertEqual(summary["plateau_samples"], 427)
            self.assertEqual(summary["early_samples"], 236)
            self.assertEqual(summary["falling_edges"], 29)
            self.assertEqual(summary["rising_edges"], 30)
            self.assertAlmostEqual(summary["rising_400us_ma"], 120)
            self.assertAlmostEqual(summary["falling_400us_ma"], (20 * 15 + 40 * 14) / 29)
            self.assertAlmostEqual(summary["early_rmse_ma"]**2, first["early_rmse_ma"]**2 * 120 / 236)
            self.assertAlmostEqual(summary["mean_plateau_error_ma"], 25)
            self.assertAlmostEqual(summary["tracking_rmse_ma"]**2, first["tracking_rmse_ma"]**2 * 400 / 799)
            self.assertAlmostEqual(summary["plateau_rmse_ma"]**2, first["plateau_rmse_ma"]**2 * 214 / 427)
        with self.assertRaisesRegex(RuntimeError, "Missing feedback mode"):
            check.summarize_runs(runs[:2])

    def test_gaps_excluded_and_broken_data_rejected(self):
        rows, trace = synthetic()
        trace[63][1] += 4
        self.assertEqual(check.measure_steps(rows, trace, .16)["step_count"], [15, 14])
        for r, t in ((rows[:200], trace[:200]), (rows[1:], trace), (rows[:1]*512, trace),
                     (rows, [[0]*20]*512), (rows, [[0]*19]*512)):
            with self.assertRaises(RuntimeError):
                check.measure_steps(r, t, .16)
        rows[60][5] = float("nan")
        with self.assertRaises(RuntimeError):
            check.measure_steps(rows, trace, .16)

    def test_limit_invalidates_gain_measurement(self):
        rows, trace = synthetic()
        rows[86][16] = .07
        with self.assertRaisesRegex(RuntimeError, "limited"):
            check.measure_steps(rows, trace, .16)


class Dummy:
    def __init__(self):
        self.commands = []
        self.serial = self
        self.closed = False
        self.s = dict(state="idle", fault="none", duty=[0]*3, diagnostic=dict(
            current_trace_supported=True, busy=False), calibration=dict(valid=True, pole_pairs=7),
            config=dict(current_limit=.8), app_elf_sha256="abc", current_feedforward_ohms=0,
            current_observer=dict(mode="ekf", available=True), calibration_quality={},
            adc_sample_valid=True, sampling_restart_required=False, bus_voltage_valid=True,
            magnet=0, encoder_error=0, usb_wheel=dict(enabled=False), velocity=0)

    def request(self, op, **params):
        self.commands.append(op)
        if op == "diagnose":
            self.s["state"] = "active"
            raise TimeoutError("Lost acknowledgement")
        if op == "observer":
            self.s["current_observer"]["mode"] = params["mode"]
        if op == "disable":
            self.s["state"] = "idle"
        return copy.deepcopy(self.s)

    def close(self):
        self.closed = True


class CleanupTests(unittest.TestCase):
    def test_lost_ack_stops_motor_and_restores_mode(self):
        device = Dummy()
        args = argparse.Namespace(port="dummy", current=.16, trials=1)
        with patch.object(check, "Knob", return_value=device), self.assertRaises(TimeoutError):
            check.run(args, dict(runs=[]))
        self.assertEqual(device.commands, ["status", "observer", "diagnose", "disable", "observer", "status"])
        self.assertTrue(device.closed)
        self.assertEqual(device.s["current_observer"]["mode"], "ekf")

    def test_bad_preflight_leaves_device_alone(self):
        for prop, invalid in [("state", "active"), ("diagnostic", {}), ("velocity", 3),
                              ("bus_voltage_valid", False), ("adc_sample_valid", False),
                              ("current_feedforward_ohms", 4.5), ("current_observer", {})]:
            device = Dummy()
            device.s[prop] = invalid
            args = argparse.Namespace(port="dummy", current=.16, trials=1)
            with patch.object(check, "Knob", return_value=device), self.assertRaises(RuntimeError):
                check.run(args, dict(runs=[]))
            self.assertEqual(device.commands, ["status"])
            self.assertTrue(device.closed)


if __name__ == "__main__":
    unittest.main()
