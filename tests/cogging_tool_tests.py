import copy
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    import serial  # noqa: F401
except ModuleNotFoundError:
    sys.modules["serial"] = types.ModuleType("serial")
import cogging


def fixture():
    return dict(uptime_ms=5000, firmware="test", app_elf_sha256="a", encoder="MT6701",
                ok=True, state="idle", fault="none", duty=[0, 0, 0],
                calibration=dict(valid=True), calibration_quality=dict(verified=True),
                config=dict(sense_gain=.15, reference_modes={"4": {}}, mode=8,
                            cogging=dict(enabled=False, static_enabled=False, gain=.5,
                                         current_limit=.03, mode_mask=131071)),
                cogging=dict(valid=True, peak=.001, rms=.001, points=512, unit_a=.0001),
                cogging_report=dict(busy=False, passed=False, cancelled=False, error="none",
                                     **{"pass": 0, "passes": 16}))


class Device:
    def __init__(self, replies):
        self.calls = []
        self.replies = iter(replies)

    def request(self, op, config=None, **kw):
        self.calls.append((op, config, kw))
        reply = next(self.replies)
        if isinstance(reply, BaseException):
            raise reply
        return reply

    @property
    def commands(self):
        return [c[0] for c in self.calls]


class CoggingToolTests(unittest.TestCase):
    def test_status_after_restart_or_cancellation(self):
        snapshot = fixture()
        snapshot["cogging"].update(speed_rms_off=[.12, .10], speed_rms_on=[.06, .07])
        snapshot["cogging_report"].update(stage="cancelled", cancelled=True, speed_rms_on=[0, 0])
        result = cogging.summary(snapshot)
        self.assertEqual(result["accepted_speed_rms_reduction_pct"], dict(forward=50, reverse=30))
        self.assertTrue(result["report"]["cancelled"])
        self.assertTrue(result["calibration_verified"])
        self.assertEqual((result["state"], result["fault"], result["duty"]), ("idle", "none", [0, 0, 0]))
        snapshot["cogging"].update(valid=False, speed_rms_off=[0, 0])
        self.assertNotIn("accepted_speed_rms_reduction_pct", cogging.summary(snapshot))

    def test_modes(self):
        self.assertEqual(cogging.mode_mask("0,5,16,5"), 1 + 32 + 65536)
        self.assertEqual(cogging.mode_mask("all"), 131071)
        for modes in ("0,-1", "17", "", "16.5"):
            with self.assertRaises(cogging.argparse.ArgumentTypeError):
                cogging.mode_mask(modes)

    def test_export(self):
        pages = []
        for i in range(0, 512, 64):
            page = fixture()
            page["cogging"].update(offset=i, values=[10, -10] * 32)
            pages.append(page)
        device = Device(pages)
        data = cogging.export_table(device, fixture())
        self.assertEqual(data, [10, -10] * 256)
        self.assertEqual(device.commands, ["cogging_read"] * 8)
        for csv in (False, True):
            buf = io.StringIO()
            cogging.write_table(buf, fixture(), data, csv)
            if csv:
                self.assertEqual(len(buf.getvalue().splitlines()), 513)
            else:
                self.assertEqual(json.loads(buf.getvalue())["values"], data)
        for patch_value in (dict(values=[]), dict(offset=1), dict(values=[1.5]),
                            dict(values=[1001]), dict(values=[11]*64)):
            broken = copy.deepcopy(pages)
            broken[0]["cogging"].update(patch_value)
            with self.assertRaises(RuntimeError):
                cogging.export_table(Device(broken), fixture())

    def test_configure(self):
        reply = fixture()
        reply["config"]["cogging"]["enabled"] = True
        device = Device([reply])
        initial = fixture()
        cogging.configure(device, initial, {"enabled": True})
        self.assertEqual(device.commands, ["configure"])
        self.assertNotIn("reference_modes", device.calls[0][1])
        self.assertEqual(initial, fixture())
        for value in (math.nan, math.inf, -.1, 1.1):
            with self.assertRaises(RuntimeError):
                cogging.configure(device, initial, {"gain": value})
        initial["cogging"]["valid"] = False
        with self.assertRaises(RuntimeError):
            cogging.configure(device, initial, {"enabled": True})

    @patch("cogging.time.sleep", return_value=None)
    def test_calibration(self, sleep):
        started = fixture()
        started.update(state="offsets")
        started["cogging_report"]["busy"] = True
        finished = fixture()
        finished["cogging_report"].update(passed=True, **{"pass": 16})
        device = Device([started, finished])
        self.assertEqual(cogging.calibrate(device, fixture(), lambda _: None), finished)
        self.assertEqual(device.commands, ["calibrate_cogging", "status"])
        for last in (fixture(), dict(fixture(), uptime_ms=0), dict(fixture(), state="fault")):
            device = Device([started, last, fixture()])
            with self.assertRaises(RuntimeError):
                cogging.calibrate(device, fixture(), lambda _: None)
            self.assertNotIn("save", device.commands)

    def test_stop_on_timeout_without_retry(self):
        device = Device([TimeoutError(), fixture()])
        with self.assertRaises(TimeoutError):
            cogging.calibrate(device, fixture(), lambda _: None)
        self.assertEqual(device.commands, ["calibrate_cogging", "disable"])
        device = Device([dict(fixture(), ok=False, error="idle_required")])
        with self.assertRaises(RuntimeError):
            cogging.calibrate(device, fixture(), lambda _: None)
        self.assertEqual(device.commands, ["calibrate_cogging"])
        with self.assertRaises(RuntimeError):
            cogging.calibrate(Device([]), dict(fixture(), state="active"), lambda _: None)

    @patch("cogging.time.sleep", return_value=None)
    def test_interrupted_scan(self, sleep):
        running = fixture()
        running.update(state="sweep")
        running["cogging_report"]["busy"] = True
        stopped = fixture()
        stopped["cogging_report"].update(cancelled=True, stage="cancelled")
        for failure in (KeyboardInterrupt(), TimeoutError(), dict(running, app_elf_sha256="changed")):
            device = Device([running, failure, stopped])
            observations = []
            with self.assertRaises((KeyboardInterrupt, TimeoutError, RuntimeError)):
                cogging.calibrate(device, fixture(), observations.append)
            self.assertEqual(device.commands, ["calibrate_cogging", "status", "disable"])
            self.assertEqual(observations, [running, stopped])
        for no_stop in (TimeoutError(), running, dict(stopped, duty=[1, 0, 0])):
            device = Device([running, KeyboardInterrupt(), no_stop])
            with self.assertRaisesRegex(RuntimeError, "stop unconfirmed"):
                cogging.calibrate(device, fixture(), lambda _: None)
            self.assertEqual(device.commands, ["calibrate_cogging", "status", "disable"])

    def test_report_preserves_previous_map_on_quality_failure(self):
        rejected = fixture()
        rejected["cogging_report"].update(stage="failed", error="cogging_coverage", elapsed_s=15,
                                           target_speed=.5, **{"pass": 1})
        for key in ("angle", "velocity", "target", "iq", "control_hz", "control_max_us",
                    "current_limited", "rejected_samples", "timing_skips", "sampling_recoveries",
                    "encoder_failures"):
            rejected[key] = 0
        device = Device([fixture(), rejected])
        device.serial = types.SimpleNamespace(close=lambda: None)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "scan.json"
            argv = ["cogging.py", "--port", "test", "calibrate", "--output", str(path)]
            with patch.object(sys, "argv", argv), patch("cogging.Knob", return_value=device), \
                    patch("sys.stderr", new=io.StringIO()):
                with self.assertRaisesRegex(RuntimeError, "cogging_coverage"):
                    cogging.main()
                with self.assertRaises(SystemExit):
                    cogging.main()  # Cannot overwrite or start another scan.
            result = json.loads(path.read_text(encoding="utf-8"))
            self.assertFalse(result["passed"])
            self.assertIn("cogging_coverage", result["error"])
            self.assertEqual(result["final"], rejected)
            self.assertEqual(device.commands, ["status", "calibrate_cogging"])


if __name__ == "__main__":
    unittest.main()
