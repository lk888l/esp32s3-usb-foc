"""Encoder-based checks for the low-current travel/release diagnostic."""
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import MagicMock, patch

try:
    import serial  # noqa: F401
except ModuleNotFoundError:
    sys.modules["serial"] = types.ModuleType("serial")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import motor_release_check as check


def rows(sign=1):
    trace = []
    for i in range(512):
        row = [0.] * 20
        row[0], row[9] = 50000 + i * 200, 3 | (9 << 16)
        row[1] = sign * (.1 + min(i, 40) * .001 - min(max(0, i - 40), 10) * .001)
        row[10] = sign * (5 if i < 40 else -5 if i < 50 else (.4 if i % 2 else -.4))
        row[3] = sign * (.1 if i < 40 else -.1 if i < 50 else 0)
        trace.append(row)
    return trace


class LandingTest(unittest.TestCase):
    def test_reversal_and_low_speed_quantization(self):
        for sign in (1, -1):
            m = check.landing_metrics(rows(sign), 0, .1, 5 * sign, .2)
            self.assertAlmostEqual(m["extra_path_deg"], math.degrees(.02))
            self.assertAlmostEqual(m["final_rad"], .13)
            self.assertEqual(m["reversals"], 1)
            self.assertEqual(m["last_moving_ms"], 9.8)
            self.assertEqual(m["tail_span_deg"], 0)
            self.assertAlmostEqual(m["tail_fast_rms"], .4)
            self.assertEqual(m["peak_step"], .2)

    def test_unreached_incomplete_invalid_or_over_limit(self):
        for field, value in ((0, 50000), (0, 200000), (1, math.nan), (3, .21), (9, 2), (10, math.inf)):
            r = rows()
            r[100][field] = value
            with self.assertRaises(ValueError):
                check.landing_metrics(r, 0, .1, 5, .2)
        for r in ([], rows()[:450], rows(-1), rows()[::2], [r[:16] for r in rows()]):
            with self.assertRaises(ValueError):
                check.landing_metrics(r, 0, .1, 5, .2)
        with self.assertRaises(ValueError):
            check.landing_metrics(rows(), 0, .12, 5, .2)

    def test_independent_tail_and_timeout(self):
        d = dict(count=512, travel_handoff_us=49985, tail_samples=1875, tail_span_rad=.001,
                 tail_peak_fast=4, tail_rms_fast=1.2)
        request = dict(drive_ms=480, observe_ms=850)
        r = rows()
        tail = check.travel_tail(d, request, r, r)
        self.assertEqual(tail["peak_fast"], 4)
        self.assertAlmostEqual(tail["span_deg"], math.degrees(.001))
        for bad in (dict(travel_handoff_us=0), dict(travel_handoff_us=480000),
                    dict(travel_handoff_us=30000), dict(tail_samples=160), dict(tail_rms_fast=5),
                    dict(tail_span_rad=-1), dict(tail_peak_fast=math.nan), dict(count=450)):
            with self.assertRaises(ValueError):
                check.travel_tail({**d, **bad}, request, r, r)
        with self.assertRaises(ValueError):
            check.travel_tail(d, request, r, r[:-1])

    def test_refusal_does_not_stop_another_session(self):
        board = MagicMock()
        board.request.return_value = {"state": "active"}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "test.json"
            with patch.object(check, "Knob", return_value=board), redirect_stdout(io.StringIO()), \
                 patch.object(sys, "argv", ["test", "--output", str(path)]):
                with self.assertRaises(RuntimeError):
                    check.main()
            self.assertFalse(json.loads(path.read_text())["passed"])
        board.request.assert_called_once_with("status")
        board.serial.close.assert_called_once()
        board.close.assert_not_called()


if __name__ == "__main__":
    unittest.main()
