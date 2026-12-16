"""Offline acceptance/cleanup tests; never open a serial port."""
import argparse
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

try:
    import serial  # noqa: F401
except ModuleNotFoundError:
    sys.modules["serial"] = types.ModuleType("serial")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import frictionless_check as check


class Clock:
    now = 0.

    @classmethod
    def monotonic(cls):
        return cls.now

    @classmethod
    def sleep(cls, seconds):
        cls.now += seconds


def trace(direction=1, stop=False, phase=2):
    rows = []
    angle = 0.
    for us in range(0, 3000001, 10000):
        velocity = direction * (0. if stop and us > 1500000 else 10.)
        angle += velocity * .01
        rows.append([us, angle, velocity, direction * .02, direction * .019, .001,
                     1., .1, .03, 2 if us < 1000000 else 3, velocity, .01,
                     2048, 2048, 1, 2, phase, direction * 10., .001, direction * .019])
    return rows


class FakeKnob:
    last = None
    timeout_on_config = False
    fault_during_run = False
    stop_after_launch = False
    self_start = False
    recovery = False
    boundary_notifications = False
    active_miss = False
    active_duplicate = False

    def __init__(self, port):
        FakeKnob.last = self
        self.serial = argparse.Namespace(timeout=None)
        self.commands = []
        self.config = {"mode": 1, "current_limit": .8, "damping": .003,
                       "cogging": {"enabled": False, "mode_mask": 1, "gain": .5, "current_limit": .02},
                       "frictionless": {"friction": .022, "viscous": .000304,
                                        "scale": 1., "hold_kp": .016, "hold_ki": .024}}
        self.calibration = {"valid": True, "direction": 1, "electrical_zero": .29, "pole_pairs": 7}
        self.state, self.fault = "idle", "none"
        self.busy = False
        self.stage = self.poll = 0
        self.time = 100000
        self.diag_start = None
        self.run_done = False
        self.timeout_sent = False
        self.closed = False
        self.unparsed_lines = []

    def snapshot(self):
        s = {"ok": True, "config": copy.deepcopy(self.config),
             "calibration": self.calibration.copy(), "calibration_quality": {"verified": True},
             "state": self.state, "fault": self.fault, "duty": [0, 0, 0] if self.state != "active" else [.01, 0, .01],
             "app_elf_sha256": "same", "uptime_ms": self.time, "cogging": {"valid": True},
             "diagnostic": {"busy": self.busy, "stage": self.stage, "count": 301 if self.run_done else 0},
             "angle": Clock.now if self.self_start and self.state == "active" else 1.,
             "velocity": 1. if self.self_start and self.state == "active" else 0.,
             "target": .02 if self.self_start and self.state == "active" else 0., "quiet_output": False,
             "adc_reject_counts": {key: 0 for key in check.REASONS}}
        s.update({key: 0 for key in check.COUNTERS})
        s.update(current_observer={"mode": "ekf_ff", "invalid": 0}, velocity_fast=0,
                 bus_voltage_valid=True, frictionless={"max_hold_speed": 63, "coasting": False})
        s["diagnostic"]["high_speed_flick_supported"] = True
        if self.fault == "diagnostic_voltage_margin":
            s["diagnostic"].update(count=32, min_bus_voltage=11.08, min_hold_speed=59.7)
        s["control_cycles"] = (self.time - 100000) * 5
        s["sampling_recoveries"] = 1 if self.recovery and self.run_done else 0
        if self.boundary_notifications and self.run_done:
            s["reused_samples"], s["missed_samples"] = 4, 5
        if self.diag_start is not None and Clock.now - self.diag_start >= 1.5:
            s["missed_samples"] += int(self.active_miss)
            s["reused_samples"] += int(self.active_duplicate)
        return s

    def request(self, op, config=None, **kwargs):
        self.commands.append(op)
        self.time = max(self.time + 1, 100000 + int(Clock.now * 1000))
        if op == "configure":
            self.config = copy.deepcopy(config)
            if self.timeout_on_config and not self.timeout_sent:
                self.timeout_sent = True
                raise TimeoutError("reply lost after configure applied")
        elif op == "diagnose":
            self.busy, self.stage, self.state = True, 2, "active"
            self.diag_start = Clock.now
        elif op == "status" and self.busy:
            self.poll += 1
            if self.fault_during_run:
                cause = self.fault_during_run if isinstance(self.fault_during_run, str) else "overcurrent"
                self.fault, self.state, self.stage, self.busy = cause, "fault", 5, False
            elif Clock.now - self.diag_start >= 3:
                self.busy, self.stage, self.state, self.run_done = False, 4, "idle", True
            elif Clock.now - self.diag_start >= 1:
                self.stage = 3
        elif op == "enable":
            self.state = "active"
        elif op == "disable":
            self.state = "fault" if self.fault != "none" else "idle"
            self.busy = False
        result = self.snapshot()
        if op == "diagnostic_read":
            offset = kwargs["offset"]
            result["diagnostic"].update(offset=offset, samples=trace(stop=self.stop_after_launch)[offset:offset+32])
            if self.fault == "diagnostic_voltage_margin":
                result["diagnostic"]["current_trace"] = [[i, i, 50, .1, 11.55] + [1500] * 9 +
                    [0, 0, 8.9, 2, 1, 12] for i in range(32)]
        return result

    def wait_active(self):
        return self.snapshot()

    def close(self):
        self.request("disable")
        self.closed = True


class TraceTests(unittest.TestCase):
    def args(self, **changes):
        args = check.parse_args(["--output", "unused.json", "--drive-ms", "1000", "--observe-ms", "2000"])
        args.direction = 1
        for key, value in changes.items():
            setattr(args, key, value)
        return args

    def test_signed_hold_in_both_directions(self):
        for direction in (-1, 1):
            result = check.summarize_trace(trace(direction), self.args(velocity=10 * direction))
            self.assertTrue(result["hold_passed"], result)
            self.assertTrue(all(result["criteria"].values()))
            self.assertAlmostEqual(result["tail_speed"], 10 * direction)

    def test_stopped_rotor_does_not_pass_hold(self):
        result = check.summarize_trace(trace(stop=True), self.args())
        self.assertTrue(result["initial_motion_passed"])
        self.assertFalse(result["hold_passed"])
        self.assertFalse(result["hold_criteria"]["no_stop_or_reversal"])

    def test_coasting_control_does_not_require_hold_state(self):
        result = check.summarize_trace(trace(phase=0), self.args(mode=0))
        self.assertTrue(result["hold_passed"])
        result = check.summarize_trace(trace(phase=0), self.args(mode=16))
        self.assertFalse(result["hold_passed"])

    def test_truncated_release_is_not_accepted(self):
        result = check.summarize_trace(trace()[:160], self.args())
        self.assertFalse(result["criteria"]["release_captured"])
        self.assertFalse(result["hold_passed"])

    def test_duplicate_timestamp_is_rejected(self):
        rows = trace()
        rows[4][0] = rows[3][0]
        result = check.summarize_trace(rows, self.args())
        self.assertFalse(result["criteria"]["ordered_trace"])

    def test_nonfinite_samples_are_rejected(self):
        rows = trace()
        rows[0][2] = float("nan")
        self.assertFalse(check.summarize_trace(rows, self.args())["criteria"]["finite_trace"])

    def test_truncated_drive_telemetry_does_not_crash(self):
        rows = trace()
        rows[0] = rows[0][:16]
        report = check.summarize_trace(rows, self.args(require_flywheel=True, profile="flick"))
        self.assertFalse(report["hold_criteria"]["hold_telemetry"])
        self.assertFalse(report["hold_passed"])

    def test_time_mean_uses_real_intervals(self):
        self.assertAlmostEqual(check.time_mean([[0, 0], [1, 2], [4, 2]], 1), 1.75)

    def test_cli_rejects_unbounded_input(self):
        for extra in (["--velocity", "nan"], ["--current", ".8"], ["--drive-ms", "3001"],
                      ["--runtime-current", ".81"], ["--runtime-current", ".05"],
                      ["--rest-seconds", "61"], ["--require-hold", "--rest-seconds", "1"],
                      ["--profile", "flick", "--drive-ms", "1201"], ["--require-flywheel"],
                      ["--profile", "flick", "--drive-ms", "1000", "--velocity", ".29"],
                      ["--profile", "flick", "--drive-ms", "1000", "--velocity", ".6", "--require-hold"],
                      ["--profile", "touch", "--drive-ms", "1000"], ["--touch-velocity", "0"],
                      ["--profile", "touch", "--drive-ms", "1000", "--touch-velocity", "-.3"],
                      ["--profile", "touch", "--drive-ms", "1000", "--touch-velocity", "nan"],
                      ["--profile", "touch", "--drive-ms", "640", "--touch-velocity", "0"],
                      ["--profile", "compensated", "--drive-ms", "1000", "--mode", "0"],
                      ["--profile", "compensated", "--drive-ms", "1000", "--current", ".14"],
                      ["--mode", "0", "--with-cogging"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                check.parse_args(["--output", "unused.json", *extra])

    def test_flywheel_rejects_ripple_and_retarget_with_good_means(self):
        args = self.args(observe_ms=10000, require_flywheel=True)
        rows = trace()
        for i in range(301, 1101):
            rows.append([i * 10000, *rows[-1][1:]])
        self.assertTrue(check.summarize_trace(rows, args)["hold_passed"])
        rows[330][17] += .01
        self.assertFalse(check.summarize_trace(rows, args)["hold_criteria"]["stable_goal"])
        rows[330][17] -= .01
        for i in range(200, 1000):
            rows[i][2] += .6 * (-1)**i
        result = check.summarize_trace(rows, args)
        self.assertFalse(result["hold_passed"])
        self.assertTrue(result["hold_criteria"]["speed_retention"])
        self.assertFalse(result["hold_criteria"]["low_ripple"])

    def test_flick_must_go_through_ordinary_acquisition(self):
        args = self.args(observe_ms=10000, require_flywheel=True, profile="flick")
        rows = trace()
        for i in range(301, 1101):
            rows.append([i * 10000, *rows[-1][1:]])
        self.assertFalse(check.summarize_trace(rows, args)["hold_passed"])
        rows[2][16] = 4
        self.assertTrue(check.summarize_trace(rows, args)["hold_passed"])
        rows[3][16] = 1
        self.assertFalse(check.summarize_trace(rows, args)["hold_passed"])

    def test_touch_detects_stop_restart_and_speed_change(self):
        args = self.args(profile="touch", touch_velocity=0)
        rows = trace()
        for row in rows[61:]:
            row[2] = row[3] = 0
            row[16:] = [0, 0, 0, 0]
        report = check.summarize_trace(rows, args)
        self.assertTrue(report["touch_passed"], report)
        self.assertEqual(report["rest_ms"], 10)
        rows[120][16] = 2
        self.assertFalse(check.summarize_trace(rows, args)["touch_passed"])
        args.touch_velocity = 7
        rows[61][9] |= 4096
        for row in rows[61:]:
            row[2], row[16], row[17] = 7, 2, 7
        report = check.summarize_trace(rows, args)
        self.assertTrue(report["touch_passed"])
        self.assertEqual(report["unload_ms"], 10)
        rows[61][9] &= ~4096
        rows[64][9] |= 4096
        report = check.summarize_trace(rows, args)
        self.assertEqual(report["unload_ms"], 40)
        self.assertFalse(report["touch_passed"])

    def test_slow_turn_needs_motion_without_capture(self):
        for sign in (-1, 1):
            args = self.args(profile="flick", velocity=.3 * sign, with_cogging=True)
            rows = trace(sign)
            for row in rows:
                moving = row[0] < 1000000
                row[2] = args.velocity if moving else 0
                row[3] = .003 * sign if moving else 0
                row[16:] = [4 if moving else 0, 0, 0, 0]
            self.assertFalse(check.summarize_trace(rows, args)["criteria"]["motion_compensation"])
            rows[20][9] |= 8192
            result = check.summarize_trace(rows, args)
            self.assertTrue(all(result["criteria"].values()), result)
            self.assertEqual(result["drive_speed_std"], 0)
            rows[101][16] = 2
            self.assertFalse(check.summarize_trace(rows, args)["criteria"]["no_latched_speed"])
            for row in rows:
                row[2] = 0
            self.assertFalse(check.summarize_trace(rows, args)["criteria"]["slow_turn"])

    def test_reverse_requires_old_reference_to_clear_and_stay_clear(self):
        args = self.args(profile="touch", touch_velocity=-4, with_cogging=True)
        rows = trace()
        for row in rows[61:]:
            row[2] = row[17] = -4
        rows[61][16:] = [0, 0, 0, 0]
        self.assertFalse(check.summarize_trace(rows, args)["touch_passed"])
        rows[51][9] |= 8192
        self.assertTrue(check.summarize_trace(rows, args)["touch_passed"])
        rows[62][17] = 10
        self.assertFalse(check.summarize_trace(rows, args)["touch_criteria"]["old_goal_cleared"])

    def test_rest_catches_a_hidden_active_goal_with_zero_total_current(self):
        row = dict(angle=1, velocity=0, target=0, quiet_output=False, state="active",
                   frictionless=dict(phase=0, reference=0, feedforward=0, correction=0,
                                     map_weight=0, feedback_weight=0, angle_compensation=False,
                                     unloading=False))
        self.assertTrue(check.summarize_rest([row], self.args())["passed"])
        row["frictionless"]["reference"] = 2
        self.assertFalse(check.summarize_rest([row], self.args())["passed"])

    def test_finger_current_limit_only_applies_during_contact(self):
        args = self.args(profile="touch", touch_velocity=7, current=.1, runtime_current=.8)
        rows = trace()
        rows[41][3] = .11
        self.assertTrue(check.summarize_trace(rows, args)["criteria"]["stimulus_bounded"])
        rows[61][3] = -.11
        self.assertFalse(check.summarize_trace(rows, args)["criteria"]["stimulus_bounded"])

    def test_compensated_speed_drive_needs_map_during_observation(self):
        args = self.args(profile="compensated")
        rows = trace()
        rows[115][9] |= 8192
        self.assertFalse(check.summarize_trace(rows, args)["criteria"]["compensated_drive"])
        rows[75][9] |= 8192
        self.assertFalse(check.summarize_trace(rows, args)["criteria"]["compensated_drive"])
        rows[75][16] = 1
        self.assertTrue(check.summarize_trace(rows, args)["criteria"]["compensated_drive"])

    def test_gap_in_the_middle_fails_even_with_complete_tail(self):
        rows = trace()
        del rows[121:128]
        self.assertFalse(check.summarize_trace(rows, self.args())["criteria"]["release_captured"])


class HighSpeedTests(unittest.TestCase):
    def options(self, *extra):
        return check.parse_args(["--output", "unused.json", "--profile", "high_speed_flick", *extra])

    def test_defaults_and_bounds(self):
        args = self.options("--velocity", "-100")
        self.assertEqual((args.current, args.drive_ms, args.observe_ms), (.1, 600, 10000))
        self.assertTrue(args.require_flywheel and args.require_hold)
        for extra in [("--mode", "0"), ("--current", ".121"), ("--drive-ms", "249"),
                      ("--velocity", "101"), ("--velocity", "-9"), ("--velocity", "nan"),
                      ("--sweep", "--velocity", "78"), ("--sweep", "--velocity", "-25"),
                      ("--sweep", "--observe-ms", "3000"), ("--rest-seconds", "1")]:
            with self.subTest(extra), self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                self.options(*extra)

    def test_voltage_gate_before_launch(self):
        status = dict(diagnostic=dict(high_speed_flick_supported=True), calibration_quality=dict(verified=True),
                      calibration=dict(pole_pairs=7), current_observer=dict(mode="ekf_ff"),
                      bus_voltage_valid=True, frictionless=dict(max_hold_speed=63), velocity=0, velocity_fast=0)
        check.high_speed_preflight(status, -60)
        with self.assertRaisesRegex(RuntimeError, "voltage"):
            check.high_speed_preflight(status, 75)
        for key, value in [("velocity", -.26), ("velocity_fast", 3), ("bus_voltage_valid", False),
                           ("current_observer", dict(mode="raw")), ("calibration_quality", dict(verified=False)),
                           ("diagnostic", {}), ("calibration", dict(pole_pairs=6))]:
            with self.subTest(key), self.assertRaises(RuntimeError):
                check.high_speed_preflight({**status, key: value}, -60)

    def test_fast_hold_without_map_needs_real_capture_and_no_pause(self):
        args = self.options("--velocity", "-100", "--with-cogging")
        args.direction = 1
        rows = []
        for us in range(0, 10600001, 20000):
            row = [-1.] * 20
            row[0], row[2], row[3], row[9] = us, -99.9, -.03, 2 if us < 600000 else 3
            row[16], row[17] = (4, 0) if us < 300000 else (2, -99.91)
            rows.append(row)
        self.assertTrue(check.summarize_trace(rows, args)["hold_passed"])
        for field, wrong in [(9, 8192 | 3), (9, 256 | 3), (16, 4), (17, -100.5)]:
            previous = rows[80][field]
            rows[80][field] = wrong
            self.assertFalse(check.summarize_trace(rows, args)["hold_passed"])
            rows[80][field] = previous
        args.velocity = -96
        self.assertFalse(check.summarize_trace(rows, args)["hold_criteria"]["requested_speed_reached"])

    def test_high_speed_trace_checks_both_adc_edges_and_pwm_ceiling(self):
        row = [0, 1, 45, .1, 11.55] + [700, 1280, 2000] * 3 + [0, 0, 8.9, 2, 1, 12]
        for skew in (45, 50, 55):
            row[2] = skew
            self.assertTrue(check.valid_current_trace([row], 1))
        for col, bad in [(2, 44), (2, 56), (4, 0), (5, 699), (13, 2001), (14, None), (19, float("nan"))]:
            altered = row.copy()
            altered[col] = bad
            self.assertFalse(check.valid_current_trace([altered], 1))
        self.assertFalse(check.valid_current_trace([row], 2))
        self.assertFalse(check.valid_current_trace([row[:-1]], 1))
        self.assertFalse(check.valid_current_trace([], 0))

    def test_health_full_rate_guards(self):
        diag = dict(count=1, lost_hold=False, tracking_samples=49999, tracking_speed_std=.12, peak_speed=61, peak_current=.15,
                    saturated_samples=0, limited_samples=0)
        report = dict(completion=dict(diagnostic=diag, current_observer=dict(invalid=0)),
                      current_trace=[[0, 1, 50, .1, 11.55] + [1500] * 9 + [0, 0, 8.9, 2, 1, 12]],
                      sampling=dict(effective_control_hz=4999, committed_control_hz=4950),
                      request=dict(velocity=60, runtime_current=.8),
                      status_samples=[dict(state="active", bus_voltage_valid=True,
                                           frictionless=dict(max_hold_speed=63, coasting=False))])
        self.assertTrue(all(check.high_speed_health(report).values()))
        for key, value in [("lost_hold", True), ("tracking_samples", 100), ("tracking_speed_std", .36),
                           ("saturated_samples", 1), ("limited_samples", 1), ("peak_speed", 71),
                           ("peak_current", .81)]:
            old, diag[key] = diag[key], value
            self.assertFalse(all(check.high_speed_health(report).values()))
            diag[key] = old
        report["sampling"]["effective_control_hz"] = None
        self.assertFalse(check.high_speed_health(report)["control_rate"])
        diag["min_hold_speed"] = 59.99
        self.assertFalse(check.high_speed_health(report)["guard_capacity"])

    def test_staircase_requires_two_passes_in_both_directions(self):
        for stop in [-25, None]:
            with tempfile.TemporaryDirectory() as folder, patch.object(check.time, "sleep"), \
                 contextlib.redirect_stdout(io.StringIO()):
                args = self.options("--sweep", "--velocity", "40")
                args.output = Path(folder) / "summary.json"
                launches = []

                def run(trial):
                    launches.append(trial.velocity)
                    return {"passed": trial.velocity != stop}

                with patch.object(check, "run_check", run):
                    result = check.run_sweep(args)
                self.assertEqual(launches, [10, -10] * 2 + ([25, -25] if stop else [25, -25] * 2 + [40, -40] * 2))
                self.assertEqual(result["verified_through_rad_s"], 10 if stop else 40)
                self.assertEqual(result["passed"], stop is None)
                self.assertEqual(result, json.loads(args.output.read_text()))


class ExecutionTests(unittest.TestCase):
    def setUp(self):
        Clock.now = 0
        for name in ("timeout_on_config", "fault_during_run", "stop_after_launch", "self_start", "recovery",
                     "boundary_notifications", "active_miss", "active_duplicate"):
            setattr(FakeKnob, name, False)
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)

    def run_fake(self, extra=()):
        args = check.parse_args(["--output", str(Path(self.folder.name) / "report.json"),
                                "--drive-ms", "1000", "--observe-ms", "2000", *extra])
        with patch.object(check, "Knob", FakeKnob), patch.object(check.time, "monotonic", Clock.monotonic), \
                patch.object(check.time, "sleep", Clock.sleep), contextlib.redirect_stdout(io.StringIO()):
            report = check.run_check(args)
        self.assertTrue(FakeKnob.last.closed)
        self.assertNotIn("save", FakeKnob.last.commands)
        self.assertNotIn("clear", FakeKnob.last.commands)
        self.assertEqual(report["final"]["duty"], [0, 0, 0])
        if report["final"]["fault"] == "none":
            self.assertEqual(report["final"]["config"], report["initial"]["config"])
        self.assertEqual(json.loads(args.output.read_text())["passed"], report["passed"])
        return report

    def test_success_and_restore(self):
        report = self.run_fake(["--require-hold"])
        self.assertTrue(report["passed"], report)
        self.assertTrue(report["hold_passed"])
        commands = FakeKnob.last.commands
        self.assertEqual(commands[commands.index("configure", 3) - 1], "disable")

    def test_compensated_drive_does_not_silently_enable_map(self):
        report = self.run_fake(["--profile", "compensated"])
        self.assertFalse(report["passed"])
        self.assertIn("enabled mode 16 map", report["error"])
        self.assertNotIn("diagnose", FakeKnob.last.commands)

    def test_cogging_override_is_temporary(self):
        report = self.run_fake(["--with-cogging"])
        self.assertTrue(report["passed"])
        cfg = report["configured"]["config"]["cogging"]
        self.assertTrue(cfg["enabled"])
        self.assertEqual(cfg["mode_mask"], 1 | 1 << 16)
        self.assertEqual(cfg["current_limit"], .02)
        self.assertFalse(report["final"]["config"]["cogging"]["enabled"])

    def test_hold_failure_is_explicit_even_when_execution_passes(self):
        FakeKnob.stop_after_launch = True
        report = self.run_fake()
        self.assertTrue(report["passed"], report)
        self.assertFalse(report["hold_passed"])

    def test_require_hold_fails_on_stall(self):
        FakeKnob.stop_after_launch = True
        self.assertFalse(self.run_fake(["--require-hold"])["passed"])

    def test_config_reply_loss_still_restores(self):
        FakeKnob.timeout_on_config = True
        report = self.run_fake()
        self.assertFalse(report["passed"])
        self.assertTrue(report["cleanup_passed"])
        self.assertIn("reply lost", report["error"])

    def test_fault_is_preserved_and_never_cleared(self):
        FakeKnob.fault_during_run = True
        report = self.run_fake()
        self.assertFalse(report["passed"])
        self.assertEqual(report["final"]["fault"], "overcurrent")
        self.assertTrue(report["restore_pending"])
        self.assertEqual(FakeKnob.last.commands.count("configure"), 1)

    def test_aborted_flick_keeps_pre_trip_trace_and_original_fault(self):
        FakeKnob.fault_during_run = "diagnostic_voltage_margin"
        report = self.run_fake(["--profile", "high_speed_flick", "--velocity", "60"])
        self.assertFalse(report["passed"])
        self.assertEqual(report["final"]["fault"], "diagnostic_voltage_margin")
        self.assertEqual(report["final"]["diagnostic"]["min_bus_voltage"], 11.08)
        self.assertTrue(report["restore_pending"])
        self.assertEqual(report["configured"]["config"]["current_limit"], .8)
        self.assertEqual(len(report["samples"]), 32)
        self.assertTrue(check.valid_current_trace(report["current_trace"], 32))
        commands = FakeKnob.last.commands
        self.assertLess(commands.index("disable"), commands.index("diagnostic_read"))
        self.assertEqual(commands.count("diagnose"), 1)
        self.assertEqual(commands.count("configure"), 1)

    def test_sampling_recovery_prevents_pass(self):
        FakeKnob.recovery = True
        report = self.run_fake()
        self.assertFalse(report["passed"])
        self.assertTrue(report["hold_passed"])
        self.assertFalse(report["sampling"]["full_interval_guards"]["feedback_uninterrupted"])

    def test_stop_notification_counts_remain_in_full_evidence(self):
        FakeKnob.boundary_notifications = True
        report = self.run_fake()
        self.assertTrue(report["passed"], report)
        self.assertFalse(report["sampling_full"]["passed"])
        self.assertEqual(report["sampling_full"]["counter_delta"]["missed_samples"], 5)
        self.assertEqual(report["sampling"]["counter_delta"]["missed_samples"], 0)
        self.assertEqual(report["sampling"]["outside_observed_window_counter_delta"]["reused_samples"], 4)
        self.assertGreaterEqual(report["sampling"]["observed_fraction"], .85)
        self.assertGreater(len(report["status_samples"]), 5)

    def test_real_active_missed_sample_still_fails(self):
        FakeKnob.boundary_notifications = FakeKnob.active_miss = True
        report = self.run_fake()
        self.assertFalse(report["passed"])
        self.assertEqual(report["sampling"]["counter_delta"]["missed_samples"], 1)
        self.assertFalse(report["sampling"]["criteria"]["no_missing_feedback"])

    def test_real_active_duplicate_notification_still_fails(self):
        FakeKnob.active_duplicate = True
        report = self.run_fake()
        self.assertFalse(report["passed"])
        self.assertFalse(report["sampling"]["criteria"]["no_duplicate_notifications"])

    def test_runtime_and_driver_budgets_are_separate(self):
        report = self.run_fake(["--runtime-current", ".8"])
        self.assertTrue(report["passed"], report)
        self.assertEqual(report["configured"]["config"]["current_limit"], .8)
        self.assertEqual(report["request"]["current"], .1)
        self.assertEqual(report["request"]["runtime_current"], .8)

    def test_rest_passes_without_drive(self):
        report = self.run_fake(["--rest-seconds", "1"])
        self.assertTrue(report["passed"], report)
        self.assertNotIn("diagnose", FakeKnob.last.commands)
        self.assertFalse(report["hold_passed"])

    def test_rest_rejects_existing_motion(self):
        FakeKnob.self_start = True
        report = self.run_fake(["--rest-seconds", "1"])
        self.assertFalse(report["passed"])
        self.assertIn("stationary", report["error"])


if __name__ == "__main__":
    unittest.main()
