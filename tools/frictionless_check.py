#!/usr/bin/env python3
"""Bounded drive/release or no-stimulus check; stop and restore RAM, never save NVS.

Mode 16 is the reference frictionless controller. Mode 0 with zero damping is
the zero-Iq comparison while moving; its existing rest quieting is unchanged.
`passed` checks execution and sampling, plus the selected gesture or initial
motion. `hold_passed` is a
separate, explicit speed-retention criterion, never a claim of physical friction
or touch sensing. `--require-hold` also requires that criterion for success.
"""
import argparse
import copy
import json
import math
import statistics
import time
from pathlib import Path

from knobctl import Knob, common_configuration


COLUMNS = ["elapsed_us", "angle", "velocity", "target", "iq", "id_current",
           "haptic_scale", "voltage_q", "phase_peak", "flags", "velocity_fast",
           "voltage_d", "adc_raw_a", "adc_raw_b", "sample_start_tick",
           "sample_end_tick", "hold_phase", "hold_reference", "hold_correction",
           "hold_feedforward"]
CURRENT_COLUMNS = ["sample_us", "pwm_latch", "skew_us", "electrical_angle", "bus_voltage",
                   "before_a", "before_b", "before_c", "pair_a", "pair_b", "pair_c",
                   "tail_a", "tail_b", "tail_c", "estimated_id", "estimated_iq", "resistance",
                   "observer_result", "observer_used", "observer_us"]
COUNTERS = ("control_cycles", "rejected_samples", "timing_skips", "adc_timing_skips",
            "encoder_timing_skips", "reused_samples", "missed_samples",
            "sampling_recoveries", "pwm_deferred")
REASONS = ("transport", "trigger", "pwm_tracking", "burst_timing", "phase_window", "pair_change")


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def time_mean(rows, column):
    """Trapezoidal mean uses captured timestamps, not host USB poll cadence."""
    if not rows:
        return None
    if len(rows) == 1:
        return rows[0][column]
    elapsed = rows[-1][0] - rows[0][0]
    if elapsed <= 0:
        return None
    return sum((b[0] - a[0]) * (a[column] + b[column]) * .5
               for a, b in zip(rows, rows[1:])) / elapsed


def summarize_touch(result, samples, release, tail, args):
    """Second contact starts at 600 ms in firmware. Times are decimated samples."""
    contact = 600000
    coast = [r for r in samples if contact - 100000 <= r[0] < contact]
    touch = [r for r in samples if contact <= r[0] < args.drive_ms * 1000]
    if not coast or not touch or any(len(r) < 20 for r in samples):
        result["criteria"]["touch_telemetry"] = False
        result["touch_passed"] = False
        return result
    before = time_mean(coast, 2)
    after = time_mean(tail, 2)
    goal = args.touch_velocity
    unloaded = next((r for r in touch if int(r[9]) & 4096 or r[16] == 0), None)
    stopped = next((r for r in touch if r[16] == 0 and not int(r[9]) & 8192
                    and r[17] == r[18] == r[19] == 0), None)
    moving = before * args.velocity > 0 and abs(before - args.velocity) <= max(.5, .15 * abs(args.velocity))
    unload_ms = (unloaded[0] - contact) / 1000 if unloaded else None
    criteria = dict(launched=moving, tracking_before_contact=all(r[16] == 2 for r in coast),
                    unloaded=unload_ms is not None and unload_ms <= 30)
    if args.with_cogging:
        criteria["compensated_before_contact"] = any(int(r[9]) & 8192 for r in coast)
    if goal == 0:
        criteria.update(stopped_on_contact=stopped is not None,
                        released_at_rest=all(r[16] == 0 and r[3] == 0 for r in tail),
                        no_restart=all(r[16] != 2 and r[17] == 0 for r in release),
                        quiet_tail=max(abs(r[2]) for r in tail) <= .3)
        result.update(release_angle_span=max(r[1] for r in release) - min(r[1] for r in release),
                      release_peak_target_a=max(abs(r[3]) for r in release))
    else:
        criteria.update(tracking_new_speed=all(r[16] == 2 for r in tail),
                        new_speed_reached=abs(after - goal) <= max(.4, .1 * abs(goal)),
                        new_direction=all(r[2] * goal > 0 and r[17] * goal > 0 for r in tail))
        if goal * args.velocity < 0:
            criteria["old_goal_cleared"] = stopped is not None and all(
                r[17] * goal >= 0 for r in touch + release if r[0] >= stopped[0])
    result.update(initial_motion_passed=moving, before_touch_speed=before, tail_speed=after,
                  unload_ms=unload_ms,
                  rest_ms=(stopped[0] - contact) / 1000 if stopped else None,
                  touch_criteria=criteria, touch_passed=all(criteria.values()))
    result["criteria"]["touch_response"] = result["touch_passed"]
    return result


def summarize_trace(samples, args):
    result = {"hold_passed": False, "initial_motion_passed": False,
              "criteria": {}, "hold_criteria": {}}
    if not samples:
        result["criteria"]["trace_present"] = False
        return result
    valid = all(len(row) >= 16 and all(isinstance(x, (float, int)) and math.isfinite(x)
                                      for x in row) for row in samples)
    ordered = valid and all(b[0] > a[0] for a, b in zip(samples, samples[1:]))
    result["criteria"].update(trace_present=True, finite_trace=valid, ordered_trace=ordered)
    if not valid or not ordered:
        return result
    drive_end = args.drive_ms * 1000
    total_end = (args.drive_ms + args.observe_ms) * 1000
    release = [row for row in samples if row[0] >= drive_end and (int(row[9]) & 255) == 3]
    drive_tail = [row for row in samples if drive_end - min(drive_end // 2, 500000) <= row[0] < drive_end]
    start = [row for row in release if row[0] <= drive_end + min(250000, args.observe_ms * 250)]
    tail = [row for row in release if row[0] >= total_end - min(500000, args.observe_ms * 500)]
    gap = max((b[0] - a[0] for a, b in zip(samples, samples[1:])), default=0)
    result["max_capture_gap_us"] = gap
    covered = bool(release and start and tail and samples[0][0] <= 50000 and
                   gap <= 50000 and samples[-1][0] >= total_end - max(50000, 2 * gap))
    result["criteria"].update(release_captured=covered,
        target_bounded=all(abs(row[3]) <= args.runtime_current + 1e-5 for row in samples))
    # During contact the virtual finger and haptics share the smaller
    # stimulus budget. The interval between contacts is ordinary coasting.
    high_speed = args.profile == "high_speed_flick"
    if args.profile in ("touch", "flick", "compensated") or high_speed:
        stimulus = [r for r in samples if r[0] < drive_end and
                    (args.profile != "touch" or not 300000 <= r[0] < 600000)]
        result["criteria"]["stimulus_bounded"] = bool(stimulus) and all(
            abs(r[3]) <= args.current + 1e-5 for r in stimulus)
        if args.profile == "compensated":
            result["criteria"]["compensated_drive"] = any(
                len(r) >= 20 and r[16] == 1 and int(r[9]) & 8192 for r in drive_tail)
    if not covered:
        return result
    if args.profile == "touch":
        return summarize_touch(result, samples, release, tail, args)
    if args.profile == "flick" and abs(args.velocity) < 1.25:
        # A slow hand turn should get assistance without latching a goal.
        measured = time_mean(drive_tail, 2)
        moving = [r for r in samples if min(150000, drive_end // 2) <= r[0] < drive_end]
        result["criteria"].update(
            slow_turn=bool(measured is not None and abs(measured - args.velocity) <= .15),
            motion_detected=any(len(r) >= 20 and r[16] == 4 for r in moving),
            no_latched_speed=all(len(r) >= 20 and r[16] in (0, 4) and r[17] == 0 for r in samples),
            settled_after_release=all(abs(r[2]) <= .3 and r[3] == 0 for r in tail))
        if args.with_cogging:
            result["criteria"]["motion_compensation"] = any(int(r[9]) & 8192 for r in moving)
        result.update(initial_motion_passed=result["criteria"]["slow_turn"],
                      drive_tail_speed=measured, tail_speed=time_mean(tail, 2),
                      drive_speed_std=statistics.pstdev(r[2] for r in moving) if moving else None,
                      release_peak_speed=max(abs(row[2]) for row in release),
                      release_angle_span=max(r[1] for r in release) - min(r[1] for r in release))
        return result
    start_speed, tail_speed = time_mean(start, 2), time_mean(tail, 2)
    direction = 1 if args.velocity > 0 else -1
    initial_motion = start_speed * direction >= args.min_start_speed
    tolerance = max(.5, abs(start_speed) * args.max_drift_ratio)
    # The v33 acceptance test checks drift AND ripple. A good mean can
    # hide a large periodic excursion, especially over a whole turn.
    ripple = statistics.pstdev(row[2] for row in release)
    if args.require_flywheel:
        tolerance = .05 * abs(start_speed)
    hold_criteria = {
        "initial_motion": initial_motion,
        "tail_same_direction": tail_speed * direction >= args.min_start_speed,
        "speed_retention": abs(tail_speed - start_speed) <= tolerance,
        "no_stop_or_reversal": min(row[2] * direction for row in release) > .2,
        "sufficient_observation": args.observe_ms >= 1000,
    }
    has_hold = all(len(row) >= 20 for row in samples)
    if args.mode == 16:
        hold_criteria["hold_telemetry"] = has_hold
        hold_criteria["tracking_at_end"] = has_hold and all(int(row[16]) == 2 for row in tail)
        if has_hold:
            tracked = [row for row in release if row[16] == 2]
            acquired = next((row for row in samples if row[16] == 4), None)
            first_track = next((row for row in samples if row[16] == 2), None)
            result.update(
                acquisition_speed=acquired[2] if acquired else None,
                first_track_ms=first_track[0] / 1000 if first_track else None,
                release_ref_span=max(row[17] for row in tracked) - min(row[17] for row in tracked)
                    if tracked else None,
                release_yield_samples=sum(row[16] == 3 for row in release),
                first_rest_ms=next(((row[0] - drive_end) / 1000 for row in release if row[16] == 0), None),
                first_track_after_release_ms=(tracked[0][0] - drive_end) / 1000 if tracked else None)
            result.update(hold_reference_start=time_mean(start, 17),
                          hold_reference_tail=time_mean(tail, 17),
                          hold_correction_tail_a=time_mean(tail, 18),
                          hold_feedforward_tail_a=time_mean(tail, 19))
    if args.require_flywheel:
        hold_criteria.update(
            full_duration=args.observe_ms == 10000 and gap <= 50000,
            requested_speed_reached=abs(start_speed - args.velocity) <= (
                .03 * abs(args.velocity) if high_speed else max(.4, .1 * abs(args.velocity))),
            low_ripple=ripple <= .35,
            stable_goal=has_hold and bool(tracked) and result["release_ref_span"] == 0 and
                tracked[0][17] * direction > 0 and
                all(row[16] == 2 or (row[16] == 4 and row[0] < tracked[0][0]) for row in release))
        if args.with_cogging and any(abs(r[2]) < 24.5 for r in release):
            hold_criteria["motion_compensation"] = any(int(r[9]) & 8192 for r in release)
        if high_speed:
            hold_criteria.update(
                no_pause=not any(int(r[9]) & 256 for r in release),
                map_retires_at_speed=all(not int(r[9]) & 8192 for r in release if abs(r[2]) >= 25),
                reference_in_range=bool(tracked) and all(abs(r[17]) <= 100 for r in tracked),
                measured_reference=bool(tracked) and abs(tracked[0][17] - start_speed) <= max(.4, .03 * abs(args.velocity)))
        if args.profile in ("flick", "high_speed_flick"):
            hold_criteria["normal_acquisition"] = has_hold and acquired is not None and not any(
                row[16] == 1 for row in samples)
    result.update(initial_motion_passed=initial_motion, hold_criteria=hold_criteria,
                  hold_passed=all(hold_criteria.values()), initial_speed=start_speed,
                  tail_speed=tail_speed, velocity_drift=tail_speed - start_speed,
                  velocity_drift_fraction=(tail_speed - start_speed) / abs(start_speed)
                      if start_speed else None,
                  retention_tolerance=tolerance,
                  displacement=release[-1][1] - release[0][1],
                  release_seconds=(release[-1][0] - release[0][0]) * 1e-6,
                  release_peak_speed=max(abs(row[2]) for row in release),
                  release_speed_std=ripple,
                  release_peak_overshoot=max(direction * row[2] for row in release) - abs(start_speed),
                  release_peak_target_a=max(abs(row[3]) for row in release),
                  release_mean_target_a=time_mean(release, 3),
                  release_mean_iq_a=time_mean(release, 4),
                  release_peak_phase_current_a=max(row[8] for row in release),
                  drive_tail_speed=time_mean(drive_tail, 2),
                  drive_tail_target_a=time_mean(drive_tail, 3),
                  drive_tail_iq_a=time_mean(drive_tail, 4),
                  release_mean_absolute_iq_error_a=time_mean(
                      [[row[0], abs(row[4] - row[3] * args.direction)] for row in release], 1))
    result["criteria"]["initial_motion"] = initial_motion
    return result


def sampling_delta(first, last):
    if any(key not in first or key not in last for key in COUNTERS):
        return {"passed": False, "error": "Sampling counters missing"}
    if any(key not in first.get("adc_reject_counts", {}) or
           key not in last.get("adc_reject_counts", {}) for key in REASONS):
        return {"passed": False, "error": "Sampling reject reasons missing"}
    delta = {key: last[key] - first[key] for key in COUNTERS}
    reasons = {key: last["adc_reject_counts"][key] - first["adc_reject_counts"][key]
               for key in REASONS}
    elapsed = (last["uptime_ms"] - first["uptime_ms"]) * .001
    valid = elapsed > 0 and all(value >= 0 for value in (*delta.values(), *reasons.values()))
    count = delta["control_cycles"] + delta["rejected_samples"]
    ratio = delta["rejected_samples"] / count if valid and count > 0 else None
    criteria = {"counter_interval_valid": valid and count > 0,
                "rejection_below_one_percent": ratio is not None and ratio < .01,
                "transport_integrity": reasons["transport"] == 0,
                "pair_coherent": reasons["pair_change"] == 0,
                "feedback_uninterrupted": delta["sampling_recoveries"] == 0,
                "no_duplicate_notifications": delta["reused_samples"] == 0,
                "no_missing_feedback": delta["missed_samples"] == 0}
    return {"passed": all(criteria.values()), "criteria": criteria,
            "counter_delta": delta, "adc_reject_delta": reasons,
            "elapsed_seconds": elapsed, "reject_ratio": ratio,
            "effective_control_hz": delta["control_cycles"] / elapsed if valid else None,
            "committed_control_hz": (delta["control_cycles"] - delta["pwm_deferred"]) / elapsed if valid else None}


def sampling_windows(report, args):
    """Keep full counters and evaluate the USB-observed active window separately.

    Global counters also advance during idle/preparation and supervisor cleanup.
    A repeated notification is skipped by firmware; `reused_samples` does not
    mean the PI integrated a frame twice. Neither that counter nor sequence
    gaps can be assigned to active operation from idle endpoints alone.
    """
    full = sampling_delta(report["baseline"], report["completion"])
    full["scope"] = "including_preparation_and_supervisor_cleanup"
    report["sampling_full"] = full
    statuses = report["rest_samples"] if args.rest_seconds else report["status_samples"]

    def active(snapshot):
        return snapshot["state"] == "active" and (args.rest_seconds > 0 or
            snapshot.get("diagnostic", {}).get("stage") in (2, 3))

    indices = [index for index, snapshot in enumerate(statuses) if active(snapshot)]
    if len(indices) < 2:
        return {"passed": False, "scope": "observed_active_window",
                "error": "Fewer than two active sampling snapshots"}
    first_index, last_index = indices[0], indices[-1]
    first, last = statuses[first_index], statuses[last_index]
    result = sampling_delta(first, last)
    result.update(scope="observed_active_window", first_status_index=first_index,
                  last_status_index=last_index, baseline=first, last=last,
                  boundary_note="Counters before first active snapshot and after last active snapshot remain unassigned; this is not a complete energized-interval measurement.")
    if "criteria" not in result or "criteria" not in full:
        result["passed"] = False
        return result
    expected = args.rest_seconds or (args.drive_ms + args.observe_ms) * .001
    fraction = result["elapsed_seconds"] / expected
    result.update(requested_active_seconds=expected, observed_fraction=fraction,
                  unobserved_seconds=max(0., expected - result["elapsed_seconds"]))
    result["criteria"].update(
        continuous_observed_active=all(active(row) for row in statuses[first_index:last_index + 1]),
        active_coverage_at_least_85_percent=.85 <= fraction <= 1.05)
    if not args.rest_seconds:
        result["criteria"].update(drive_and_release_observed=first["diagnostic"]["stage"] == 2 and
                                  last["diagnostic"]["stage"] == 3)
    # Do not hide a real recovery, transport fault, incoherent pair, or elevated
    # rejection ratio in the unobserved edges merely by trimming the interval.
    full_guards = {key: full["criteria"][key] for key in (
        "counter_interval_valid", "rejection_below_one_percent", "transport_integrity",
        "pair_coherent", "feedback_uninterrupted")}
    result["full_interval_guards"] = full_guards
    result["criteria"]["full_interval_guards"] = all(full_guards.values())
    result["outside_observed_window_counter_delta"] = {
        key: full["counter_delta"][key] - result["counter_delta"][key] for key in COUNTERS}
    result["passed"] = all(result["criteria"].values())
    return result


def summarize_rest(samples, args):
    if not samples:
        return {"passed": False, "error": "No rest samples"}
    angle_span = max(row["angle"] for row in samples) - min(row["angle"] for row in samples)
    peak_speed = max(abs(row["velocity"]) for row in samples)
    peak_target = max(abs(row["target"]) for row in samples)
    criteria = {"no_self_start": angle_span <= .05 and peak_speed <= .3,
                "zero_target": peak_target <= 1e-7,
                "continuous_active_state": all(row["state"] == "active" for row in samples)}
    if args.mode == 16:
        criteria["zero_iq_loop_enabled"] = all(row.get("quiet_output") is False for row in samples)
        # Earlier firmware has no map_weight. Require the full v33 rest
        # state whenever it is reported, even if opposing targets cancel.
        if any("map_weight" in row.get("frictionless", {}) for row in samples):
            criteria["flywheel_disengaged"] = all(
                all(row.get("frictionless", {}).get(key) == 0
                    for key in ("phase", "reference", "feedforward", "correction", "map_weight",
                                "feedback_weight", "angle_compensation", "unloading"))
                for row in samples)
    return {"passed": all(criteria.values()), "criteria": criteria,
            "angle_span": angle_span, "peak_speed": peak_speed, "peak_target": peak_target}


def high_speed_preflight(status, velocity):
    require(status.get("diagnostic", {}).get("high_speed_flick_supported") is True,
            "Verified high-speed diagnostic firmware required")
    require(status.get("calibration_quality", {}).get("verified") and
            status["calibration"].get("pole_pairs") == 7 and
            status.get("current_observer", {}).get("mode") == "ekf_ff",
            "Verified seven-pole-pair calibration and ekf_ff required")
    require(status.get("bus_voltage_valid") and
            status.get("frictionless", {}).get("max_hold_speed", 0) >= abs(velocity),
            "Insufficient measured bus voltage for this stage")
    require(abs(status["velocity"]) <= .25 and abs(status["velocity_fast"]) <= 2,
            "Rotor must be stationary")


def valid_current_trace(rows, count):
    # The verified 20k65 path uses half_period=2000 and duty=1-compare/2000.
    # Reject truncated pages, bad ADC timing and out-of-profile carrier values.
    return count > 0 and len(rows) == count and all(
        isinstance(row, list) and len(row) == len(CURRENT_COLUMNS) and
        all(type(x) in (float, int) and math.isfinite(x) for x in row) and
        45 <= row[2] <= 55 and row[4] > 0 and all(700 <= cmp <= 2000 for cmp in row[5:14])
        for row in rows)


def high_speed_health(report):
    diagnostic = report["completion"]["diagnostic"]
    checks = dict(current_trace=valid_current_trace(report.get("current_trace", []), diagnostic["count"]),
                  control_rate=(report["sampling"].get("effective_control_hz") or 0) >= 4900,
                  command_rate=(report["sampling"].get("committed_control_hz") or 0) >= 4900,
                  full_rate_reference=diagnostic.get("lost_hold") is False and
                  diagnostic.get("tracking_samples", 0) >= 47500,
                  full_rate_ripple=diagnostic.get("tracking_speed_std", math.inf) <= .35,
                  voltage_headroom=diagnostic.get("saturated_samples") == 0,
                  current_headroom=diagnostic.get("limited_samples") == 0,
                  phase_current=diagnostic.get("peak_current", math.inf) <= report["request"]["runtime_current"],
                  speed_guard=diagnostic["peak_speed"] <= abs(report["request"]["velocity"]) + 10,
                  observer_valid=report["completion"]["current_observer"]["invalid"] == 0)
    active = [row for row in report["status_samples"] if row["state"] == "active"]
    checks["voltage_capacity"] = bool(active) and all(
        row["bus_voltage_valid"] and row["frictionless"]["max_hold_speed"] >= abs(report["request"]["velocity"])
        for row in active)
    if "min_hold_speed" in diagnostic:
        checks["guard_capacity"] = diagnostic["min_hold_speed"] >= abs(report["request"]["velocity"])
    checks["no_coast"] = all(not row["frictionless"]["coasting"] for row in active)
    return checks


def run_check(args):
    args = copy.copy(args)
    report = {"passed": False, "hold_passed": False, "samples": [], "rest_samples": [], "status_samples": [],
              "columns": COLUMNS, "cleanup_errors": [], "transport_errors": [],
              "request": {key: getattr(args, key) for key in
                          ("mode", "profile", "touch_velocity", "with_cogging", "require_flywheel",
                           "velocity", "current", "runtime_current", "drive_ms", "observe_ms",
                           "rest_seconds", "min_start_speed", "max_drift_ratio", "require_hold")}}
    if args.profile == "high_speed_flick":
        report["current_trace_columns"] = CURRENT_COLUMNS
    device = original = initial = None
    restore_needed = False
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive create preserves every prior failure and avoids touching hardware
    # if the requested evidence path already exists.
    with args.output.open("x", encoding="utf-8") as output:
        def request(op, config=None, **parameters):
            if op == "configure" and config is not None:
                config = common_configuration(config)
            try:
                return device.request(op, config, **parameters)
            except Exception as error:
                report["transport_errors"].append({"op": op, "error": str(error)})
                raise

        def check(snapshot, expected_fault="none"):
            require(snapshot["fault"] == expected_fault, "Device fault: " + snapshot["fault"])
            require(snapshot["calibration"] == initial["calibration"], "Calibration changed")
            require(snapshot.get("calibration_quality") == initial.get("calibration_quality"), "Calibration quality changed")
            require(snapshot.get("app_elf_sha256") == initial.get("app_elf_sha256"), "Firmware changed")
            require(snapshot["uptime_ms"] >= initial["uptime_ms"], "Device reset during test")
            require(not snapshot.get("sampling_restart_required", False), "Sampling restart required")

        def read_frozen(snapshot):
            count = snapshot["diagnostic"]["count"]
            require(isinstance(count, int) and 0 < count <= 2048, "Invalid diagnostic sample count")
            while len(report["samples"]) < count:
                response = request("diagnostic_read", offset=len(report["samples"]))
                check(response, snapshot["fault"])
                page = response["diagnostic"]
                require(page.get("offset") == len(report["samples"]) and page.get("samples"), "Invalid diagnostic page")
                if args.profile == "high_speed_flick":
                    traces = page.get("current_trace", [])
                    require(len(traces) == len(page["samples"]), "Missing current trace")
                    report.setdefault("current_trace", []).extend(traces)
                report["samples"].extend(page["samples"])
                require(len(report["samples"]) <= count, "Diagnostic page exceeds frozen count")

        try:
            device = Knob(args.port)
            device.serial.timeout = .005
            initial = request("status")
            report["initial"] = initial
            require(initial["state"] == "idle" and initial["fault"] == "none", "Idle fault-free board required")
            require(initial["calibration"]["valid"], "Valid calibration required")
            require(args.rest_seconds > 0 or "diagnostic" in initial, "CONFIG_KNOB_DIAGNOSTICS build required")
            if args.profile == "high_speed_flick":
                high_speed_preflight(initial, args.velocity)
            original = copy.deepcopy(initial["config"])
            args.direction = initial["calibration"]["direction"]
            if args.keep_runtime_current:
                args.runtime_current = min(original["current_limit"], .8)
                report["request"]["runtime_current"] = args.runtime_current
                require(args.current <= args.runtime_current + 1e-7, "Stimulus exceeds existing current limit")
            require(args.runtime_current <= original["current_limit"] + 1e-7, "Runtime budget exceeds existing current limit")
            config = copy.deepcopy(original)
            config.update(mode=args.mode, damping=0, current_limit=args.runtime_current)
            if args.with_cogging:
                require(initial.get("cogging", {}).get("valid") and "cogging" in config,
                        "A validated cogging map is required")
                cogging = config["cogging"]
                require(cogging["gain"] > 0 and cogging["current_limit"] > 0,
                        "Cogging gain and limit must be nonzero")
                cogging.update(enabled=True, mode_mask=cogging["mode_mask"] | (1 << 16))
            for name in ("friction", "viscous", "scale", "hold_kp", "hold_ki"):
                value = getattr(args, name)
                if value is not None:
                    require("frictionless" in config, "Firmware lacks frictionless configuration")
                    config["frictionless"][name] = value
            if args.profile == "compensated":
                table = config.get("cogging", {})
                require(initial.get("cogging", {}).get("valid") and table.get("enabled") and
                        table.get("mode_mask", 0) & (1 << 16) and table.get("gain", 0) > 0 and
                        table.get("current_limit", 0) > 0 and config["frictionless"]["scale"] > 0,
                        "compensated needs a valid, enabled mode 16 map and nonzero scale")
            restore_needed = True  # configure may succeed even if its reply times out.
            configured = request("configure", config)
            report["configured"] = configured
            check(configured)
            baseline = request("status")
            report["baseline"] = baseline
            check(baseline)
            if args.profile == "high_speed_flick":
                high_speed_preflight(baseline, args.velocity)
                require(baseline["config"]["frictionless"]["scale"] > 0, "Nonzero flywheel scale required")
            if args.rest_seconds > 0:
                request("enable")
                active = device.wait_active()
                check(active)
                require(abs(active["velocity"]) < .3, "Rest test requires stationary rotor")
                until = time.monotonic() + args.rest_seconds
                while True:
                    snapshot = request("status")
                    report["rest_samples"].append(snapshot)
                    check(snapshot)
                    require(snapshot["state"] == "active", "Rest test left active state")
                    if time.monotonic() >= until:
                        break
                    time.sleep(.025)
                report["rest"] = summarize_rest(report["rest_samples"], args)
                report["completion"] = request("disable")
                report["execution_passed"] = report["rest"]["passed"]
            else:
                request("diagnose", mode=args.mode, velocity=args.velocity, current=args.current,
                        drive_ms=args.drive_ms, observe_ms=args.observe_ms,
                        **({"touch_velocity": args.touch_velocity} if args.profile == "touch" else {}),
                        **({"profile": args.profile} if args.profile != "normal" else {}))
                until = time.monotonic() + (args.drive_ms + args.observe_ms) * .001 + 3
                previous_stage = -1
                while True:
                    snapshot = request("status")
                    report["status_samples"].append(snapshot)
                    report["completion"] = snapshot
                    check(snapshot)
                    diagnostic = snapshot["diagnostic"]
                    if diagnostic["stage"] != previous_stage:
                        print(json.dumps({"state": snapshot["state"], "fault": snapshot["fault"],
                                          **diagnostic}), flush=True)
                        previous_stage = diagnostic["stage"]
                    if not diagnostic["busy"]:
                        break
                    require(time.monotonic() < until, "On-board diagnostic deadline exceeded")
                    time.sleep(.025)
                require(snapshot["state"] == "idle" and diagnostic["stage"] == 4, "Diagnostic did not complete")
                read_frozen(snapshot)
                report["trace"] = summarize_trace(report["samples"], args)
                report["hold_passed"] = report["trace"]["hold_passed"]
                report["execution_passed"] = all(report["trace"]["criteria"].values())
            report["sampling"] = sampling_windows(report, args)
            if args.profile == "high_speed_flick" and args.require_flywheel:
                report["high_speed_checks"] = high_speed_health(report)
                report["execution_passed"] &= all(report["high_speed_checks"].values())
            report["measurement_complete"] = True
        except BaseException as error:
            report["error"] = str(error) or type(error).__name__
        finally:
            if device is not None:
                try:
                    stopped = request("disable")
                    # The diagnostic supervisor restores its config after its
                    # motor-task stop. Let it finish before restoring our backup.
                    deadline = time.monotonic() + 2
                    while stopped.get("diagnostic", {}).get("busy", False):
                        require(time.monotonic() < deadline, "Diagnostic cleanup still busy")
                        time.sleep(.025)
                        stopped = request("status")
                    report["stopped"] = stopped
                    if restore_needed and stopped["state"] == "fault":
                        # Firmware rejects configure in the latched fault state.
                        # Preserve its cause, the pre-test RAM config and final status.
                        report["restore_pending"] = stopped["config"] != original
                    elif restore_needed:
                        require(stopped["state"] == "idle", "Cannot restore while energized")
                        report["restored"] = request("configure", original)
                    final = request("status")
                    report["final"] = final
                    if initial is not None:
                        # An aborted run is always a failure. Preserve the
                        # frozen pre-trip evidence without clearing the latch.
                        diag = final.get("diagnostic", {})
                        if (args.profile == "high_speed_flick" and restore_needed and
                                final["state"] == "fault" and final["duty"] == [0, 0, 0] and
                                diag.get("stage") == 5 and not diag["busy"] and diag.get("count") and
                                not report["samples"]):
                            read_frozen(final)
                        check(final)
                        require(final["state"] == "idle" and final["duty"] == [0, 0, 0], "Final output not disabled")
                        if original is not None:
                            require(final["config"] == original, "Original RAM configuration not restored")
                    report["cleanup_passed"] = initial is not None
                except BaseException as error:
                    report["cleanup_errors"].append(str(error) or type(error).__name__)
                try:
                    device.close()
                except BaseException as error:
                    report["cleanup_errors"].append("close: " + str(error))
                report["unparsed_lines"] = getattr(device, "unparsed_lines", [])
            report["passed"] = bool(report.get("measurement_complete") and report.get("execution_passed")
                and report.get("sampling", {}).get("passed") and report.get("cleanup_passed")
                and not report.get("error") and not report["cleanup_errors"]
                and (not args.require_hold or report["hold_passed"]))
            json.dump(report, output, indent=2, allow_nan=False)
            output.write("\n")
    print(json.dumps({"passed": report["passed"], "hold_passed": report["hold_passed"],
                      "trace": report.get("trace"), "rest": report.get("rest"),
                      "error": report.get("error"), "cleanup_errors": report["cleanup_errors"]}), flush=True)
    return report


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM7")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", type=int, choices=(0, 16), default=16)
    parser.add_argument("--profile", choices=("normal", "compensated", "flick", "touch", "high_speed_flick"), default="normal",
                        help="normal uses speed PI, compensated adds the enabled map to speed PI, "
                         "flick drives a virtual fingertip, touch adds a second contact at 600 ms, "
                         "high_speed_flick uses a 250 ms launch on the secured unloaded rig")
    parser.add_argument("--sweep", action="store_true",
                        help="Strict high_speed_flick only. Run both directions twice at each safe stage, stopping on failure")
    parser.add_argument("--touch-velocity", type=float, help="Second fingertip speed, use 0 to press to rest")
    parser.add_argument("--with-cogging", action="store_true",
                        help="Temporarily enable a valid map for mode 16, preserving the user limit")
    parser.add_argument("--velocity", type=float,
                        help="Signed request (default +10). For --sweep, the last positive stage (default 100)")
    parser.add_argument("--current", type=float, default=.1)
    parser.add_argument("--runtime-current", type=float,
                        help="Runtime budget .02..0.8 A. Default is the existing budget capped at .8 A for "
                             "high_speed_flick, or --current for other profiles. Cannot raise the existing limit")
    parser.add_argument("--drive-ms", type=int)
    parser.add_argument("--observe-ms", type=int)
    parser.add_argument("--rest-seconds", type=float, default=0, help="Instead of drive/release, observe without a stimulus (0..60 s)")
    parser.add_argument("--min-start-speed", type=float, help="Minimum signed initial release speed; default max(0.6, |requested|/4)")
    parser.add_argument("--max-drift-ratio", type=float, default=.2, help="Speed-retention tolerance, with a 0.5 rad/s floor")
    parser.add_argument("--require-hold", action="store_true")
    parser.add_argument("--require-flywheel", action="store_true",
                        help="Require 10 s of fixed-reference rotation with <=5%% drift and <=0.35 rad/s ripple")
    for name in ("friction", "viscous", "scale", "hold-kp", "hold-ki"):
        parser.add_argument("--" + name, type=float)
    args = parser.parse_args(argv)
    high_speed = args.profile == "high_speed_flick"
    if args.velocity is None:
        args.velocity = 100 if args.sweep else 10
    if args.drive_ms is None:
        args.drive_ms = 600 if high_speed else 2000
    if args.observe_ms is None:
        args.observe_ms = 10000 if high_speed else 5000
    if high_speed:
        if args.mode != 16 or args.rest_seconds or args.current > .12 or not 250 <= args.drive_ms <= 1200:
            parser.error("high_speed_flick needs mode 16, <=0.12 A, 250..1200 ms and no rest test")
        if args.observe_ms == 10000:
            args.require_flywheel = True
    if args.sweep and (not high_speed or args.observe_ms != 10000):
        parser.error("--sweep needs high_speed_flick with 10000 ms observation")
    if args.sweep and (args.velocity not in SWEEP_SPEEDS or args.min_start_speed is not None):
        parser.error("--sweep uses a per-stage minimum and ends at --velocity in " + str(SWEEP_SPEEDS))
    minimum = 10 if high_speed else .3 if args.profile == "flick" else 1
    maximum = 100 if high_speed else 30
    if not math.isfinite(args.velocity) or not minimum <= abs(args.velocity) <= maximum:
        parser.error(f"--velocity magnitude must be {minimum}..{maximum} rad/s")
    if not math.isfinite(args.current) or not .02 <= args.current <= .15:
        parser.error("--current must be .02..0.15 A")
    args.keep_runtime_current = high_speed and args.runtime_current is None
    if args.runtime_current is None:
        args.runtime_current = args.current
    if not math.isfinite(args.runtime_current) or not .02 <= args.runtime_current <= .8:
        parser.error("--runtime-current must be .02..0.8 A")
    if not 50 <= args.drive_ms <= 3000 or not 500 <= args.observe_ms <= 10000:
        parser.error("--drive-ms must be 50..3000 and --observe-ms 500..10000")
    if not math.isfinite(args.rest_seconds) or not 0 <= args.rest_seconds <= 60:
        parser.error("--rest-seconds must be 0..60")
    if args.require_flywheel:
        if args.mode != 16 or args.observe_ms != 10000:
            parser.error("--require-flywheel requires --mode 16 --observe-ms 10000")
        args.require_hold = True
    if args.with_cogging and args.mode != 16:
        parser.error("--with-cogging requires mode 16")
    if args.profile == "flick" and abs(args.velocity) < 1.25 and args.require_hold:
        parser.error("Slow turns below 1.25 rad/s test assistance without speed hold")
    if args.profile == "touch":
        if args.touch_velocity is None or not abs(args.touch_velocity) <= 12 or args.drive_ms < 650 or args.require_hold:
            parser.error("touch needs --touch-velocity in [-12,12], >=650 ms of drive and no --require-hold")
        if abs(args.velocity) < 1.25 or 0 < abs(args.touch_velocity) < 1.25:
            parser.error("Touch tracking requires at least 1.25 rad/s. Use --touch-velocity 0 for a stop")
    elif args.touch_velocity is not None:
        parser.error("--touch-velocity requires --profile touch")
    if args.profile in ("flick", "touch", "compensated") and (args.mode != 16 or args.rest_seconds or
            abs(args.velocity) > 12 or args.current > .12 or args.drive_ms > 1200):
        parser.error("flywheel profiles require mode 16, <=12 rad/s, <=0.12 A, <=1200 ms and no rest test")
    if args.require_hold and args.rest_seconds:
        parser.error("--require-hold cannot be used with --rest-seconds")
    if not args.rest_seconds and args.current > args.runtime_current:
        parser.error("--current must not exceed --runtime-current")
    if args.min_start_speed is None:
        args.min_start_speed = max(.6, abs(args.velocity) * .25)
    if not math.isfinite(args.min_start_speed) or not .2 < args.min_start_speed <= maximum:
        parser.error(f"--min-start-speed must be >0.2 and <={maximum} rad/s")
    if not math.isfinite(args.max_drift_ratio) or not 0 < args.max_drift_ratio <= 1:
        parser.error("--max-drift-ratio must be >0 and <=1")
    for name in ("friction", "viscous", "scale", "hold_kp", "hold_ki"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value < 0):
            parser.error("--" + name.replace("_", "-") + " must be finite and nonnegative")
    return args


SWEEP_SPEEDS = (10, 25, 40, 60, 75, 80, 90, 100)


def run_sweep(args):
    """One exclusive record per trial. A failed trial ends the staircase."""
    args.output.parent.mkdir(parents=True, exist_ok=True)
    summary = {"passed": False, "requested_through_rad_s": args.velocity, "verified_through_rad_s": 0, "trials": []}
    with args.output.open("x", encoding="utf-8") as out:
        try:
            for speed in SWEEP_SPEEDS:
                if speed > args.velocity:
                    break
                for trial in range(1, 3):
                    for sign in (1, -1):
                        velocity = speed * sign
                        run = copy.copy(args)
                        run.sweep = False
                        run.velocity = velocity
                        run.min_start_speed = speed * .9
                        run.output = args.output.with_name(f"{args.output.stem}-{velocity:+d}-{trial}.json")
                        print(f"Stage {velocity:+d} rad/s, trial {trial}/2", flush=True)
                        result = run_check(run)
                        final = result.get("final", {})
                        entry = {"velocity": velocity, "trial": trial, "file": run.output.name,
                                 "passed": result["passed"], "bus_voltage": final.get("bus_voltage"),
                                 "min_bus_voltage": final.get("diagnostic", {}).get("min_bus_voltage"),
                                 "min_hold_speed": final.get("diagnostic", {}).get("min_hold_speed"),
                                 "max_hold_speed": final.get("frictionless", {}).get("max_hold_speed"),
                                 "high_speed_checks": result.get("high_speed_checks"),
                                 "error": result.get("error"), "trace": result.get("trace")}
                        summary["trials"].append(entry)
                        if not result["passed"]:
                            summary["stopped_at_rad_s"] = velocity
                            return summary
                        # Never reverse an already moving rotor. The next
                        # preflight independently checks both encoder estimates.
                        if speed != args.velocity or trial != 2 or sign != -1:
                            time.sleep(1.)
                summary["verified_through_rad_s"] = speed
            summary["passed"] = True
        finally:
            json.dump(summary, out, indent=2, allow_nan=False)
            out.write("\n")
    return summary


if __name__ == "__main__":
    options = parse_args()
    result = run_sweep(options) if options.sweep else run_check(options)
    raise SystemExit(0 if result["passed"] else 1)
