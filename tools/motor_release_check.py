#!/usr/bin/env python3
"""Run one bounded on-board FreeRTOS drive/release test (diagnostic build only)."""
import argparse
import json
import math
import time
from pathlib import Path
from knobctl import Knob


def landing_metrics(rows, initial_angle, travel, velocity, current_limit):
    """Quantify the first 100 ms from the encoder, independent of the current model."""
    if (not all(map(math.isfinite, (initial_angle, travel, velocity, current_limit)))
            or not .005 <= travel <= 1.2 or not 1 <= abs(velocity) <= 12 or current_limit <= 0):
        raise ValueError("Invalid travel parameters")
    if not rows or any(len(row) != 20 or not all(map(math.isfinite, row)) for row in rows):
        raise ValueError("Incomplete travel trace")
    start = rows[0][0]
    sign = math.copysign(1, velocity)
    if (rows[0][1] - initial_angle) * sign < travel - .002:
        raise ValueError("Travel not reached before handoff")
    if any(row[9] != int(row[9]) or (int(row[9]) & 255) != 3
           or abs(row[3]) > current_limit + 1e-5 for row in rows):
        raise ValueError("Expected limited, released q-axis samples")
    intervals = [b[0] - a[0] for a, b in zip(rows, rows[1:])]
    if not intervals or min(intervals) <= 0 or max(intervals) > 1000 or rows[-1][0] - start < 100000:
        raise ValueError("Trace does not cover a continuous 100 ms interval")
    window = [row for row in rows if row[0] - start < 100000]
    if len(window) < 475:
        raise ValueError("Too few control samples")
    tail = [row for row in window if row[0] - start >= 80000]
    distance = sum(abs(b[1] - a[1]) for a, b in zip(window, window[1:]))
    direct = abs(window[-1][1] - window[0][1])
    # Schmitt detection avoids counting consecutive sub-code estimates.
    last_sign = reversals = 0
    moving_us = 0
    for row in window:
        if abs(row[10]) >= 2:
            direction = 1 if row[10] > 0 else -1
            if last_sign and last_sign != direction:
                reversals += 1
            last_sign = direction
            moving_us = row[0] - start
    return dict(handoff_us=start, travel_rad=(rows[0][1] - initial_angle) * sign,
                final_rad=(window[-1][1] - initial_angle) * sign,
                initial_fast=window[0][10], peak_fast=max(abs(x[10]) for x in window),
                extra_path_deg=math.degrees(max(0, distance - direct)), reversals=reversals,
                last_moving_ms=moving_us / 1000, max_interval_us=max(intervals),
                peak_target=max(abs(x[3]) for x in window),
                peak_step=max(abs(b[3] - a[3]) for a, b in zip(window, window[1:])),
                tail_span_deg=math.degrees(max(x[1] for x in tail) - min(x[1] for x in tail)),
                tail_fast_rms=math.sqrt(sum(x[10]**2 for x in tail) / len(tail)))


def travel_tail(diagnostic, request, samples, trace):
    """Validate the handoff and the independent encoder summary covering the rest of the test."""
    handoff = diagnostic.get("travel_handoff_us", 0)
    if not 0 < handoff < request["drive_ms"] * 1000:
        raise ValueError("Travel timed out")
    if (not samples or not 0 <= samples[0][0] - handoff <= 1000
            or len(trace) != len(samples) or diagnostic.get("count") != len(samples)):
        raise ValueError("Incomplete handoff capture")
    n = diagnostic.get("tail_samples", 0)
    expected = (request["observe_ms"] - 100) * 2.5
    if not .95 * expected <= n <= 1.05 * expected:
        raise ValueError("Incomplete encoder tail")
    span, peak, rms = (diagnostic.get("tail_" + key, math.nan)
                       for key in ("span_rad", "peak_fast", "rms_fast"))
    if (not all(map(math.isfinite, (span, peak, rms))) or min(span, peak, rms) < 0
            or rms > peak + 1e-4):
        raise ValueError("Invalid encoder tail")
    return dict(samples=n, span_deg=math.degrees(span), peak_fast=peak, rms_fast=rms)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--mode", type=int, choices=range(17), default=1)
    parser.add_argument("--velocity", type=float, default=50)
    parser.add_argument("--current", type=float, default=.15)
    parser.add_argument("--drive-ms", type=int, default=300)
    parser.add_argument("--observe-ms", type=int, default=2500)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--require-cycle", action="store_true")
    parser.add_argument("--release-trace", action="store_true",
                        help="Capture every control tick across handoff (requires current trace firmware)")
    parser.add_argument("--travel-rad", type=float,
                        help="Hand off at this displacement (0.005..1.2 rad) or reach the drive timeout")
    parser.add_argument("--max-tail-speed", type=float,
                        help="Limit last 500 ms speed in rad/s. Travel checks fast speed from 100 ms after handoff.")
    args = parser.parse_args()
    if args.max_tail_speed is not None and (not math.isfinite(args.max_tail_speed) or args.max_tail_speed <= 0):
        parser.error("--max-tail-speed must be finite and positive")
    if args.travel_rad is not None:
        if (args.release_trace or not .005 <= args.travel_rad <= 1.2 or not 1 <= abs(args.velocity) <= 12
                or not .02 <= args.current <= .12 or not 50 <= args.drive_ms <= 600
                or not 500 <= args.observe_ms <= 10000):
            parser.error("Travel requires 1..12 rad/s, 0.02..0.12 A, 50..600 ms drive, 500..10000 ms observation and no --release-trace")
    if args.release_trace and args.max_tail_speed is not None:
        parser.error("A release trace covers the first braking pulses, not the settling tail")
    request = dict(mode=args.mode, velocity=args.velocity, current=args.current,
                   drive_ms=args.drive_ms, observe_ms=args.observe_ms)
    if args.release_trace:
        request["profile"] = "release"
    if args.travel_rad is not None:
        request.update(profile="travel", travel_rad=args.travel_rad)
    drive_requested = False
    device = Knob(args.port)
    device.serial.timeout = .005
    report = {"passed": False, "request": request, "samples": [],
              "columns": ["elapsed_us", "angle", "velocity", "target", "iq",
                          "id_current", "haptic_scale", "voltage_q", "phase_peak", "flags", "velocity_fast", "voltage_d",
                          "adc_raw_a", "adc_raw_b", "sample_start_tick", "sample_end_tick",
                          "hold_phase", "hold_reference", "hold_correction", "hold_feedforward"]}
    try:
        initial = device.request("status")
        report["initial"] = initial
        if initial["state"] != "idle" or initial["fault"] != "none" or not initial["calibration"]["valid"]:
            raise RuntimeError("Idle calibrated board required")
        if "diagnostic" not in initial:
            raise RuntimeError("CONFIG_KNOB_DIAGNOSTICS build required")
        if args.travel_rad is not None and (
            not initial["diagnostic"].get("travel_supported") or initial["usb_wheel"]["enabled"]
            or not initial["calibration_quality"]["verified"] or abs(initial["velocity"]) >= .2
            or initial["magnet"] or not initial["adc_sample_valid"] or not initial["bus_voltage_valid"]
            or initial["control_nominal_hz"] != 5000 or initial["encoder_nominal_hz"] != 2500
            or initial["sampling_restart_required"] or args.current > initial["config"]["current_limit"]
        ):
            raise RuntimeError("Need travel diagnostic, verified calibration, quiet shaft and valid sensors")
        drive_requested = True
        device.request("diagnose", **request)
        deadline = time.monotonic() + (args.drive_ms + args.observe_ms) / 1000 + 5
        previous_stage = -1
        while True:
            snapshot = device.request("status")
            diagnostic = snapshot["diagnostic"]
            if diagnostic["stage"] != previous_stage:
                print(json.dumps({"state": snapshot["state"], "fault": snapshot["fault"], **diagnostic}), flush=True)
                previous_stage = diagnostic["stage"]
            if not diagnostic["busy"]:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError("On-board test did not stop within deadline")
            time.sleep(.025)
        report["completion"] = snapshot
        count = diagnostic["count"]
        while len(report["samples"]) < count:
            page = device.request("diagnostic_read", offset=len(report["samples"]))["diagnostic"]
            if page.get("offset") != len(report["samples"]) or not page.get("samples"):
                raise RuntimeError("Invalid diagnostic sample page")
            report["samples"].extend(page["samples"])
            if args.release_trace or args.travel_rad is not None:
                report.setdefault("current_trace", []).extend(page.get("current_trace", []))
        if snapshot["state"] != "idle" or snapshot["fault"] != "none" or diagnostic["stage"] != 4:
            raise RuntimeError("Test aborted: " + snapshot["fault"])
        if snapshot["config"] != initial["config"]:
            raise RuntimeError("Original configuration was not restored")
        if snapshot["calibration"] != initial["calibration"]:
            raise RuntimeError("Accepted calibration changed during release test")
        if snapshot.get("encoder_failures") != initial.get("encoder_failures"):
            raise RuntimeError("Encoder failure count changed during release test")
        if args.require_cycle and not (diagnostic["muted_samples"] > 0 and diagnostic["recovered"]):
            raise RuntimeError("No complete on-board mute/recovery cycle")
        samples = report["samples"]
        if args.travel_rad is not None:
            report["after_100ms"] = travel_tail(diagnostic, request, samples, report.get("current_trace", []))
            report["tail_peak_speed"] = report["after_100ms"]["peak_fast"]
            report["landing"] = landing_metrics(samples, initial["angle"], args.travel_rad, args.velocity,
                                                initial["config"]["current_limit"])
            print(json.dumps(report["landing"]), flush=True)
        elif args.release_trace:
            handoff = args.drive_ms * 1000
            released = [row for row in samples if row[9] & 255 == 3]
            if (not released or not handoff - 4000 <= samples[0][0] < handoff or
                    len(report.get("current_trace", [])) != len(samples)):
                raise RuntimeError("Missing high-rate release trace")
            report["release_target_peak"] = max(abs(row[3]) for row in released)
            report["release_phase_peak"] = max(row[8] for row in released)
        elif samples:
            tail = [row for row in samples if row[0] >= samples[-1][0] - 500000]
            report["tail_peak_speed"] = max(abs(row[2]) for row in tail)
            report["tail_angle_span"] = max(row[1] for row in tail) - min(row[1] for row in tail)
        if args.max_tail_speed is not None:
            if not samples or (args.travel_rad is None and args.observe_ms < 1000):
                raise RuntimeError("Settling check needs samples and at least 1000 ms observation")
            if report["tail_peak_speed"] > args.max_tail_speed:
                raise RuntimeError(f"Did not settle: tail peak {report['tail_peak_speed']:.3f} rad/s")
        report["passed"] = True
    except Exception as error:
        report["error"] = str(error)
        raise
    finally:
        try:
            if drive_requested:
                device.close()
            else:
                device.serial.close()
        finally:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, indent=2) + "\n")
            print(json.dumps({"passed": report["passed"], "samples": len(report["samples"]),
                "request": request, "result": report.get("completion", {}).get("diagnostic"),
                "error": report.get("error")}), flush=True)


if __name__ == "__main__":
    main()
