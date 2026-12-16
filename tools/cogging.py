#!/usr/bin/env python3
"""Calibrate, tune or export the SmartKnob mechanical-angle current map.

Only "calibrate" drives the unloaded rotor. No command writes NVS or clears
a fault. Persist a verified map/settings via a separate idle knobctl.py save.
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

from knobctl import Knob, common_configuration


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_supported(snapshot):
    require("cogging" in snapshot and "cogging_report" in snapshot and
            "cogging" in snapshot.get("config", {}), "Firmware lacks cogging compensation")


def summary(snapshot):
    """Keep the accepted map distinct from a cancelled or failed attempt."""
    result = {key: snapshot[key] for key in ("firmware", "encoder", "state", "fault", "duty")}
    status = snapshot["cogging"]
    result.update(calibration_verified=snapshot["calibration_quality"]["verified"],
                  config=snapshot["config"]["cogging"], cogging=status, report=snapshot["cogging_report"])
    if status["valid"]:
        result["accepted_speed_rms_reduction_pct"] = {
            direction: round(100 * (1 - on / off), 2)
            for direction, off, on in zip(("forward", "reverse"),
                                          status["speed_rms_off"], status["speed_rms_on"])
        }
    return result


def check_identity(initial, snapshot):
    check_supported(snapshot)
    require(snapshot.get("uptime_ms", -1) >= initial["uptime_ms"] and
            all(snapshot[key] == initial[key] for key in
                ("app_elf_sha256", "encoder", "calibration", "calibration_quality", "config")),
            "Device restarted or settings/calibration changed")


def calibrate(device, initial, progress, timeout=310.0):
    check_supported(initial)
    require(initial["state"] == "idle" and initial["fault"] == "none" and
            initial["duty"] == [0, 0, 0], "Idle, fault-free board required")
    require(initial["calibration"]["valid"] and initial["calibration_quality"]["verified"],
            "Verified electrical calibration required")
    require(math.isfinite(timeout) and 0 < timeout <= 310, "Invalid timeout")
    lease = initial.get("host_lease_ms", 0)
    interval = min(.2, lease / 4000) if lease else .2
    deadline = time.monotonic() + timeout
    stop = True
    try:
        # Never resend an energizing command after a lost acknowledgement.
        snapshot = device.request("calibrate_cogging", allow_error=True)
        if not snapshot["ok"]:
            stop = False
            raise RuntimeError(snapshot["error"])
        while True:
            check_identity(initial, snapshot)
            progress(snapshot)
            report = snapshot["cogging_report"]
            if snapshot["state"] == "fault":
                raise RuntimeError(snapshot["fault"])
            if not report["busy"]:
                require(snapshot["state"] == "idle" and snapshot["duty"] == [0, 0, 0], "Drive did not stop")
                stop = False
                require(report["passed"] and not report["cancelled"] and report["error"] == "none" and
                        report["pass"] == report["passes"] and snapshot["cogging"]["valid"],
                        "Cogging calibration failed: " + report["error"])
                return snapshot
            require(snapshot["state"] in ("offsets", "sweep", "settle"), "Unexpected calibration state")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Cogging calibration deadline reached")
            time.sleep(min(interval, remaining))
            snapshot = device.request("status")
    finally:
        if stop:
            # Keep the stop acknowledgement in the report even on Ctrl+C.
            # A missing reply must not be presented as a confirmed stop.
            try:
                stopped = device.request("disable")
            except Exception as error:
                raise RuntimeError("No disable reply, motor stop unconfirmed") from error
            require(stopped["state"] in ("idle", "fault") and stopped["duty"] == [0, 0, 0]
                    and not stopped["cogging_report"]["busy"], "Motor stop unconfirmed")
            progress(stopped)


def export_table(device, initial):
    check_supported(initial)
    require(initial["state"] == "idle" and initial["cogging"]["valid"], "Idle board and valid map required")
    status = initial["cogging"]
    count, unit = status["points"], status["unit_a"]
    require(count == 512 and unit == .0001, "Unknown cogging table format")
    values = []
    while len(values) < count:
        snapshot = device.request("cogging_read", offset=len(values))
        check_identity(initial, snapshot)
        page = snapshot["cogging"]
        require(snapshot["state"] == "idle" and all(page.get(key) == value for key, value in status.items())
                and page.get("offset") == len(values), "Cogging table changed during export")
        chunk = page.get("values")
        require(isinstance(chunk, list) and 0 < len(chunk) <= min(64, count - len(values))
                and all(type(v) is int and abs(v) <= 1000 for v in chunk), "Invalid cogging data")
        values.extend(chunk)
    peak = max(map(abs, values)) * unit
    rms = math.sqrt(sum(v*v for v in values) / count) * unit
    require(abs(sum(values)) <= count / 2 and abs(peak - status["peak"]) < 1e-6
            and abs(rms - status["rms"]) < 1e-6, "Exported map fails quality checks")
    return values


def write_table(output, initial, values, as_csv):
    unit = initial["cogging"]["unit_a"]
    if as_csv:
        writer = csv.writer(output)
        writer.writerow(("index", "mechanical_deg", "mechanical_rad", "current_a", "counts"))
        for i, value in enumerate(values):
            writer.writerow((i, i * 360 / len(values), i * math.tau / len(values), f"{value*unit:.4f}", value))
    else:
        record = {key: initial[key] for key in ("firmware", "app_elf_sha256", "encoder",
                                                 "calibration", "calibration_quality", "cogging")}
        record.update(config=initial["config"]["cogging"], sense_gain=initial["config"]["sense_gain"],
                      values=values)
        json.dump(record, output, allow_nan=False, indent=2)
        output.write("\n")


def mode_mask(value):
    if value == "all":
        return (1 << 17) - 1
    try:
        modes = {int(x) for x in value.split(",")}
    except ValueError as exc:
        raise argparse.ArgumentTypeError("Expected all or comma-separated mode numbers") from exc
    if not all(0 <= m < 17 for m in modes):
        raise argparse.ArgumentTypeError("Modes must be in [0,16]")
    return sum(1 << m for m in modes)


def configure(device, initial, changes):
    check_supported(initial)
    require(bool(changes), "Specify a setting to change")
    require(initial["state"] in ("idle", "active"), "Device is busy")
    config = common_configuration(initial["config"])
    config["cogging"].update(changes)
    c = config["cogging"]
    require(0 <= c["gain"] <= 1 and 0 <= c["current_limit"] <= .100000002, "Invalid gain or current")
    require(not c["enabled"] or initial["cogging"]["valid"], "Calibrate cogging before enabling")
    result = device.request("configure", config)
    for key, value in c.items():
        actual = result["config"]["cogging"][key]
        require(math.isclose(actual, value, abs_tol=1e-7), f"Unexpected {key} readback")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    commands = parser.add_subparsers(dest="op", required=True)
    commands.add_parser("status")
    scan = commands.add_parser("calibrate", help="Run an unloaded bidirectional scan (~3 min, up to 5 min)")
    scan.add_argument("--output", type=Path, help="New JSON file for evidence, including failures")
    tune = commands.add_parser("configure", help="Change RAM settings without starting the motor")
    tune.add_argument("--enabled", choices=("on", "off"))
    tune.add_argument("--static", choices=("on", "off"), help="Allow compensation at rest")
    tune.add_argument("--modes", type=mode_mask, help="all or comma-separated modes, e.g. 0,5,16")
    tune.add_argument("--gain", type=float, help="0 to 1")
    tune.add_argument("--limit-ma", type=float, help="0 to 100")
    export = commands.add_parser("export", help="Read all 512 signed values without moving")
    export.add_argument("--output", type=Path, required=True, help="New .csv or .json file")
    args = parser.parse_args()
    output = getattr(args, "output", None)
    if output:
        if args.op == "export" and output.suffix.lower() not in (".json", ".csv"):
            parser.error("Export path must end in .json or .csv")
        output.parent.mkdir(parents=True, exist_ok=True)
        if output.exists():
            parser.error(f"Output already exists: {output}")
    device = Knob(args.port)
    try:
        device.serial.timeout = .005
        initial = snapshot = device.request("status")
        check_supported(initial)
        if args.op == "calibrate":
            evidence = {"initial": initial, "samples": [], "passed": False}
            previous = None

            def progress(state):
                nonlocal previous
                report = state["cogging_report"]
                if not report["busy"]:
                    evidence["final"] = state
                evidence["samples"].append({key: state[key] for key in
                    ("state", "fault", "uptime_ms", "angle", "velocity", "velocity_fast",
                     "target", "iq", "id_current", "current_valid", "current_target_limit",
                     "current_limited", "bus_voltage", "control_hz", "control_max_us",
                     "rejected_samples", "adc_reject_counts", "timing_skips", "sampling_recoveries",
                     "pwm_deferred", "encoder_failures", "current_observer", "cogging_report")
                    if key in state})
                marker = (report["pass"], report["stage"])
                if marker != previous:
                    print(f'{report["elapsed_s"]:6.1f}s {report["pass"]:2d}/{report["passes"]} '
                          f'{report["stage"]} {report["target_speed"]:+.2f} rad/s', file=sys.stderr, flush=True)
                    previous = marker

            # Reserve the report before moving. A read-only directory or an
            # existing file must fail before a three-minute scan has started.
            stream = output.open("x", encoding="utf-8") if output else None
            try:
                snapshot = calibrate(device, initial, progress)
                evidence["passed"] = True
            except BaseException as error:
                evidence["error"] = str(error) or type(error).__name__
                raise
            finally:
                if stream is not None:
                    with stream:
                        json.dump(evidence, stream, allow_nan=False, indent=1)
        elif args.op == "configure":
            changes = {}
            for name, value in (("enabled", args.enabled), ("static_enabled", args.static)):
                if value is not None:
                    changes[name] = value == "on"
            if args.modes is not None:
                changes["mode_mask"] = args.modes
            if args.limit_ma is not None:
                changes["current_limit"] = args.limit_ma / 1000
            if args.gain is not None:
                changes["gain"] = args.gain
            snapshot = configure(device, initial, changes)
        elif args.op == "export":
            values = export_table(device, initial)
            with output.open("x", encoding="utf-8", newline="") as stream:
                write_table(stream, initial, values, output.suffix.lower() == ".csv")
        print(json.dumps(summary(snapshot), indent=2))
    finally:
        # Read-only commands and live tuning must not disable a running motor.
        device.serial.close()


if __name__ == "__main__":
    main()
