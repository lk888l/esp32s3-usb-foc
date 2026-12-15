#!/usr/bin/env python3
"""Compare raw PI, EKF and EKF + winding feedforward on the same unloaded 22008.

Requires a secured, unloaded rotor, a valid calibration and a diagnostic image
built with KNOB_CURRENT_TRACE. Each run is a firmware-bounded fixed-angle Id
test. The script never saves, calibrates, changes gains or enables haptics.
"""
import argparse
import json
import math
from pathlib import Path
import statistics
import time

from knobctl import Knob


MODES = ("raw", "ekf", "ekf_ff")
DRIVE_MS = 950
OBSERVE_MS = 150


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def measure_steps(samples, trace, current, drive_ms=DRIVE_MS):
    """Use only the unfiltered Id samples for all tracking metrics."""
    require(0.05 <= current <= 0.25, "Invalid step amplitude")
    require(len(samples) == len(trace) and len(samples) >= 400, "Incomplete trace")
    require(all(len(row) == 17 and all(map(math.isfinite, row)) for row in samples)
            and all(len(row) == 20 and all(map(math.isfinite, row)) for row in trace),
            "Invalid d-axis trace rows")
    require(all(a[0] < b[0] for a, b in zip(samples, samples[1:])), "Non-monotonic capture")
    begin = drive_ms * 1000 - 80000
    levels = [[], []]
    edges = [[], []]
    tracking_sq, plateau_sq = [], []
    for i, row in enumerate(samples):
        elapsed = row[0] - begin
        if not 0 <= elapsed < 80000:
            continue
        level = int(elapsed // 2600) % 2
        require((int(row[9]) & 255) == 2 and abs(row[16] - current * (1 if level else .25)) < 1e-5,
                "Missing or limited demand")
        error_sq = ((row[5] - row[16]) * 1000) ** 2
        tracking_sq.append(error_sq)
        if elapsed % 2600 >= 1200:
            levels[level].append(row[5])
            plateau_sq.append(error_sq)
        # Align edges at the first sample that requested the new level.
        # Use only complete, consecutive 5 kHz windows for the waveform.
        if not i or abs(row[16] - samples[i-1][16]) < .5 * current or i + 12 > len(samples):
            continue
        if any(abs(r[16] - row[16]) > 1e-5 for r in samples[i:i+12]):
            continue
        if all((int(trace[j][1]) - int(trace[j-1][1])) % (1 << 32) == 4
               and 185 <= (int(trace[j][0]) - int(trace[j-1][0])) % (1 << 32) <= 215
               for j in range(i, i+12)):
            edges[level].append([r[5] for r in samples[i:i+12]])
    require(min(map(len, levels)) >= 75 and min(map(len, edges)) >= 8, "Too few complete steps")
    low, high = map(statistics.mean, levels)
    # On this PWM schedule the first two ADC pairs predate application
    # of the new duty. Score the next four pairs from each complete edge
    # separately, retaining the full-window error and all plateau data.
    early_sq = [((sample - target) * 1000) ** 2
                for rows, target in zip(edges, (.25 * current, current))
                for row in rows for sample in row[2:6]]
    falling, rising = [[round(statistics.mean(v)*1000, 3) for v in zip(*rows)] for rows in edges]
    return {
        "plateau_count": list(map(len, levels)), "step_count": list(map(len, edges)),
        "low_ma": low * 1000, "high_ma": high * 1000,
        "step_gain": (high - low) / (.75 * current),
        "mean_plateau_error_ma": 500 * (abs(low - .25 * current) + abs(high - current)),
        "plateau_rmse_ma": math.sqrt(statistics.mean(plateau_sq)),
        "tracking_rmse_ma": math.sqrt(statistics.mean(tracking_sq)),
        "tracking_count": len(tracking_sq),
        "early_count": len(early_sq), "early_rmse_ma": math.sqrt(statistics.mean(early_sq)),
        "falling_ma": falling, "rising_ma": rising,
        "max_rising_ma": max(rising), "min_falling_ma": min(falling),
    }


def summarize_runs(runs):
    """Average levels across trials, but pool squared errors by sample count."""
    result = {}
    for mode in MODES:
        metrics = [run["metrics"] for run in runs if run["mode"] == mode]
        require(metrics, "Missing feedback mode")
        entry = {key: statistics.mean(m[key] for m in metrics)
                 for key in ("low_ma", "high_ma", "step_gain", "mean_plateau_error_ma")}
        for i, direction in enumerate(("falling", "rising")):
            weights = [m["step_count"][i] for m in metrics]
            entry[direction + "_edges"] = sum(weights)
            entry[direction + "_400us_ma"] = sum(
                w * m[direction + "_ma"][2] for w, m in zip(weights, metrics)) / sum(weights)
        for section in ("plateau", "tracking", "early"):
            weights = [sum(m["plateau_count"]) if section == "plateau" else m[section + "_count"]
                       for m in metrics]
            key = section + "_rmse_ma"
            entry[key] = math.sqrt(sum(w * m[key]**2 for w, m in zip(weights, metrics)) / sum(weights))
            entry[section + "_samples"] = sum(weights)
        result[mode] = entry
    return result


def idle(s):
    require(s["state"] == "idle" and s["fault"] == "none" and s["duty"] == [0, 0, 0],
            "Device must be stopped and fault-free")
    require(not s["diagnostic"]["busy"], "Diagnostic still busy")


def preflight(s, current):
    require(s.get("diagnostic", {}).get("current_trace_supported")
            and s.get("current_observer", {}).get("available"), "Need the 20k65 current trace firmware")
    idle(s)
    require(s["calibration"]["valid"] and s["calibration"]["pole_pairs"] == 7,
            "Need valid 22008 calibration")
    require(s["bus_voltage_valid"] and s["adc_sample_valid"] and not s["sampling_restart_required"]
            and s["magnet"] == 0 and s["encoder_error"] == 0, "Invalid sensor state")
    require(not s["usb_wheel"]["enabled"] and abs(s["velocity"]) < .2, "Disable wheel and stop motion")
    require(.05 <= current <= min(.25, s["config"]["current_limit"]), "Invalid or excessive test current")
    require(s["current_observer"]["mode"] == "ekf_ff" or s["current_feedforward_ohms"] == 0,
            "Manual feedforward is already configured")


def unchanged(s, original):
    idle(s)
    for key in ("config", "calibration", "calibration_quality", "app_elf_sha256"):
        require(s[key] == original[key], key + " changed")


def capture(device, result, original, mode, current):
    before = device.request("observer", mode=mode)
    unchanged(before, original)
    require(before["current_observer"]["mode"] == mode, "Mode change not acknowledged")
    result["before"] = before
    result["request"] = dict(axis="d", mode=0, velocity=0, current=current,
                             drive_ms=DRIVE_MS, observe_ms=OBSERVE_MS, profile="step")
    device.request("diagnose", **result["request"])
    deadline = time.monotonic() + 6
    while time.monotonic() < deadline:
        time.sleep(.08)
        end = device.request("status")
        result["completion"] = end
        require(end["fault"] == "none", "Device fault: " + end["fault"])
        if not end["diagnostic"]["busy"]:
            break
    else:
        raise TimeoutError("Diagnostic timeout")
    unchanged(end, original)
    dg = end["diagnostic"]
    require(dg["axis"] == "d" and dg["stage"] == 4 and not dg["cancelled"], "Aborted diagnostic")
    require(end["sampling_recoveries"] == before["sampling_recoveries"] and
            end["encoder_failures"] == before["encoder_failures"], "Feedback interruption")
    obs = end["current_observer"]
    require(obs["mode"] == mode and not obs["invalid"], "Invalid observer status")
    if mode == "raw":
        require(obs["updates"] == obs["applied"] == 0, "Observer active during baseline")
    else:
        require(obs["applied"] > 4000 and obs["updates"] >= obs["applied"], "Insufficient EKF feedback")
    rows, trace = result["samples"], result["current_trace"]
    while len(rows) < dg["count"]:
        page = device.request("diagnostic_read", offset=len(rows))["diagnostic"]
        require(page.get("offset") == len(rows) and page.get("samples")
                and len(page["samples"]) == len(page.get("current_trace", [])), "Invalid page")
        rows.extend(page["samples"])
        trace.extend(page["current_trace"])
    require(len(rows) == dg["count"] and not device.unparsed_lines, "Invalid response length")
    require(all(bool(t[18]) == (mode != "raw" and t[17] in (2, 6) and (int(r[9]) & 255) == 2)
                for r, t in zip(rows, trace) if len(t) == 20 and len(r) == 17),
            "Observer used outside the regulated interval")
    result["metrics"] = measure_steps(rows, trace, current)


def run(args, report):
    require(1 <= args.trials <= 5, "Use 1 through 5 trials")
    device = Knob(args.port)
    original = None
    try:
        device.serial.timeout = .005
        s = report["initial"] = device.request("status")
        preflight(s, args.current)
        original = s
        for trial in range(args.trials):
            for mode in (MODES if trial % 2 == 0 else reversed(MODES)):
                entry = dict(trial=trial+1, mode=mode, samples=[], current_trace=[])
                report["runs"].append(entry)
                capture(device, entry, original, mode, args.current)
                m = entry["metrics"]
                print(f'{trial+1} {mode}  low={m["low_ma"]:.2f} mA, high={m["high_ma"]:.2f} mA, '
                      f'step gain={m["step_gain"]:.3f}, plateau RMSE={m["plateau_rmse_ma"]:.2f} mA, '
                      f'400-1000 us RMSE={m["early_rmse_ma"]:.2f} mA',
                      flush=True)
    finally:
        try:
            # Leave an existing session untouched if the initial checks failed.
            if original is not None:
                off = device.request("disable")
                report["stopped"] = off
                idle(off)
                previous = original["current_observer"]["mode"]
                if off["current_observer"]["mode"] != previous:
                    device.request("observer", mode=previous)
                final = report["final"] = device.request("status")
                unchanged(final, original)
                require(final["current_observer"]["mode"] == previous, "Mode not restored")
        finally:
            device.serial.close()
    # A completed acquisition need not show an improvement. Keep the measured
    # comparison independent of acquisition health.
    report["summary"] = summarize_runs(report["runs"])
    report["completed"] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--current", type=float, default=.16, help="High Id target in A (0.05 to 0.25)")
    parser.add_argument("--trials", type=int, choices=range(1, 6), default=1)
    args = parser.parse_args()
    report = {"completed": False, "runs": []}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as output:
        try:
            run(args, report)
        except BaseException as exc:
            report["error"] = str(exc) or type(exc).__name__
            raise
        finally:
            json.dump(report, output, allow_nan=False)


if __name__ == "__main__":
    main()
