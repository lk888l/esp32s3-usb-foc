#!/usr/bin/env python3
"""Check real USB wheel configuration without energizing the motor or saving NVS.

Stops motor and wheel, checks limits and state isolation, restores the original
RAM gain, and leaves both outputs off. A latched hardware fault is never cleared.
This verifies protocol/host negotiation, not physical scrolling or calibration.
"""
import argparse
import json
import math
import time
from pathlib import Path

from knobctl import Knob


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--require-high-resolution", action="store_true", help="Check the mouse collection's multiplier")
    parser.add_argument("--require-touchpad", action="store_true", help="Require host-selected PTP mode and an enabled surface")
    args = parser.parse_args()
    report = {"passed": False, "checks": [], "snapshots": [], "nvs_saved": False}
    device = baseline = None
    # Never overwrite evidence from a previous attempt.
    with args.output.open("x", encoding="utf-8") as output:
        try:
            device = Knob(args.port)
            report["initial"] = device.request("status")
            device.request("disable")
            baseline = device.request("wheel_disable")
            report["baseline"] = baseline
            require(baseline["duty"] == [0, 0, 0], "Motor did not stop")
            wheel = baseline["usb_wheel"]
            require(wheel.get("high_resolution_supported") is True, "High-resolution firmware required")
            require(wheel.get("resolution_multiplier") in (1, 120), "Invalid host resolution")
            if args.require_high_resolution:
                require(wheel["resolution_multiplier"] == 120, "Windows did not negotiate 120x resolution")
            report["checks"].append("host_resolution")
            if args.require_touchpad:
                require(wheel.get("output_mode") == "touchpad", "Host did not select Precision Touchpad mode")
                require(wheel.get("surface_enabled") is True, "Touchpad surface disabled by host")
                report["checks"].append("host_touchpad_mode")

            def check(snapshot):
                report["snapshots"].append(snapshot)
                for key in ("config", "calibration", "calibration_quality", "state", "fault", "duty"):
                    require(snapshot[key] == baseline[key], f"Wheel command changed {key}")
                state = snapshot["usb_wheel"]
                if args.require_touchpad:
                    require(state.get("output_mode") == "touchpad" and state.get("surface_enabled") is True,
                            "Lost the negotiated touchpad surface")
                    require(math.isclose(state["touchpad_units_per_turn"], 4320 * state["gain"], rel_tol=1e-6),
                            "Touchpad mapping incorrect")
                require(not state["enabled"], "Configuration enabled the wheel")
                # A stop may owe one final tip-up at the old position. It must never move the window.
                initial_wheel = report["initial"]["usb_wheel"]
                possible_lift = initial_wheel.get("output_mode") == "touchpad" and initial_wheel["enabled"]
                report_delta = (state["reports"] - wheel["reports"]) & 0xffffffff
                require(report_delta <= int(possible_lift) and state["steps"] == wheel["steps"],
                        "Disabled output reported motion or unexpected frames")
                require(snapshot["uptime_ms"] >= baseline["uptime_ms"], "Device rebooted")

            snapshot = baseline
            for gain in (.1, .25, .5, 1, 1.5, 3.3, 9.999999, 10):
                for _ in range(2):  # Duplicate commands are idempotent.
                    snapshot = device.request("wheel_configure", wheel={"gain": gain})
                    check(snapshot)
                    require(math.isclose(snapshot["usb_wheel"]["gain"], gain, rel_tol=1e-6), "Gain not acknowledged")
                    require(math.isclose(snapshot["usb_wheel"]["steps_per_turn"], 36 * gain, rel_tol=1e-6), "Mapping incorrect")
            report["checks"].append("gain_range_and_idempotence")
            previous = snapshot["usb_wheel"]["gain"]
            invalid = [({}, "wheel_config_required"), ({"wheel": None}, "wheel_config_required"),
                       ({"wheel": []}, "wheel_config_required"), ({"wheel": {}}, "wheel_gain_range")]
            invalid += [({"wheel": {"gain": value}}, "wheel_gain_range")
                        for value in (None, True, "1", -1, 0, .09999999, 10.000001, 1e300)]
            for parameters, error in invalid:
                snapshot = device.request("wheel_configure", allow_error=True, **parameters)
                check(snapshot)
                require(not snapshot["ok"] and snapshot["error"] == error, "Invalid gain accepted or wrong error")
                require(snapshot["usb_wheel"]["gain"] == previous, "Rejected command changed gain")
            report["checks"].append("malformed_configuration_rejected")
            device.request("wheel_configure", wheel={"gain": wheel["gain"]})
            device.serial.close()  # Closing CDC must not reset RAM configuration.
            device = Knob(args.port)
            time.sleep(.1)
            snapshot = device.request("status")
            check(snapshot)
            require(snapshot["usb_wheel"]["gain"] == wheel["gain"], "Reconnect changed gain")
            report["checks"].append("cdc_reconnect_preserves_gain")
            report["passed"] = True
        except Exception as error:
            report["error"] = str(error)
            raise
        finally:
            try:
                if device and device.serial.is_open:
                    device.request("disable")
                    device.request("wheel_disable")
                    if baseline and "gain" in baseline.get("usb_wheel", {}):
                        device.request("wheel_configure", wheel={"gain": baseline["usb_wheel"]["gain"]})
                    report["final"] = device.request("status")
            except Exception as error:
                report["passed"] = False
                report["cleanup_error"] = str(error)
                raise
            finally:
                if device:
                    device.serial.close()
                json.dump(report, output, ensure_ascii=False, indent=2)
                output.write("\n")
                print(json.dumps({key: report[key] for key in ("passed", "checks")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
