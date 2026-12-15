#!/usr/bin/env python3
"""Verify Windows classifies the SmartKnob itself as a touchpad. No input or device writes.

Run locally, not via RDP (which omits devices from Raw Input). Exit 0: verified;
1: no matching touchpad; 2: Windows API unavailable or inconclusive. This checks
classification, not actual two-finger motion, application behavior or certification.
"""
import argparse
import ctypes as C
from ctypes import wintypes as W
import json
import sys


class RawDevice(C.Structure):
    _fields_ = [("handle", W.HANDLE), ("kind", W.DWORD)]


class HidInfo(C.Structure):
    _fields_ = [("vid", W.DWORD), ("pid", W.DWORD), ("version", W.DWORD),
                ("usage_page", W.USHORT), ("usage", W.USHORT)]


class Details(C.Union):
    _fields_ = [("hid", HidInfo), ("keyboard", W.DWORD * 6), ("mouse", W.DWORD * 4)]


class RawInfo(C.Structure):
    _fields_ = [("size", W.DWORD), ("kind", W.DWORD), ("details", Details)]


class PointerInfo(C.Structure):
    _fields_ = [("orientation", W.DWORD), ("handle", W.HANDLE), ("kind", W.UINT),
                ("monitor", W.HMONITOR), ("cursor", W.ULONG), ("contacts", W.USHORT),
                ("product", W.WCHAR * 520)]


def check():
    if sys.platform != "win32":
        raise OSError("Requires Windows desktop Raw Input and pointer APIs")
    user32 = C.WinDLL("user32", use_last_error=True)
    puint = C.POINTER(W.UINT)
    devices = user32.GetRawInputDeviceList
    devices.argtypes, devices.restype = [C.POINTER(RawDevice), puint, W.UINT], W.UINT
    raw_info = user32.GetRawInputDeviceInfoW
    raw_info.argtypes, raw_info.restype = [W.HANDLE, W.UINT, W.LPVOID, puint], W.UINT
    pointer_info = user32.GetPointerDevice
    pointer_info.argtypes, pointer_info.restype = [W.HANDLE, C.POINTER(PointerInfo)], W.BOOL

    count = W.UINT()
    error = W.UINT(-1).value
    if devices(None, C.byref(count), C.sizeof(RawDevice)) == error:
        raise C.WinError(C.get_last_error())
    raw = (RawDevice * count.value)()
    n = devices(raw, C.byref(count), C.sizeof(RawDevice))
    if n == error:
        raise C.WinError(C.get_last_error())
    matches = []
    for device in raw[:n]:
        if device.kind != 2:  # RIM_TYPEHID, not a legacy mouse/keyboard
            continue
        size = W.UINT(C.sizeof(RawInfo))
        info = RawInfo(size=size.value)
        if raw_info(device.handle, 0x2000000B, C.byref(info), C.byref(size)) == error:  # RIDI_DEVICEINFO
            raise C.WinError(C.get_last_error())
        hid = info.details.hid
        if (hid.vid, hid.pid, hid.usage_page, hid.usage) != (0x303A, 0x4005, 0x0D, 0x05):
            continue
        # GetPointerDevices() can hide touchpads from a non-touchpad-aware thread.
        # Instead, query the *same* identified Raw Input handle. An unrelated PTP,
        # or a matching collection with no pointer stack, is not a successful check.
        pointer = PointerInfo()
        if not pointer_info(device.handle, C.byref(pointer)):
            raise C.WinError(C.get_last_error())
        matches.append({"handle": hex(device.handle), "pointer_type": pointer.kind,
                        "max_contacts": pointer.contacts,
                        "verified": pointer.handle == device.handle and pointer.kind == 4})
    return {"status": "verified" if any(row["verified"] for row in matches) else "not_verified",
            "vid_pid": "303A:4005", "touchpad_devices": matches}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    try:
        result = check()
    except (OSError, AttributeError) as exc:
        result = {"status": "inconclusive", "error": str(exc)}
    if args.json:
        print(json.dumps(result, indent=2))
    else:
        print(f"303A:4005 as POINTER_DEVICE_TYPE_TOUCH_PAD: {result['status']}")
        if "error" in result:
            print(result["error"])
    sys.exit({"verified": 0, "not_verified": 1, "inconclusive": 2}[result["status"]])
