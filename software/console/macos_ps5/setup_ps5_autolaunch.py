#!/usr/bin/env python3
"""Install, inspect, or uninstall the zero-RAM macOS PS5 DualSense LaunchAgent for MK-VI."""

import argparse
import os
import plistlib
import subprocess
import sys

LABEL = "com.mk6.dualsense"
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
C_SRC = os.path.join(SCRIPT_DIR, "mk6_ps5_autolaunch.c")
BIN_PATH = os.path.join(SCRIPT_DIR, "mk6_ps5_autolaunch")
SH_PATH = os.path.join(SCRIPT_DIR, "launch_ps5_mode.sh")
PLIST_PATH = os.path.expanduser(f"~/Library/LaunchAgents/{LABEL}.plist")


def _gui_domain() -> str:
    return f"gui/{os.getuid()}"


def install() -> int:
    os.chmod(SH_PATH, 0o755)
    print(f"[1/3] Compiling {C_SRC} -> {BIN_PATH} ...")
    res = subprocess.run(
        ["/usr/bin/clang", "-O2", "-framework", "CoreFoundation", "-o", BIN_PATH, C_SRC],
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        print(res.stderr, file=sys.stderr)
        return res.returncode

    os.makedirs(os.path.dirname(PLIST_PATH), exist_ok=True)
    plist = {
        "Label": LABEL,
        "ProgramArguments": [BIN_PATH, SH_PATH],
        "RunAtLoad": False,
        "KeepAlive": False,
        "LaunchEvents": {
            "com.apple.iokit.matching": {
                "dualsense-std": {
                    "IOProviderClass": "IOHIDDevice",
                    "VendorID": 1356,
                    "ProductID": 3302,
                    "IOMatchLaunchStream": True,
                },
                "dualsense-edge": {
                    "IOProviderClass": "IOHIDDevice",
                    "VendorID": 1356,
                    "ProductID": 3570,
                    "IOMatchLaunchStream": True,
                },
            }
        },
        "StandardOutPath": "/tmp/mk6_ps5_agent.log",
        "StandardErrorPath": "/tmp/mk6_ps5_agent.err",
    }
    print(f"[2/3] Writing LaunchAgent {PLIST_PATH} ...")
    with open(PLIST_PATH, "wb") as f:
        plistlib.dump(plist, f)

    print(f"[3/3] Loading {LABEL} into {_gui_domain()} ...")
    subprocess.run(["launchctl", "bootout", f"{_gui_domain()}/{LABEL}"], capture_output=True)
    boot = subprocess.run(["launchctl", "bootstrap", _gui_domain(), PLIST_PATH], capture_output=True, text=True)
    if boot.returncode != 0:
        print(boot.stderr, file=sys.stderr)
        return boot.returncode
    print("Installed! Plug in PS5 DualSense via USB-C or Bluetooth to auto-launch MK-VI Cockpit (0 MB idle RAM).")
    return 0


def uninstall() -> int:
    subprocess.run(["launchctl", "bootout", f"{_gui_domain()}/{LABEL}"], capture_output=True)
    if os.path.exists(PLIST_PATH):
        os.remove(PLIST_PATH)
    print(f"Uninstalled LaunchAgent {LABEL}.")
    return 0


def status() -> int:
    print(f"Binary exists : {os.path.isfile(BIN_PATH)} ({BIN_PATH})")
    print(f"Plist exists  : {os.path.isfile(PLIST_PATH)} ({PLIST_PATH})")
    res = subprocess.run(["launchctl", "print", f"{_gui_domain()}/{LABEL}"], capture_output=True, text=True)
    if res.returncode == 0:
        lines = [ln.strip() for ln in res.stdout.splitlines() if any(k in ln for k in ("state =", "pid =", "runs =", "last exit code"))]
        print("launchctl     : LOADED")
        for ln in lines[:6]:
            print(f"  {ln}")
    else:
        print("launchctl     : NOT LOADED")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="MK-VI zero-RAM macOS PS5 DualSense LaunchAgent setup")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--install", action="store_true")
    group.add_argument("--uninstall", action="store_true")
    group.add_argument("--status", action="store_true")
    args = parser.parse_args()
    if args.install:
        return install()
    if args.uninstall:
        return uninstall()
    return status()


if __name__ == "__main__":
    raise SystemExit(main())
