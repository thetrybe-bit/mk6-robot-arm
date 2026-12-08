#!/usr/bin/env python3
"""Cross-platform launcher for the Project MK-VI V3.3 3D Digital Twin Console."""

import argparse
import json
import os
import socket
import subprocess
import sys
import urllib.request
import webbrowser

APP_DIR = os.path.dirname(os.path.abspath(__file__))
SERVER_SCRIPT = os.path.join(APP_DIR, "server.py")


def find_running_console(host: str, port_start: int, port_end: int) -> int | None:
    for port in range(port_start, port_end + 1):
        try:
            with urllib.request.urlopen(f"http://{host}:{port}/api/state", timeout=0.35) as resp:
                if resp.status == 200:
                    data = json.loads(resp.read().decode("utf-8"))
                    if isinstance(data, dict) and "mode" in data and "telemetry" in data:
                        return port
        except Exception:
            pass
    return None


def find_free_port(host: str, port_start: int, port_end: int) -> int | None:
    for port in range(port_start, port_end + 1):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            if sock.connect_ex((host, port)) != 0:
                return port
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description="Launch MK-VI V3.3 3D Console")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port-start", type=int, default=8765)
    parser.add_argument("--port-end", type=int, default=8785)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    print("=" * 60)
    print("🦾 Project MK-VI V3.3 · 3D Digital Twin Console")
    print("=" * 60)

    running_port = find_running_console(args.host, args.port_start, args.port_end)
    if running_port is not None:
        url = f"http://{args.host}:{running_port}"
        print(f"✅ Console is already running -> {url}")
        if not args.no_browser:
            webbrowser.open(url)
        return 0

    free_port = find_free_port(args.host, args.port_start, args.port_end)
    if free_port is None:
        print(f"❌ No free port found in {args.port_start}..{args.port_end}.")
        return 1

    cmd = [sys.executable, SERVER_SCRIPT, "--host", args.host, "--port", str(free_port)]
    if args.no_browser:
        cmd.append("--no-browser")
    print(f"🚀 Starting console on http://{args.host}:{free_port} ...")
    return subprocess.call(cmd, cwd=APP_DIR)


if __name__ == "__main__":
    raise SystemExit(main())
