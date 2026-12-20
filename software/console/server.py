#!/usr/bin/env python3
"""
Project MK-VI V3.4 · 3D 数字孪生控制台后端 (FastAPI + WebSocket)
支持：虚拟仿真 / 真机 ST-3215 双模式、6轴逆解、PS5手柄60Hz增量控、示教录放、同轴写字引擎与急停保护
"""

import argparse
import asyncio
import json
import os
import sys
import threading
import time
import webbrowser
from contextlib import asynccontextmanager

import uvicorn
from fastapi import FastAPI
from fastapi.staticfiles import StaticFiles

APP_DIR = os.path.dirname(os.path.abspath(__file__))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

from mk6_core import list_serial_ports, load_servo_config, save_servo_config  # noqa: E402,F401

from app import (  # noqa: E402,F401
    ArmController,
    ConnectReq,
    IKReq,
    JointsReq,
    PS5ConfigReq,
    PhysicsSpawnReq,
    PhysicsToggleReq,
    PlotterReq,
    RECORDINGS_PATH,
    ROOT_DIR,
    ResetConfirmReq,
    STATIC_DIR,
    STL_PARTS,
    ServoIdReq,
    ServoTestJogReq,
    SingleJointReq,
    TeachPlayReq,
    TeachRecordReq,
    ToolReq,
    TorqueReq,
)
from app.routes import register_all_routes  # noqa: E402

ctrl = ArmController()


async def control_loop() -> None:
    last = time.monotonic()
    tick = 0
    while True:
        now = time.monotonic()
        dt = min(0.05, now - last)
        last = now
        ctrl.step_50hz(dt)
        tick += 1
        # Broadcast slim delta state to connected WebSocket clients at 25 Hz
        if tick % 2 == 0 and ctrl.ws_clients:
            cur_vers = {
                "cfg": ctrl._cfg_ver,
                "rec": ctrl._rec_ver,
                "preview": ctrl._preview_ver,
                "ink": ctrl._ink_ver,
            }
            core_dict = ctrl.build_state_payload(full=False, client_vers=cur_vers)
            core_json = json.dumps(core_dict, ensure_ascii=False)
            dead = []
            for ws in list(ctrl.ws_clients):
                try:
                    cv = ctrl.ws_client_vers.get(ws)
                    if cv == cur_vers:
                        await ws.send_text(core_json)
                    else:
                        d_dict = dict(core_dict)
                        if not cv or cv.get("rec") != cur_vers["rec"]:
                            d_dict["recordings"] = ctrl.recordings
                        if not cv or cv.get("preview") != cur_vers["preview"]:
                            d_dict["plotter_preview"] = ctrl.plotter_preview_strokes
                        if not cv or cv.get("ink") != cur_vers["ink"]:
                            d_dict["ink_strokes"] = ctrl.ink_strokes
                        if not cv or cv.get("cfg") != cur_vers["cfg"]:
                            d_dict["config"] = ctrl.cfg
                        await ws.send_text(json.dumps(d_dict, ensure_ascii=False))
                        ctrl.ws_client_vers[ws] = dict(cur_vers)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                ctrl.ws_clients.discard(ws)
                ctrl.ws_client_vers.pop(ws, None)
        await asyncio.sleep(0.02)


@asynccontextmanager
async def lifespan(app: FastAPI):
    ctrl.ps5.start()
    task = asyncio.create_task(control_loop())
    try:
        yield
    finally:
        task.cancel()
        ctrl.ps5.stop()
        ctrl.bus.close()


app = FastAPI(title="MK-VI V3.4 Console", lifespan=lifespan)
app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")
register_all_routes(app, ctrl)


def main() -> None:
    parser = argparse.ArgumentParser(description="MK-VI V3.4 3D 数字孪生控制台")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    url = f"http://{args.host}:{args.port}"
    print("=" * 70)
    print(f"🦾 MK-VI V3.4 控制台启动中 -> {url}")
    print("   支持：虚拟仿真 / ST-3215 真机直连 / PS5 手柄 / 示教录放 / 自动写字")
    print("=" * 70)
    if not args.no_browser:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()

    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
