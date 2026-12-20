"""WebSocket real-time state & control stream route."""

import json
import time
from typing import Any, Dict, Optional

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from ..controller import ArmController
from ..models import TeachRecordReq


def create_router(ctrl: ArmController) -> APIRouter:
    router = APIRouter()

    @router.websocket("/ws")
    async def websocket_endpoint(ws: WebSocket):
        await ws.accept()
        ctrl.ws_clients.add(ws)
        cur_vers = {
            "cfg": ctrl._cfg_ver,
            "rec": ctrl._rec_ver,
            "preview": ctrl._preview_ver,
            "ink": ctrl._ink_ver,
        }
        ctrl.ws_client_vers[ws] = dict(cur_vers)
        await ws.send_text(json.dumps(ctrl.build_state_payload(full=True), ensure_ascii=False))
        last_notice_at = 0.0

        async def send_reject_notice(message: str, level: str = "warn") -> None:
            nonlocal last_notice_at
            now = time.monotonic()
            if now - last_notice_at >= 1.2:
                last_notice_at = now
                await ws.send_text(json.dumps({"type": "notice", "level": level, "message": message}, ensure_ascii=False))

        try:
            while True:
                raw = await ws.receive_text()
                msg = json.loads(raw)
                mtype = msg.get("type")
                res: Optional[Dict[str, Any]] = None
                if mtype in ("gamepad_delta", "jog"):
                    if not ctrl.torque_enabled and ctrl.mode == "hardware":
                        ctrl.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
                        await send_reject_notice(ctrl.status_msg)
                    else:
                        ctrl.apply_gamepad_delta(msg)
                elif mtype == "jog_step":
                    ctrl.clear_vel_jog()
                    if not ctrl.torque_enabled and ctrl.mode == "hardware":
                        ctrl.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
                        await send_reject_notice(ctrl.status_msg)
                    else:
                        ctrl.apply_gamepad_delta(msg)
                elif mtype == "vel_cart":
                    res = ctrl.set_vel_cart(msg)
                elif mtype == "vel_joint":
                    res = ctrl.set_vel_joint(msg)
                elif mtype == "set_orientation":
                    res = ctrl.set_orientation(
                        float(msg.get("pitch_deg", ctrl.cart_pitch)),
                        msg.get("roll_deg", None),
                    )
                elif mtype == "drag_target":
                    if not ctrl.torque_enabled and ctrl.mode == "hardware":
                        ctrl.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
                        await send_reject_notice(ctrl.status_msg)
                    else:
                        ctrl.drag_target(
                            float(msg.get("x", ctrl.cart_target[0])),
                            float(msg.get("y", ctrl.cart_target[1])),
                            float(msg.get("z", ctrl.cart_target[2])),
                            speed=int(msg.get("speed", 1050)),
                        )
                elif mtype == "joint":
                    ctrl.clear_vel_jog()
                    res = ctrl.set_single_joint(
                        int(msg.get("index", -1)),
                        float(msg.get("angle", 0.0)),
                        speed=msg.get("speed"),
                    )
                elif mtype == "joints":
                    ctrl.clear_vel_jog()
                    res = ctrl.set_joints(msg.get("angles", ctrl.angles), speed=msg.get("speed"))
                elif mtype == "estop":
                    ctrl.emergency_stop()
                elif mtype == "preset":
                    res = ctrl.apply_preset(msg.get("name", "ready"))
                elif mtype == "teach_record":
                    ctrl.teach_record(TeachRecordReq())

                if res is not None and res.get("ok") is False:
                    await send_reject_notice(str(res.get("message") or "操作未执行"))
        except WebSocketDisconnect:
            ctrl.ws_clients.discard(ws)
            ctrl.ws_client_vers.pop(ws, None)
        except Exception:
            ctrl.ws_clients.discard(ws)
            ctrl.ws_client_vers.pop(ws, None)

    return router
