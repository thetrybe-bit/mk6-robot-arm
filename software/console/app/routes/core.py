"""Core HTTP routes: index, state, ports, config, connect, torque, estop, tool, STL meshes."""

import os
from typing import Any, Dict

from fastapi import APIRouter
from fastapi.responses import FileResponse, JSONResponse

from mk6_core import clamp_joints, list_serial_ports
from mk6_core.sts3215 import REG_TORQUE_LIMIT, ticks_to_deg

from ..controller import ArmController
from ..models import ConnectReq, STATIC_DIR, STL_PARTS, ToolReq, TorqueReq


def create_router(ctrl: ArmController) -> APIRouter:
    router = APIRouter()

    @router.get("/")
    def index():
        return FileResponse(
            os.path.join(STATIC_DIR, "index.html"),
            headers={"Cache-Control": "no-store, no-cache, must-revalidate"},
        )

    @router.get("/api/state")
    def api_state():
        return ctrl.build_state_payload()

    @router.get("/api/ports")
    def api_ports():
        return {"ports": list_serial_ports()}

    @router.get("/api/config")
    def api_get_config():
        return ctrl.cfg

    @router.post("/api/config")
    def api_save_config(new_cfg: Dict[str, Any]):
        with ctrl._hw_lock:
            ctrl.cfg.update(new_cfg)
            if "hw_safe_speed" in new_cfg:
                ctrl.cfg["hw_safe_speed"] = bool(new_cfg["hw_safe_speed"])
            if "follow_cam_dir" in new_cfg:
                ctrl.cfg["follow_cam_dir"] = bool(new_cfg["follow_cam_dir"])
            if "control_facing_deg" in new_cfg:
                ctrl.cfg["control_facing_deg"] = float(new_cfg["control_facing_deg"])
            if "wasd_layout" in new_cfg and new_cfg["wasd_layout"] in ("vertical", "planar"):
                ctrl.cfg["wasd_layout"] = str(new_cfg["wasd_layout"])
            if "gripper_max_torque" in new_cfg:
                ctrl.cfg["gripper_max_torque"] = max(100, min(400, int(new_cfg["gripper_max_torque"])))
            if "gripper_force_stop_load_pct" in new_cfg:
                ctrl.cfg["gripper_force_stop_load_pct"] = max(10.0, min(45.0, float(new_cfg["gripper_force_stop_load_pct"])))
            if "gripper_force_stop_current_ma" in new_cfg:
                ctrl.cfg["gripper_force_stop_current_ma"] = max(180, min(800, int(new_cfg["gripper_force_stop_current_ma"])))
            if "gripper_force_backoff_deg" in new_cfg:
                ctrl.cfg["gripper_force_backoff_deg"] = max(0.0, min(5.0, float(new_cfg["gripper_force_backoff_deg"])))
            ctrl._save_cfg()
            if (
                ctrl.mode == "hardware"
                and ctrl.bus.is_open
                and ctrl.telemetry[6].get("online")
                and "gripper_max_torque" in new_cfg
            ):
                try:
                    ctrl.bus.write_u16(7, REG_TORQUE_LIMIT, ctrl._servo_max_torque(7))
                except Exception:
                    pass
            if ctrl.mode == "hardware" and "servos" in new_cfg:
                for i, scfg in enumerate(ctrl.cfg.get("servos", [])[:7]):
                    tel = ctrl.telemetry[i]
                    if tel.get("online"):
                        deg = round(
                            ticks_to_deg(
                                int(tel["pos_ticks"]),
                                sign=int(scfg.get("sign", 1)),
                                offset_deg=float(scfg.get("offset_deg", 0.0)),
                            ),
                            2,
                        )
                        tel["deg"] = deg
                        ctrl.angles[i] = deg
                        ctrl.goal_angles[i] = deg
                        ctrl.cmd_angles[i] = deg
                ctrl._sync_cart_from_angles(clamp_joints(ctrl.angles, ctrl.cfg))
            ctrl._cfg_ver += 1
            return {"ok": True, "config": ctrl.cfg}

    @router.post("/api/connect")
    def api_connect(req: ConnectReq):
        return ctrl.connect(req.port)

    @router.post("/api/torque")
    def api_torque(req: TorqueReq):
        return ctrl.set_torque(req.enabled)

    @router.post("/api/estop")
    def api_estop():
        return ctrl.emergency_stop()

    @router.post("/api/tool")
    def api_tool(req: ToolReq):
        return ctrl.set_tool(req.tool)

    @router.get("/api/meshes")
    def api_meshes():
        items = []
        for part_id, fpath in STL_PARTS.items():
            if os.path.isfile(fpath):
                items.append({"id": part_id, "size_bytes": os.path.getsize(fpath)})
        return {"parts": items}

    @router.get("/api/meshes/{part_id}")
    def api_mesh_file(part_id: str):
        fpath = STL_PARTS.get(part_id)
        if not fpath or not os.path.isfile(fpath):
            return JSONResponse({"ok": False, "message": f"未找到模型: {part_id}"}, status_code=404)
        return FileResponse(
            fpath,
            media_type="application/octet-stream",
            headers={"Cache-Control": "public, max-age=3600"},
        )

    return router
