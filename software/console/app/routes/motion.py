"""Joint, IK, preset, and PS5 DualSense HTTP routes."""

from fastapi import APIRouter

from ..controller import ArmController
from ..models import IKReq, JointsReq, PS5ConfigReq, SingleJointReq


def create_router(ctrl: ArmController) -> APIRouter:
    router = APIRouter()

    @router.post("/api/joints")
    def api_joints(req: JointsReq):
        if req.tool:
            ctrl.set_tool(req.tool)
        return ctrl.set_joints(req.angles, speed=req.speed)

    @router.post("/api/joint")
    def api_single_joint(req: SingleJointReq):
        return ctrl.set_single_joint(req.index, req.angle, speed=req.speed)

    @router.post("/api/ik")
    def api_ik(req: IKReq):
        return ctrl.move_ik(req)

    @router.post("/api/preset/{name}")
    def api_preset(name: str):
        return ctrl.apply_preset(name)

    @router.post("/api/ps5/config")
    def api_ps5_config(req: PS5ConfigReq):
        prefs = ctrl.ps5.update_prefs(req.model_dump(exclude_none=True))
        return {"ok": True, "prefs": prefs}

    @router.post("/api/ps5/test_rumble")
    def api_ps5_test_rumble():
        st = ctrl.ps5.get_status_payload()
        if not st.get("connected"):
            return {"ok": False, "message": "未检测到原生 DualSense 手柄"}
        ctrl.ps5.trigger_rumble_pulse(0.18, 0.78, 0.68, force=True)
        return {"ok": True, "message": "已发送原生震动测试脉冲"}

    @router.post("/api/ps5/calibrate_center")
    def api_ps5_calibrate_center():
        return ctrl.ps5.calibrate_center()

    return router
