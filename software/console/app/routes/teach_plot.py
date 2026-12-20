"""Teach keyframe, trajectory stop, and pen plotter HTTP routes."""

from fastapi import APIRouter

from ..controller import ArmController
from ..models import PlotterReq, TeachPlayReq, TeachRecordReq


def create_router(ctrl: ArmController) -> APIRouter:
    router = APIRouter()

    @router.post("/api/teach/record")
    def api_teach_record(req: TeachRecordReq):
        return ctrl.teach_record(req)

    @router.delete("/api/teach/{idx}")
    def api_teach_delete(idx: int):
        return ctrl.teach_delete(idx)

    @router.post("/api/teach/clear")
    def api_teach_clear():
        return ctrl.teach_clear()

    @router.post("/api/teach/play")
    def api_teach_play(req: TeachPlayReq):
        return ctrl.teach_play(loop=req.loop)

    @router.post("/api/trajectory/stop")
    def api_traj_stop():
        ctrl.stop_trajectory()
        ctrl.status_msg = "轨迹已停止"
        return {"ok": True}

    @router.post("/api/plotter/preview")
    def api_plotter_preview(req: PlotterReq):
        plan = ctrl.plotter_plan(req)
        return {k: v for k, v in plan.items() if k != "trajectory"}

    @router.post("/api/plotter/run")
    def api_plotter_run(req: PlotterReq):
        return ctrl.plotter_run(req)

    @router.post("/api/plotter/clear_ink")
    def api_plotter_clear_ink():
        return ctrl.clear_ink()

    return router
