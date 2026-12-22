"""Servo diagnostics, calibration, jog, direction-check, and straighten-reset HTTP routes."""

from typing import Optional

from fastapi import APIRouter

from ..controller import ArmController
from ..models import GripperCalMarkReq, GripperCalNudgeReq, ResetConfirmReq, ServoIdReq, ServoTestJogReq


def create_router(ctrl: ArmController) -> APIRouter:
    router = APIRouter()

    @router.get("/api/servo/diagnose")
    def api_servo_diagnose(id: Optional[int] = None):
        return ctrl.diagnose_servos(sid=id)

    @router.post("/api/servo/repair")
    def api_servo_repair(req: ServoIdReq):
        return ctrl.repair_servos(sid=req.id)

    @router.post("/api/servo/calibrate_middle")
    def api_servo_calibrate_middle(req: ServoIdReq):
        if req.id is None:
            return {"ok": False, "message": "请指定要设为 0° 的舵机 ID (1~7)"}
        return ctrl.calibrate_middle_servo(int(req.id))

    @router.post("/api/servo/test_jog")
    def api_servo_test_jog(req: ServoTestJogReq):
        return ctrl.test_jog_servo(req.id, delta_deg=req.delta_deg)

    @router.post("/api/servo/direction_check")
    def api_servo_direction_check(req: ServoIdReq):
        if req.id is None:
            return {"ok": False, "message": "请指定要检测方向的舵机 ID (1~7)"}
        return ctrl.direction_check_servo(int(req.id))

    @router.post("/api/servo/flip_sign")
    def api_servo_flip_sign(req: ServoIdReq):
        if req.id is None:
            return {"ok": False, "message": "请指定要反转方向的舵机 ID (1~7)"}
        return ctrl.flip_servo_sign(int(req.id))

    @router.post("/api/reset_pose/begin")
    def api_reset_pose_begin():
        return ctrl.begin_straighten_reset()

    @router.post("/api/reset_pose/confirm")
    def api_reset_pose_confirm(req: ResetConfirmReq):
        return ctrl.confirm_straighten_reset(burn_eeprom=bool(req.burn_eeprom))

    @router.post("/api/reset_pose/cancel")
    def api_reset_pose_cancel():
        return ctrl.cancel_straighten_reset()

    @router.post("/api/gripper/cal/begin")
    def api_gripper_cal_begin():
        return ctrl.begin_gripper_cal()

    @router.post("/api/gripper/cal/nudge")
    def api_gripper_cal_nudge(req: GripperCalNudgeReq):
        return ctrl.nudge_gripper_cal(delta_deg=req.delta_deg)

    @router.post("/api/gripper/cal/mark")
    def api_gripper_cal_mark(req: GripperCalMarkReq):
        return ctrl.mark_gripper_cal(req.point)

    @router.post("/api/gripper/cal/finish")
    def api_gripper_cal_finish():
        return ctrl.finish_gripper_cal()

    @router.post("/api/gripper/cal/cancel")
    def api_gripper_cal_cancel():
        return ctrl.cancel_gripper_cal()

    return router
