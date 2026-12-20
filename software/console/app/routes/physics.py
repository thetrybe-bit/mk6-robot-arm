"""Physics sandbox HTTP routes."""

from fastapi import APIRouter

from ..controller import ArmController
from ..models import PhysicsSpawnReq, PhysicsToggleReq


def create_router(ctrl: ArmController) -> APIRouter:
    router = APIRouter()

    @router.post("/api/physics/toggle")
    def api_physics_toggle(req: PhysicsToggleReq):
        return ctrl.physics.toggle(req.enabled)

    @router.post("/api/physics/reset")
    def api_physics_reset():
        return ctrl.physics.reset_scene()

    @router.post("/api/physics/spawn")
    def api_physics_spawn(req: PhysicsSpawnReq):
        return ctrl.physics.spawn_block(req.material)

    return router
