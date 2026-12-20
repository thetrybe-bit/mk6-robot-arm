"""Aggregate and register all console HTTP and WebSocket routers."""

from fastapi import FastAPI

from ..controller import ArmController
from .core import create_router as create_core_router
from .motion import create_router as create_motion_router
from .physics import create_router as create_physics_router
from .servo import create_router as create_servo_router
from .teach_plot import create_router as create_teach_plot_router
from .ws import create_router as create_ws_router


def register_all_routes(app: FastAPI, ctrl: ArmController) -> None:
    app.include_router(create_core_router(ctrl))
    app.include_router(create_servo_router(ctrl))
    app.include_router(create_motion_router(ctrl))
    app.include_router(create_teach_plot_router(ctrl))
    app.include_router(create_physics_router(ctrl))
    app.include_router(create_ws_router(ctrl))
