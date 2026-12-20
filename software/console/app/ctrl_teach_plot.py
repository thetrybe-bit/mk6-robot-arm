"""Teach keyframe recording/playback and coaxial pen plotter trajectory mixin."""

import json
import math
import os
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Set, Tuple

from fastapi import WebSocket

from mk6_core import (
    DualSenseManager,
    JOINT_LIMITS,
    PRESETS,
    PhysicsWorld,
    SimulatedArm,
    STS3215Bus,
    clamp_joints,
    detect_active_chain,
    estimate_j2_torque_kgcm,
    forward_kinematics,
    generate_writing_plan,
    gripper_pct_to_j7,
    j7_to_gripper_pct,
    list_serial_ports,
    load_servo_config,
    save_servo_config,
    solve_dynamic_velocity_step,
    solve_ik,
)
from mk6_core.sts3215 import REG_TORQUE_ENABLE, REG_TORQUE_LIMIT, decode_status_error, deg_to_ticks, ticks_to_deg

from .models import IKReq, PlotterReq, RECORDINGS_PATH, TeachRecordReq


class TeachPlotMixin:
    def _load_recordings(self) -> List[Dict[str, Any]]:
        if os.path.exists(RECORDINGS_PATH):
            try:
                with open(RECORDINGS_PATH, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data, list):
                    return data
            except Exception:
                pass
        return []

    def _save_recordings(self) -> None:
        with open(RECORDINGS_PATH, "w", encoding="utf-8") as f:
            json.dump(self.recordings, f, indent=2, ensure_ascii=False)

    def clear_ink(self) -> Dict[str, Any]:
        self.ink_strokes.clear()
        self._ink_pen_down = False
        self._ink_point_count = 0
        self._ink_ver += 1
        return {"ok": True}

    def stop_trajectory(self) -> None:
        self.clear_vel_jog()
        self.traj_active = False
        self.traj_queue = []
        self.traj_idx = 0
        self.traj_total = 0
        self.traj_loop = False
        self.traj_kind = "idle"

    def teach_record(self, req: TeachRecordReq) -> Dict[str, Any]:
        item = {
            "label": req.label or f"点位 #{len(self.recordings) + 1}",
            "angles": [round(float(a), 2) for a in self.angles],
            "tool": self.tool,
            "dwell_s": round(max(0.05, float(req.dwell_s)), 2),
            "speed": max(120, min(1600, int(req.speed))),
        }
        self.recordings.append(item)
        self._save_recordings()
        self._rec_ver += 1
        self.status_msg = f"已记录示教点: {item['label']}"
        return {"ok": True, "recordings": self.recordings}

    def teach_delete(self, idx: int) -> Dict[str, Any]:
        if 0 <= idx < len(self.recordings):
            self.recordings.pop(idx)
            self._save_recordings()
            self._rec_ver += 1
        return {"ok": True, "recordings": self.recordings}

    def teach_clear(self) -> Dict[str, Any]:
        self.recordings = []
        self._save_recordings()
        self._rec_ver += 1
        return {"ok": True, "recordings": self.recordings}

    def teach_play(self, loop: bool = False) -> Dict[str, Any]:
        if not self.recordings:
            return {"ok": False, "message": "还没有录制任何示教点位"}
        if not self.torque_enabled:
            return {"ok": False, "message": "请先点击【上力】再回放轨迹"}
        self.clear_vel_jog()
        self.traj_queue = [
            {
                "angles": list(r["angles"]),
                "speed": int(r.get("speed", 500)),
                "dwell_s": float(r.get("dwell_s", 0.35)),
            }
            for r in self.recordings
        ]
        self.traj_idx = 0
        self.traj_total = len(self.traj_queue)
        self.traj_loop = bool(loop)
        self.traj_kind = "teach"
        self.traj_active = True
        self.traj_dwell_until = 0.0
        self._dispatch_traj_step()
        self.status_msg = f"正在回放示教轨迹 (共 {self.traj_total} 点)"
        return {"ok": True}

    def plotter_plan(self, req: PlotterReq) -> Dict[str, Any]:
        paper_z = float(req.paper_z if req.paper_z is not None else self.cfg.get("paper_z_mm", 2.0))
        lift_mm = float(req.lift_mm if req.lift_mm is not None else self.cfg.get("pen_lift_mm", 14.0))
        plan = generate_writing_plan(
            mode=req.mode,
            content=req.content,
            origin_x=req.origin_x,
            origin_y=req.origin_y,
            paper_z=paper_z,
            lift_mm=lift_mm,
            char_height=req.char_height,
            shape_radius=req.shape_radius,
            pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
        )
        self.plotter_preview_strokes = plan["strokes_2d"]
        self._preview_ver += 1
        return plan

    def plotter_run(self, req: PlotterReq) -> Dict[str, Any]:
        if not self.torque_enabled:
            return {"ok": False, "message": "请先点击【上力】再执行书写"}
        self.clear_vel_jog()
        plan = self.plotter_plan(req)
        if not plan["trajectory"]:
            return {"ok": False, "message": "路径不可达或为空"}
        self.tool = "pen"
        self._ink_pen_down = False
        self.traj_queue = plan["trajectory"]
        self.traj_idx = 0
        self.traj_total = len(self.traj_queue)
        self.traj_loop = False
        self.traj_kind = "plotter"
        self.traj_active = True
        self.traj_dwell_until = 0.0
        self._dispatch_traj_step()
        self.status_msg = f"开始自动书写：{req.content} ({self.traj_total} 步)"
        return {"ok": True, "plan": {k: v for k, v in plan.items() if k != "trajectory"}}

    def _dispatch_traj_step(self) -> None:
        if self.traj_idx >= len(self.traj_queue):
            return
        step = self.traj_queue[self.traj_idx]
        self.set_joints(step["angles"], speed=int(step.get("speed", 450)), sync_cart=True)
